//
// Copyright (c) 2016-2021 CNRS INRIA
//

#pragma once

// IWYU pragma: private, include "pinocchio/multibody.hpp"

#ifdef PINOCCHIO_LSP
  #undef PINOCCHIO_LSP
  #include "pinocchio/multibody.hpp"
#endif // PINOCCHIO_LSP

namespace pinocchio
{
  ///
  /// \brief Enum on the possible types of frames.
  ///
  /// \note
  /// In Pinocchio, the FIXED joints are not included in the kinematic tree but we keep track of
  /// them via the vector of frames contained in ModelTpl. The JOINT frames are duplicate
  /// information with respect to the joint information contained in ModelTpl.
  ///
  /// All other frame types are defined for user convenience and code
  /// readability, to also keep track of the information usually stored within URDF models.
  ///
  /// See also https://wiki.ros.org/urdf/XML/joint, https://wiki.ros.org/urdf/XML/link and
  /// https://wiki.ros.org/urdf/XML/sensor.
  ///
  enum FrameType
  {
    OP_FRAME = 0x1 << 0, ///< operational frame: user-defined frames that are defined at runtime
    JOINT = 0x1 << 1, ///< joint frame: attached to the child body of a joint (a.k.a. child frame)
    FIXED_JOINT = 0x1 << 2, ///< fixed joint frame: joint frame but for a fixed joint
    BODY = 0x1
      << 3, ///< body frame: attached to the collision, inertial or visual properties of a link
    SENSOR = 0x1 << 4 ///< sensor frame: defined in a sensor element
  };

  template<typename _Scalar, int _Options>
  struct traits<FrameTpl<_Scalar, _Options>>
  {
    typedef _Scalar Scalar;
    static constexpr int Options = _Options;
  };

  ///
  /// \brief A Plucker coordinate frame attached to a parent joint inside a kinematic tree
  ///
  template<typename _Scalar, int _Options>
  struct FrameTpl : ModelItem<FrameTpl<_Scalar, _Options>>
  {
    typedef FrameTpl<_Scalar, _Options> ModelItemDerived;
    typedef typename traits<ModelItemDerived>::Scalar Scalar;
    static constexpr int Options = traits<ModelItemDerived>::Options;
    typedef ModelItem<ModelItemDerived> Base;

    typedef SE3Tpl<Scalar, Options> SE3;
    typedef InertiaTpl<Scalar, Options> Inertia;
    typedef pinocchio::JointIndex JointIndex;

    ///
    /// \brief Default constructor of a frame.
    ///
    FrameTpl()
    : Base()
    , type()
    , inertia(Inertia::Zero())
    {
    } // needed by std::vector

    ///
    /// \brief Builds a frame defined by its name, its joint parent id, its placement and its type.
    ///
    /// \param[in] name Name of the frame.
    /// \param[in] parentJoint Index of the parent joint in the kinematic tree.
    /// \param[in] frame_placement Placement of the frame wrt the parent joint frame.
    /// \param[in] type The type of the frame, see the enum FrameType.
    /// \param[in] inertia Inertia info attached to the frame.
    ///
    FrameTpl(
      const std::string & name,
      const JointIndex parentJoint,
      const SE3 & frame_placement,
      const FrameType type,
      const Inertia & inertia = Inertia::Zero())
    : Base(name, parentJoint, 0, frame_placement)
    , type(type)
    , inertia(inertia)
    {
    }

    ///
    /// \brief Builds a frame defined by its name, its joint parent id, its placement and its type.
    ///
    /// \param[in] name Name of the frame.
    /// \param[in] parent_joint Index of the parent joint in the kinematic tree.
    /// \param[in] parent_frame Index of the parent frame in the kinematic tree.
    /// \param[in] frame_placement Placement of the frame wrt the parent joint frame.
    /// \param[in] type The type of the frame, see the enum FrameType.
    /// \param[in] inertia Inertia info attached to the frame.
    ///
    FrameTpl(
      const std::string & name,
      const JointIndex parent_joint,
      const FrameIndex parent_frame,
      const SE3 & frame_placement,
      const FrameType type,
      const Inertia & inertia = Inertia::Zero())
    : Base(name, parent_joint, parent_frame, frame_placement)
    , type(type)
    , inertia(inertia)
    {
    }

    ///
    /// \brief Copy constructor
    ///
    /// \param[in] other Frame to copy
    ///
    FrameTpl(const FrameTpl & other)
    : Base(other.name, other.parentJoint, other.parentFrame, other.placement)
    , type(other.type)
    , inertia(other.inertia)
    {
    }

    ///
    /// \brief Copy constructor by casting
    ///
    /// \param[in] other Frame to copy
    ///
    template<typename S2, int O2>
    explicit FrameTpl(const FrameTpl<S2, O2> & other)
    : Base(
        other.name, other.parentJoint, other.parentFrame, other.placement.template cast<Scalar>())
    , type(other.type)
    , inertia(other.inertia.template cast<Scalar>())
    {
    }

    ///
    /// \brief Copy assignment operator. It needs to be user-define because references cannot be
    /// re-assigned during copy
    ///
    /// \param[in] other Frame to copy
    ///

    FrameTpl<Scalar, Options> & operator=(const FrameTpl<Scalar, Options> & other)
    {
      name = other.name;
      parentJoint = other.parentJoint;
      parentFrame = other.parentFrame;
      placement = other.placement;
      type = other.type;
      inertia = other.inertia;
      return *this;
    }

    ///
    /// \brief Equality comparison operator.
    ///
    /// \returns true if *this is equal to other.
    ///
    /// \param[in] other The frame to which the current frame is compared.
    ///
    template<typename S2, int O2>
    bool operator==(const FrameTpl<S2, O2> & other) const
    {
      return name == other.name && parentJoint == other.parentJoint
             && parentFrame == other.parentFrame && placement == other.placement
             && type == other.type && inertia == other.inertia;
    }

    ///
    /// \returns true if *this is NOT equal to other.
    ///
    template<typename S2, int O2>
    bool operator!=(const FrameTpl<S2, O2> & other) const
    {
      return !(*this == other);
    }

    /// \returns An expression of *this with the Scalar type casted to NewScalar.
    template<typename NewScalar>
    FrameTpl<NewScalar, Options> cast() const
    {
      typedef FrameTpl<NewScalar, Options> ReturnType;
      ReturnType res(
        name, parentJoint, parentFrame, placement.template cast<NewScalar>(), type,
        inertia.template cast<NewScalar>());
      return res;
    }

    // data
    using Base::name;
    using Base::parentFrame;
    using Base::parentJoint;
    using Base::placement;

    /// \brief Type of the frame.
    FrameType type;

    /// \brief Inertia information attached to the frame.
    ///        This inertia will be appended to the inertia supported by the parent joint when
    ///        calling ModelTpl::addFrame. It won't be processed otherwise by the algorithms.
    Inertia inertia;

  }; // struct FrameTpl

  template<typename Scalar, int Options>
  inline std::ostream & operator<<(std::ostream & os, const FrameTpl<Scalar, Options> & f)
  {
    os << "Frame name: " << f.name << " paired to (parent joint/ parent frame)"
       << "(" << f.parentJoint << "/" << f.parentFrame << ")" << std::endl
       << "with relative placement wrt parent joint:\n"
       << f.placement << "containing inertia:\n"
       << f.inertia << std::endl;

    return os;
  }

} // namespace pinocchio
