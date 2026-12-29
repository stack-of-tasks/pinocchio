//
// Copyright (c) 2015-2020 CNRS INRIA
//

#pragma once

// IWYU pragma: begin_keep
#include <Eigen/Core>

#include <cassert>
#include <cstddef>
#include <vector>

#include <boost/fusion/container/vector.hpp>

#include "pinocchio/macros.hpp"
#include "pinocchio/eigen-common.hpp"

#include "pinocchio/math.hpp"

#include "pinocchio/spatial.hpp"

#include "pinocchio/multibody.hpp"
#include "pinocchio/multibody/joint.hpp"

#include "pinocchio/algorithm/check.hpp"
// IWYU pragma: end_keep

namespace pinocchio
{
  ///
  /// \brief Computes the inverse dynamics, aka the joint torques according to the current state of
  /// the system and the desired joint accelerations, with the Recursive Newton-Euler algorithm.
  ///
  /// \tparam Scalar Scalar type.
  /// \tparam Options Eigen alignment and storage options.
  /// \tparam JointCollectionTpl Collection of Joint types.
  /// \tparam ConfigVectorType Type of the joint configuration vector.
  /// \tparam TangentVectorType1 Type of the joint velocity vector.
  /// \tparam TangentVectorType2 Type of the joint acceleration vector.
  ///
  /// \param[in] model The model structure of the rigid body system.
  /// \param[out] data The data structure of the rigid body system.
  /// \param[in] q The joint configuration vector (dim model.nq).
  /// \param[in] v The joint velocity vector (dim model.nv).
  /// \param[in] a The joint acceleration vector (dim model.nv).
  ///
  /// \par Inputs read from data
  /// - none
  ///
  /// \par Outputs stored in data
  /// - data.tau
  /// - data.liMi
  /// - data.v
  /// - data.h
  /// - data.a_gf
  /// - data.f
  ///
  /// \return The desired joint torques stored in data.tau.
  ///
  template<
    typename Scalar,
    int Options,
    template<typename, int> class JointCollectionTpl,
    typename ConfigVectorType,
    typename TangentVectorType1,
    typename TangentVectorType2>
  const typename DataTpl<Scalar, Options, JointCollectionTpl>::TangentVectorType & rnea(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data,
    const Eigen::MatrixBase<ConfigVectorType> & q,
    const Eigen::MatrixBase<TangentVectorType1> & v,
    const Eigen::MatrixBase<TangentVectorType2> & a);

  ///
  /// \brief Computes the inverse dynamics, aka the joint torques according to the current state of
  /// the system, the desired joint accelerations and the external forces, with the Recursive
  /// Newton-Euler algorithm.
  ///
  /// \tparam Scalar Scalar type.
  /// \tparam Options Eigen alignment and storage options.
  /// \tparam JointCollectionTpl Collection of Joint types.
  /// \tparam ConfigVectorType Type of the joint configuration vector.
  /// \tparam TangentVectorType1 Type of the joint velocity vector.
  /// \tparam TangentVectorType2 Type of the joint acceleration vector.
  /// \tparam ForceDerived Type of the external forces.
  ///
  /// \param[in] model The model structure of the rigid body system.
  /// \param[out] data The data structure of the rigid body system.
  /// \param[in] q The joint configuration vector (dim model.nq).
  /// \param[in] v The joint velocity vector (dim model.nv).
  /// \param[in] a The joint acceleration vector (dim model.nv).
  /// \param[in] fext Vector of external forces expressed in the local frame of the joints (dim
  /// model.njoints)
  ///
  /// \par Inputs read from data
  /// - none
  ///
  /// \par Outputs stored in data
  /// - data.tau
  /// - data.liMi
  /// - data.v
  /// - data.h
  /// - data.a_gf
  /// - data.f
  ///
  /// \return The desired joint torques stored in data.tau.
  ///
  template<
    typename Scalar,
    int Options,
    template<typename, int> class JointCollectionTpl,
    typename ConfigVectorType,
    typename TangentVectorType1,
    typename TangentVectorType2,
    typename ForceDerived>
  const typename DataTpl<Scalar, Options, JointCollectionTpl>::TangentVectorType & rnea(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data,
    const Eigen::MatrixBase<ConfigVectorType> & q,
    const Eigen::MatrixBase<TangentVectorType1> & v,
    const Eigen::MatrixBase<TangentVectorType2> & a,
    const std::vector<ForceDerived> & fext);

  ///
  /// \brief Computes the non-linear effects (Coriolis, centrifugal and gravitational effects),
  /// also called the bias terms \f$ b(q,\dot{q}) \f$ of the Lagrangian dynamics: <CENTER> \f$
  /// \begin{eqnarray} M \ddot{q} + b(q, \dot{q}) = \tau  \end{eqnarray} \f$ </CENTER> <BR>
  ///
  /// \tparam Scalar Scalar type.
  /// \tparam Options Eigen alignment and storage options.
  /// \tparam JointCollectionTpl Collection of Joint types.
  /// \tparam ConfigVectorType Type of the joint configuration vector.
  /// \tparam TangentVectorType Type of the joint velocity vector.
  ///
  /// \param[in] model The model structure of the rigid body system.
  /// \param[out] data The data structure of the rigid body system.
  /// \param[in] q The joint configuration vector (dim model.nq).
  /// \param[in] v The joint velocity vector (dim model.nv).
  ///
  /// \par Inputs read from data
  /// - none
  ///
  /// \par Outputs stored in data
  /// - data.nle
  /// - data.liMi
  /// - data.v
  /// - data.a_gf
  /// - data.f
  ///
  /// \note This function is equivalent to pinocchio::rnea(model, data, q, v, 0).
  ///
  /// \return The bias terms stored in data.nle.
  ///
  template<
    typename Scalar,
    int Options,
    template<typename, int> class JointCollectionTpl,
    typename ConfigVectorType,
    typename TangentVectorType>
  const typename DataTpl<Scalar, Options, JointCollectionTpl>::TangentVectorType & nonLinearEffects(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data,
    const Eigen::MatrixBase<ConfigVectorType> & q,
    const Eigen::MatrixBase<TangentVectorType> & v);

  ///
  /// \brief Computes the generalized gravity contribution \f$ g(q) \f$ of the Lagrangian dynamics:
  /// <CENTER> \f$ \begin{eqnarray} M \ddot{q} + c(q, \dot{q}) + g(q) = \tau  \end{eqnarray} \f$
  /// </CENTER> <BR>
  ///
  /// \tparam Scalar Scalar type.
  /// \tparam Options Eigen alignment and storage options.
  /// \tparam JointCollectionTpl Collection of Joint types.
  /// \tparam ConfigVectorType Type of the joint configuration vector.
  ///
  /// \param[in] model The model structure of the rigid body system.
  /// \param[out] data The data structure of the rigid body system.
  /// \param[in] q The joint configuration vector (dim model.nq).
  ///
  /// \par Inputs read from data
  /// - none
  ///
  /// \par Outputs stored in data
  /// - data.g
  /// - data.liMi
  /// - data.a_gf
  /// - data.f
  ///
  /// \note This function is equivalent to pinocchio::rnea(model, data, q, 0, 0).
  ///
  /// \return The generalized gravity torque stored in data.g.
  ///
  template<
    typename Scalar,
    int Options,
    template<typename, int> class JointCollectionTpl,
    typename ConfigVectorType>
  const typename DataTpl<Scalar, Options, JointCollectionTpl>::TangentVectorType &
  computeGeneralizedGravity(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data,
    const Eigen::MatrixBase<ConfigVectorType> & q);

  ///
  /// \brief Computes the generalized static torque contribution \f$ g(q) - \sum J(q)^{\top}
  /// f_{\text{ext}} \f$ of the Lagrangian dynamics, due to the gravity and the external forces:
  /// <CENTER> \f$ \begin{eqnarray} M \ddot{q} + c(q, \dot{q}) + g(q) = \tau + \sum J(q)^{\top}
  /// f_{\text{ext}} \end{eqnarray} \f$ </CENTER> <BR>
  ///
  /// \tparam Scalar Scalar type.
  /// \tparam Options Eigen alignment and storage options.
  /// \tparam JointCollectionTpl Collection of Joint types.
  /// \tparam ConfigVectorType Type of the joint configuration vector.
  ///
  /// \param[in] model The model structure of the rigid body system.
  /// \param[out] data The data structure of the rigid body system.
  /// \param[in] q The joint configuration vector (dim model.nq).
  /// \param[in] fext External forces expressed in the local frame of the joints (dim
  /// model.njoints).
  ///
  /// \par Inputs read from data
  /// - none
  ///
  /// \par Outputs stored in data
  /// - data.tau
  /// - data.liMi
  /// - data.a_gf
  /// - data.f
  ///
  /// \note This function is equivalent to pinocchio::rnea(model, data, q, 0, 0, fext).
  ///
  /// \return The generalized static torque stored in data.tau.
  ///
  template<
    typename Scalar,
    int Options,
    template<typename, int> class JointCollectionTpl,
    typename ConfigVectorType>
  const typename DataTpl<Scalar, Options, JointCollectionTpl>::TangentVectorType &
  computeStaticTorque(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data,
    const Eigen::MatrixBase<ConfigVectorType> & q,
    const std::vector<ForceTpl<Scalar, Options>> & fext);

  ///
  /// \brief Computes the Coriolis Matrix \f$ C(q,\dot{q}) \f$ of the Lagrangian dynamics:
  /// <CENTER> \f$ \begin{eqnarray} M \ddot{q} + C(q, \dot{q})\dot{q} + g(q) = \tau  \end{eqnarray}
  /// \f$ </CENTER> <BR>
  ///
  /// \tparam Scalar Scalar type.
  /// \tparam Options Eigen alignment and storage options.
  /// \tparam JointCollectionTpl Collection of Joint types.
  /// \tparam ConfigVectorType Type of the joint configuration vector.
  /// \tparam TangentVectorType Type of the joint velocity vector.
  ///
  /// \param[in] model The model structure of the rigid body system.
  /// \param[out] data The data structure of the rigid body system.
  /// \param[in] q The joint configuration vector (dim model.nq).
  /// \param[in] v The joint velocity vector (dim model.nv).
  ///
  /// \par Inputs read from data
  /// - none
  ///
  /// \par Outputs stored in data
  /// - data.C
  /// - data.liMi
  /// - data.oMi
  /// - data.v
  /// - data.ov
  /// - data.oh
  /// - data.oYcrb
  /// - data.J
  /// - data.dJ
  /// - data.B
  /// - data.Ag
  /// - data.dFdv
  ///
  /// \note In the previous equation, \f$ c(q, \dot{q}) = C(q, \dot{q})\dot{q} \f$.
  ///
  /// \return The Coriolis matrix stored in data.C.
  ///
  template<
    typename Scalar,
    int Options,
    template<typename, int> class JointCollectionTpl,
    typename ConfigVectorType,
    typename TangentVectorType>
  const typename DataTpl<Scalar, Options, JointCollectionTpl>::MatrixXs & computeCoriolisMatrix(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data,
    const Eigen::MatrixBase<ConfigVectorType> & q,
    const Eigen::MatrixBase<TangentVectorType> & v);

  ///
  /// \brief Retrieves the Coriolis Matrix \f$ C(q,\dot{q}) \f$ of the Lagrangian dynamics:
  /// <CENTER> \f$ \begin{eqnarray} M \ddot{q} + C(q, \dot{q})\dot{q} + g(q) = \tau  \end{eqnarray}
  /// \f$ </CENTER> <BR> after a call to the dynamics derivatives.
  ///
  /// \tparam Scalar Scalar type.
  /// \tparam Options Eigen alignment and storage options.
  /// \tparam JointCollectionTpl Collection of Joint types.
  ///
  /// \param[in] model The model structure of the rigid body system.
  /// \param[in,out] data The data structure of the rigid body system.
  ///
  /// \par Algorithms to call first
  /// - pinocchio::computeRNEADerivatives or pinocchio::computeABADerivatives
  ///
  /// \par Inputs read from data
  /// - data.oMi
  /// - data.ov
  /// - data.oh
  /// - data.oYcrb
  /// - data.J
  /// - data.dJ
  ///
  /// \par Outputs stored in data
  /// - data.C
  /// - data.B
  /// - data.Ag
  ///
  /// \note In the previous equation, \f$ c(q, \dot{q}) = C(q, \dot{q})\dot{q} \f$.
  ///
  /// \return The Coriolis matrix stored in data.C.
  ///
  template<typename Scalar, int Options, template<typename, int> class JointCollectionTpl>
  const typename DataTpl<Scalar, Options, JointCollectionTpl>::MatrixXs & getCoriolisMatrix(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data);

} // namespace pinocchio

// IWYU pragma: begin_exports
#include "pinocchio/src/algorithm/rnea.hxx"
// IWYU pragma: end_exports
