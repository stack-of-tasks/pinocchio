//
// Copyright (c) 2016-2020 CNRS INRIA
//

#pragma once

// IWYU pragma: begin_keep
#include <Eigen/Core>

#include <cassert>
#include <vector>

#include <boost/fusion/container/vector.hpp>

#include "pinocchio/multibody.hpp"
#include "pinocchio/multibody/joint.hpp"
#include "pinocchio/multibody/visitor.hpp"

#include "pinocchio/algorithm/check.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
// IWYU pragma: end_keep

namespace pinocchio
{

  ///
  /// \brief Computes the kinetic energy of the system, from the quantities already stored in data.
  ///
  /// \tparam Scalar Scalar type.
  /// \tparam Options Eigen alignment and storage options.
  /// \tparam JointCollectionTpl Collection of Joint types.
  ///
  /// \param[in] model The model structure of the rigid body system.
  /// \param[in,out] data The data structure of the rigid body system.
  ///
  /// \par Algorithms to call first
  /// - pinocchio::forwardKinematics(model, data, q, v)
  ///
  /// \par Inputs read from data
  /// - data.v
  /// - data.joints
  ///
  /// \par Outputs stored in data
  /// - data.kinetic_energy
  ///
  /// \return The kinetic energy of the system in [J], stored in data.kinetic_energy.
  ///
  template<typename Scalar, int Options, template<typename, int> class JointCollectionTpl>
  Scalar computeKineticEnergy(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data);

  ///
  /// \brief Computes the kinetic energy of the system.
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
  /// - data.kinetic_energy
  /// - data.liMi
  /// - data.oMi
  /// - data.v
  ///
  /// \return The kinetic energy of the system in [J], stored in data.kinetic_energy.
  ///
  template<
    typename Scalar,
    int Options,
    template<typename, int> class JointCollectionTpl,
    typename ConfigVectorType,
    typename TangentVectorType>
  Scalar computeKineticEnergy(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data,
    const Eigen::MatrixBase<ConfigVectorType> & q,
    const Eigen::MatrixBase<TangentVectorType> & v);

  ///
  /// \brief Computes the potential energy of the system, i.e. the potential energy linked to the
  /// gravity field, from the quantities already stored in data.
  ///
  /// \tparam Scalar Scalar type.
  /// \tparam Options Eigen alignment and storage options.
  /// \tparam JointCollectionTpl Collection of Joint types.
  ///
  /// \param[in] model The model structure of the rigid body system.
  /// \param[in,out] data The data structure of the rigid body system.
  ///
  /// \par Algorithms to call first
  /// - pinocchio::forwardKinematics(model, data, q)
  ///
  /// \par Inputs read from data
  /// - data.oMi
  ///
  /// \par Outputs stored in data
  /// - data.potential_energy
  ///
  /// \note This potential energy is of the form \f$ \sum_{i} - m_{i}gh_{i} \f$ where:
  ///       -  \f$ m_{i} \f$ is the mass of the body \f$ i \f$,
  ///       -  \f$ h_{i} \f$ is the height of the body \f$ i \f$,
  ///       -  \f$ g \f$ is the gravity value.
  ///
  /// \return The potential energy of the system in [J], stored in data.potential_energy.
  ///
  template<typename Scalar, int Options, template<typename, int> class JointCollectionTpl>
  Scalar computePotentialEnergy(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data);

  ///
  /// \brief Computes the potential energy of the system, i.e. the potential energy linked to the
  /// gravity field.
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
  /// - data.potential_energy
  /// - data.liMi
  /// - data.oMi
  ///
  /// \note This potential energy is of the form \f$ \sum_{i} - m_{i}gh_{i} \f$ where:
  ///       -  \f$ m_{i} \f$ is the mass of the body \f$ i \f$,
  ///       -  \f$ h_{i} \f$ is the height of the body \f$ i \f$,
  ///       -  \f$ g \f$ is the gravity value.
  ///
  /// \return The potential energy of the system in [J], stored in data.potential_energy.
  ///
  template<
    typename Scalar,
    int Options,
    template<typename, int> class JointCollectionTpl,
    typename ConfigVectorType>
  Scalar computePotentialEnergy(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data,
    const Eigen::MatrixBase<ConfigVectorType> & q);

  ///
  /// \brief Computes the mechanical energy of the system,
  /// from the quantities already stored in data.
  ///
  /// \tparam Scalar Scalar type.
  /// \tparam Options Eigen alignment and storage options.
  /// \tparam JointCollectionTpl Collection of Joint types.
  ///
  /// \param[in] model The model structure of the rigid body system.
  /// \param[in,out] data The data structure of the rigid body system.
  ///
  /// \par Algorithms to call first
  /// - pinocchio::forwardKinematics(model, data, q, v)
  ///
  /// \par Inputs read from data
  /// - data.oMi
  /// - data.v
  /// - data.joints
  ///
  /// \par Outputs stored in data
  /// - data.mechanical_energy
  /// - data.kinetic_energy
  /// - data.potential_energy
  ///
  /// \return The total mechanical energy of the system in [J], stored in data.mechanical_energy.
  ///
  template<typename Scalar, int Options, template<typename, int> class JointCollectionTpl>
  Scalar computeMechanicalEnergy(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data);

  ///
  /// \brief Computes the mechanical energy of the system.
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
  /// - data.mechanical_energy
  /// - data.kinetic_energy
  /// - data.potential_energy
  /// - data.liMi
  /// - data.oMi
  /// - data.v
  ///
  /// \return The total mechanical energy of the system in [J], stored in data.mechanical_energy.
  ///
  template<
    typename Scalar,
    int Options,
    template<typename, int> class JointCollectionTpl,
    typename ConfigVectorType,
    typename TangentVectorType>
  Scalar computeMechanicalEnergy(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data,
    const Eigen::MatrixBase<ConfigVectorType> & q,
    const Eigen::MatrixBase<TangentVectorType> & v);

} // namespace pinocchio

// IWYU pragma: begin_exports
#include "pinocchio/src/algorithm/energy.hxx"
// IWYU pragma: end_exports
