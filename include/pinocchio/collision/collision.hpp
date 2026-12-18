//
// Copyright (c) 2015-2024 CNRS INRIA
//

#pragma once

// IWYU pragma: begin_keep
#include <Eigen/Core>

#include <cassert>
#include <cstddef>
#include <stdexcept>
#include <ostream>
#include <algorithm>
#include <math.h>
#include <vector>

#include <boost/foreach.hpp>

#include <coal/collision_data.h>
#include <coal/BV/AABB.h>
#include <coal/collision_object.h>
#include <coal/math/transform.h>

#include "pinocchio/macros.hpp"

#include "pinocchio/spatial.hpp"
#include "pinocchio/multibody.hpp"
#include "pinocchio/algorithm/geometry.hpp"

#include "pinocchio/collision/config.hpp"
#include "pinocchio/collision/coal-pinocchio-conversions.hpp"
// IWYU pragma: end_keep

namespace pinocchio
{

  ///
  /// \brief Compute the collision status between a *SINGLE* collision pair.
  /// The result is store in the collisionResults vector.
  ///
  /// \param[in] geom_model the geometry model (const)
  /// \param[out] geom_data the corresponding geometry data, where computations are done.
  /// \param[in] pair_id The collsion pair index in the GeometryModel.
  /// \param[in,out] collision_request The collision request associated to the collision pair.
  ///
  /// \return Return true is the collision objects are colliding.
  /// \note The complete collision result is also available in geom_data.collisionResults[pair_id]
  ///
  bool computeCollision(
    const GeometryModel & geom_model,
    GeometryData & geom_data,
    const PairIndex pair_id,
    coal::CollisionRequest & collision_request);

  ///
  /// \brief Compute the collision status between a *SINGLE* collision pair.
  /// The result is store in the collisionResults vector.
  ///
  /// \param[in] geom_model the geometry model (const)
  /// \param[out] geom_data the corresponding geometry data, where computations are done.
  /// \param[in] pair_id The collsion pair index in the GeometryModel.
  ///
  /// \return Return true is the collision objects are colliding.
  /// \note The complete collision result is also available in geom_data.collisionResults[pair_id]
  ///
  bool computeCollision(
    const GeometryModel & geom_model, GeometryData & geom_data, const PairIndex pair_id);

  ///
  /// \brief Calls computeCollision for every active pairs of GeometryData.
  /// This function assumes that \ref updateGeometryPlacements has been called first.
  ///
  /// \param[in] geom_model: geometry model (const)
  /// \param[out] geom_data: corresponding geometry data (nonconst) where collisions are computed
  /// \param[in] stopAtFirstCollision if true, stop the loop over the collision pairs when the first
  /// collision is detected.
  ///
  /// \warning if stopAtFirstcollision = true, then the collisions vector will
  /// not be entirely fulfilled (of course).
  ///
  bool computeCollisions(
    const GeometryModel & geom_model,
    GeometryData & geom_data,
    const bool stopAtFirstCollision = false);

  ///
  /// Compute the forward kinematics, update the geometry placements and
  /// calls computeCollision for every active pairs of GeometryData.
  ///
  /// \tparam JointCollection Collection of Joint types.
  /// \tparam ConfigVectorType Type of the joint configuration vector.
  ///
  /// \param[in] model robot model (const)
  /// \param[out] data corresponding data (nonconst) where the forward kinematics results are stored
  /// \param[in] geom_model geometry model (const)
  /// \param[out] geom_data corresponding geometry data (nonconst) where distances are computed
  /// \param[in] q robot configuration.
  /// \param[in] stopAtFirstCollision if true, stop the loop over the collision pairs when the first
  /// collision is detected.
  ///
  /// \warning if stopAtFirstcollision = true, then the collisions vector will
  /// not be entirely fulfilled (of course).
  /// \note A similar function is available without model, data and q, not recomputing the forward
  /// kinematics.
  ///
  template<
    typename Scalar,
    int Options,
    template<typename, int> class JointCollectionTpl,
    typename ConfigVectorType>
  bool computeCollisions(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    DataTpl<Scalar, Options, JointCollectionTpl> & data,
    const GeometryModel & geom_model,
    GeometryData & geom_data,
    const Eigen::MatrixBase<ConfigVectorType> & q,
    const bool stopAtFirstCollision = false);

  ///
  /// \brief Compute the contact patch info associated with the collision pair given by pair_id.
  /// Note that an actual computation will only occur if the collision pair is indeed in collision
  /// (i.e. only if geom_data.collisionResult[pair_id].isCollision() is true).
  ///
  /// \param[in] geom_model the geometry model (const)
  /// \param[out] geom_data the corresponding geometry data, where computations are done.
  /// \param[in] pair_id The collsion pair index in the GeometryModel.
  ///
  /// \note The complete contact patch result is available in geom_data.contactPatchResults[pair_id]
  ///
  void computeContactPatch(
    const GeometryModel & geom_model, GeometryData & geom_data, const PairIndex pair_id);

  ///
  /// \brief Calls computeContactPatch for every collision pair.
  ///
  /// \param[in] geom_model the geometry model (const)
  /// \param[out] geom_data the corresponding geometry data, where computations are done.
  ///
  /// \note This function must be called after computeCollisions.
  ///
  void computeContactPatches(const GeometryModel & geom_model, GeometryData & geom_data);

  ///
  /// Compute the radius of the geometry volumes attached to every joints.
  ///
  /// \param[in] model Kinematic model of the system
  /// \param[in,out] geom_model Geometry model of the system
  /// \param[out] geom_data Geometry data of the system
  ///
  /// \sa GeometryData::radius
  ///
  template<typename Scalar, int Options, template<typename, int> class JointCollectionTpl>
  void computeBodyRadius(
    const ModelTpl<Scalar, Options, JointCollectionTpl> & model,
    const GeometryModel & geom_model,
    GeometryData & geom_data);

} // namespace pinocchio

// IWYU pragma: begin_exports
#include "pinocchio/src/collision/collision.hxx"
// IWYU pragma: end_exports
