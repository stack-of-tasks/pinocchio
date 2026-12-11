//
// Copyright (c) 2022 INRIA
//

#include <iostream>

#include "pinocchio/algorithm/geometry.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/parsers/srdf.hpp"

#include "pinocchio/collision/collision.hpp"
#include "pinocchio/collision/broadphase-manager.hpp"
#include "pinocchio/collision/broadphase.hpp"

#include <coal/broadphase/broadphase_dynamic_AABB_tree.h>

#include <vector>
#include <boost/filesystem.hpp>
#include <boost/test/unit_test.hpp>

using namespace pinocchio;

BOOST_AUTO_TEST_SUITE(BOOST_TEST_MODULE)

BOOST_AUTO_TEST_CASE(test_broadphase_with_empty_models)
{
  Model model;
  GeometryModel geom_model;
  GeometryData geom_data(geom_model);

  BroadPhaseManagerTpl<coal::DynamicAABBTreeCollisionManager> broadphase_manager(
    &model, &geom_model, &geom_data);

  BOOST_CHECK(broadphase_manager.check());
}

BOOST_AUTO_TEST_CASE(test_broadphase)
{
  Model model;
  Data data(model);
  GeometryModel geom_model;

  coal::CollisionGeometryPtr_t sphere_ptr(new coal::Sphere(0.5));
  sphere_ptr->computeLocalAABB();
  coal::CollisionGeometryPtr_t box_ptr(new coal::Box(0.5, 0.5, 0.5));
  box_ptr->computeLocalAABB();

  GeometryObject obj1("obj1", 0, SE3::Identity(), sphere_ptr);
  const GeomIndex obj1_index = geom_model.addGeometryObject(obj1);

  GeometryObject obj2("obj2", 0, SE3::Identity(), box_ptr);
  const GeomIndex obj2_index = geom_model.addGeometryObject(obj2);

  GeometryObject & go = geom_model.geometryObjects[obj1_index];

  GeometryData geom_data(geom_model);
  updateGeometryPlacements(model, data, geom_model, geom_data);

  BroadPhaseManagerTpl<coal::DynamicAABBTreeCollisionManager> broadphase_manager(
    &model, &geom_model, &geom_data);
  BOOST_CHECK(broadphase_manager.check());
  BOOST_CHECK(sphere_ptr.get() == go.geometry.get());

  coal::CollisionGeometryPtr_t sphere_new_ptr(new coal::Sphere(5.));
  sphere_new_ptr->computeLocalAABB();
  go.geometry = sphere_new_ptr;
  BOOST_CHECK(!broadphase_manager.check());
  BOOST_CHECK(sphere_ptr.get() != go.geometry.get());
  BOOST_CHECK(
    broadphase_manager.getCollisionObjects()[obj1_index].collisionGeometry().get()
    == sphere_ptr.get());
  BOOST_CHECK(
    broadphase_manager.getCollisionObjects()[obj2_index].collisionGeometry().get()
    == box_ptr.get());
  //  BOOST_CHECK(broadphase_manager.getObjects()[obj1_index]->collisionGeometry().get() ==
  //  sphere_ptr.get());
  BOOST_CHECK(
    broadphase_manager.getCollisionObjects()[obj1_index].collisionGeometry().get()
    != go.geometry.get());
  BOOST_CHECK(sphere_new_ptr.get() == go.geometry.get());

  broadphase_manager.update(false);
  BOOST_CHECK(
    broadphase_manager.getCollisionObjects()[obj1_index].collisionGeometry().get()
    != sphere_ptr.get());
  BOOST_CHECK(
    broadphase_manager.getCollisionObjects()[obj1_index].collisionGeometry().get()
    == go.geometry.get());
  //  BOOST_CHECK(broadphase_manager.getObjects()[obj_index]->collisionGeometry().get() ==
  //  go.geometry.get());

  BOOST_CHECK(broadphase_manager.check());
}

BOOST_AUTO_TEST_CASE(test_advanced_filters)
{
  const std::string filename =
    EXAMPLE_ROBOT_DATA_MODEL_DIR + std::string("/romeo_description/urdf/romeo_small.urdf");
  std::vector<std::string> packageDirs;
  const std::string meshDir =
    boost::filesystem::path(EXAMPLE_ROBOT_DATA_MODEL_DIR).parent_path().parent_path().string();
  packageDirs.push_back(meshDir);
  const std::string srdf_filename =
    EXAMPLE_ROBOT_DATA_MODEL_DIR + std::string("/romeo_description/srdf/romeo.srdf");

  Model model;
  pinocchio::urdf::buildModel(filename, pinocchio::JointModelFreeFlyer(), model);
  GeometryModel geom_model;
  pinocchio::urdf::buildGeom(model, filename, pinocchio::COLLISION, geom_model, packageDirs);
  geom_model.addAllCollisionPairs();
  pinocchio::srdf::removeCollisionPairs(model, geom_model, srdf_filename, false);

  GeometryData geom_data(geom_model);

  typedef BroadPhaseManagerTpl<coal::DynamicAABBTreeCollisionManager> BroadPhaseManager;
  for (size_t joint_id = 0; joint_id < (size_t)model.njoints; ++joint_id)
  {
    const GeometryObjectFilterSelectByJoint filter(joint_id);
    BroadPhaseManager manager(&model, &geom_model, &geom_data, filter);
    BOOST_CHECK(manager.check());
  }
}

BOOST_AUTO_TEST_CASE(test_collisions)
{
  const std::string filename =
    EXAMPLE_ROBOT_DATA_MODEL_DIR + std::string("/romeo_description/urdf/romeo_small.urdf");
  std::vector<std::string> packageDirs;
  const std::string meshDir =
    boost::filesystem::path(EXAMPLE_ROBOT_DATA_MODEL_DIR).parent_path().parent_path().string();
  packageDirs.push_back(meshDir);
  const std::string srdf_filename =
    EXAMPLE_ROBOT_DATA_MODEL_DIR + std::string("/romeo_description/srdf/romeo.srdf");

  Model model;
  pinocchio::urdf::buildModel(filename, pinocchio::JointModelFreeFlyer(), model);
  GeometryModel geom_model;
  pinocchio::urdf::buildGeom(model, filename, pinocchio::COLLISION, geom_model, packageDirs);
  geom_model.addAllCollisionPairs();
  pinocchio::srdf::removeCollisionPairs(model, geom_model, srdf_filename, false);

  Data data(model);
  GeometryData geom_data(geom_model), geom_data_broadphase(geom_model);

  pinocchio::srdf::loadReferenceConfigurations(model, srdf_filename, false);
  Eigen::VectorXd q = model.referenceConfigurations["half_sitting"];

  pinocchio::updateGeometryPlacements(model, data, geom_model, geom_data, q);
  pinocchio::updateGeometryPlacements(model, data, geom_model, geom_data_broadphase, q);

  BOOST_CHECK(computeCollisions(geom_model, geom_data) == false);
  BOOST_CHECK(computeCollisions(geom_model, geom_data, false) == false);

  BroadPhaseManagerTpl<coal::DynamicAABBTreeCollisionManager> broadphase_manager(
    &model, &geom_model, &geom_data_broadphase);
  std::cout << "map:\n" << geom_model.collisionPairMapping << std::endl;
  BOOST_CHECK(computeCollisions(broadphase_manager) == false);
  BOOST_CHECK(computeCollisions(broadphase_manager, false) == false);
  BOOST_CHECK(computeCollisions(model, data, broadphase_manager, q) == false);
  BOOST_CHECK(computeCollisions(model, data, broadphase_manager, q, false) == false);

  const int num_configs = 1000;
  for (int i = 0; i < num_configs; ++i)
  {
    Eigen::VectorXd q_rand = randomConfiguration(model);
    q_rand.head<7>() = q.head<7>();

    BOOST_CHECK(
      computeCollisions(model, data, broadphase_manager, q_rand)
      == computeCollisions(model, data, geom_model, geom_data, q_rand));
  }
}

BOOST_AUTO_TEST_CASE(test_collisions_gjk_warm_start)
{
  // Non-regression test for #2994: the broadphase path must store the updated GJK guess in
  // GeometryData::collisionRequests, as the plain loop over the collision pairs does.
  Model model;
  const JointIndex joint1 = model.addJoint(0, JointModelRZ(), SE3::Identity(), "joint1");
  const JointIndex joint2 = model.addJoint(
    0, JointModelRZ(), SE3(SE3::Matrix3::Identity(), SE3::Vector3(0.6, 0., 0.)), "joint2");
  Data data(model);

  // Offset the shapes from the joint axes, so their bounding boxes overlap at q = (0.3, pi).
  const SE3 offset(SE3::Matrix3::Identity(), SE3::Vector3(0.2, 0., 0.));
  GeometryModel geom_model;
  geom_model.addGeometryObject(GeometryObject(
    "ellipsoid1", joint1, offset, std::make_shared<coal::Ellipsoid>(0.12, 0.05, 0.05)));
  geom_model.addGeometryObject(GeometryObject(
    "ellipsoid2", joint2, offset, std::make_shared<coal::Ellipsoid>(0.12, 0.05, 0.05)));
  geom_model.addAllCollisionPairs();

  GeometryData geom_data(geom_model), geom_data_broadphase(geom_model);
  BOOST_CHECK(geom_data_broadphase.collisionRequests[0].enable_cached_gjk_guess);
  const coal::Vec3s initial_guess = geom_data_broadphase.collisionRequests[0].cached_gjk_guess;

  BroadPhaseManagerTpl<coal::DynamicAABBTreeCollisionManager> broadphase_manager(
    &model, &geom_model, &geom_data_broadphase);

  Eigen::VectorXd q(model.nq);
  q << 0.3, PI<double>();
  BOOST_CHECK(
    computeCollisions(model, data, broadphase_manager, q, false)
    == computeCollisions(model, data, geom_model, geom_data, q, false));

  const coal::Vec3s & guess = geom_data.collisionRequests[0].cached_gjk_guess;
  const coal::Vec3s & guess_broadphase = geom_data_broadphase.collisionRequests[0].cached_gjk_guess;
  BOOST_CHECK(!guess_broadphase.isApprox(initial_guess));
  BOOST_CHECK(guess_broadphase.isApprox(guess));
}

BOOST_AUTO_TEST_SUITE_END()
