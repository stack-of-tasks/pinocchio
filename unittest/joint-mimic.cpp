//
// Copyright (c) 2019 INRIA
//

#include "pinocchio/multibody/joint.hpp"
#include "pinocchio/multibody/liegroup.hpp"
#include "pinocchio/multibody.hpp"
#include "pinocchio/algorithm/check.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/algorithm/crba.hpp"

#include <boost/test/unit_test.hpp>
#include <boost/utility/binary.hpp>

using namespace pinocchio;

BOOST_AUTO_TEST_SUITE(BOOST_TEST_MODULE)

typedef Eigen::Matrix<double, 6, Eigen::Dynamic> Matrix6x;

template<typename JointModel>
void test_constraint_mimic(const JointModelBase<JointModel> & jmodel)
{
  typedef typename traits<JointModel>::JointDerived Joint;
  typedef typename traits<Joint>::JointDataDerived JointData;
  typedef ScaledJointMotionSubspaceTpl<double, 0, JointModel::NVExtended> ScaledConstraint;
  typedef JointMotionSubspaceTpl<Eigen::Dynamic, double, 0> ConstraintRef;

  JointData jdata = jmodel.createData();

  const double scaling_factor = 2.;
  ConstraintRef constraint_ref(jdata.S.matrix()), constraint_ref_shared(jdata.S.matrix());
  ScaledConstraint scaled_constraint(constraint_ref_shared, scaling_factor);

  BOOST_CHECK(constraint_ref.nv() == scaled_constraint.nv());

  typedef typename JointModel::TangentVector_t TangentVector_t;
  TangentVector_t v = TangentVector_t::Random();

  Motion m = scaled_constraint * v;
  Motion m_ref = scaling_factor * (Motion)(constraint_ref * v);

  BOOST_CHECK(m.isApprox(m_ref));

  {
    SE3 M = SE3::Random();
    typename ScaledConstraint::DenseBase S = M.act(scaled_constraint);
    typename ScaledConstraint::DenseBase S_ref = scaling_factor * M.act(constraint_ref);

    BOOST_CHECK(S.isApprox(S_ref));
  }

  {
    typename ScaledConstraint::DenseBase S = scaled_constraint.matrix();
    typename ScaledConstraint::DenseBase S_ref = scaling_factor * constraint_ref.matrix();

    BOOST_CHECK(S.isApprox(S_ref));
  }

  {
    Motion v = Motion::Random();
    typename ScaledConstraint::DenseBase S = v.cross(scaled_constraint);
    typename ScaledConstraint::DenseBase S_ref = scaling_factor * v.cross(constraint_ref);

    BOOST_CHECK(S.isApprox(S_ref));
  }

  // Test transpose operations
  {
    const Eigen::Index dim = ScaledConstraint::MaxDim;
    const Matrix6x Fin = Matrix6x::Random(6, dim);
    Eigen::MatrixXd Fout = scaled_constraint.transpose() * Fin;
    Eigen::MatrixXd Fout_ref = scaling_factor * (constraint_ref.transpose() * Fin);
    BOOST_CHECK(Fout.isApprox(Fout_ref));

    Force force_in(Force::Random());
    Eigen::MatrixXd Stf = (scaled_constraint.transpose() * force_in);
    Eigen::MatrixXd Stf_ref = scaling_factor * (constraint_ref.transpose() * force_in);
    BOOST_CHECK(Stf_ref.isApprox(Stf));
  }

  // CRBA Y*S
  {
    Inertia Y = Inertia::Random();
    Eigen::MatrixXd YS = Y * scaled_constraint;
    Eigen::MatrixXd YS_ref = scaling_factor * (Y * constraint_ref);

    BOOST_CHECK(YS.isApprox(YS_ref));
  }
}

/// A cubic spline whose knot range [-2, 4] holds the configurations the tests draw in [-1, 1]
/// and their image by the mimic transform q * 2.5 + 0.75.
JointModelSpline makeSpline()
{
  std::vector<SE3> ctrlFrames;
  for (int k = 0; k < 5; k++)
    ctrlFrames.push_back(SE3::Random());
  return JointModelSplineBuilder()
    .withControlFrameVector(ctrlFrames)
    .withDegree(3)
    .withOpenUniformKnots(-2., 4.)
    .build();
}

struct TestJointConstraint
{

  template<typename JointModel>
  void operator()(const JointModelBase<JointModel> &) const
  {
    JointModel jmodel;
    jmodel.setIndexes(1, 0, 0, 0);

    test_constraint_mimic(jmodel);
  }

  void operator()(const JointModelBase<JointModelRevoluteUnaligned> &) const
  {
    JointModelRevoluteUnaligned jmodel(1.5, 1., 0.);
    jmodel.setIndexes(1, 0, 0, 0);

    test_constraint_mimic(jmodel);
  }

  void operator()(const JointModelBase<JointModelPrismaticUnaligned> &) const
  {
    JointModelPrismaticUnaligned jmodel(1.5, 1., 0.);
    jmodel.setIndexes(1, 0, 0, 0);

    test_constraint_mimic(jmodel);
  }

  void operator()(const JointModelBase<JointModelSpline> &) const
  {
    JointModelSpline jmodel = makeSpline();
    jmodel.setIndexes(1, 0, 0, 0);

    test_constraint_mimic(jmodel);
  }
};

BOOST_AUTO_TEST_CASE(test_constraint)
{
  using namespace pinocchio;
  typedef boost::variant<
    JointModelRX, JointModelRY, JointModelRZ, JointModelRevoluteUnaligned, JointModelPX,
    JointModelPY, JointModelPZ, JointModelPrismaticUnaligned, JointModelSpline>
    Variant;

  boost::mpl::for_each<Variant::types>(TestJointConstraint());
}

template<typename JointModel, typename MimicConfigurationTransform, bool MimicIdentity>
void test_joint_mimic(const JointModelBase<JointModel> & jmodel)
{
  typedef typename traits<JointModel>::JointDerived Joint;
  typedef typename traits<Joint>::JointDataDerived JointData;

  JointData jdata = jmodel.createData();

  const double scaling_factor = MimicIdentity ? 1. : 2.5;
  const double offset = MimicIdentity ? 0 : 0.75;

  // test constructor
  JointModelMimic jmodel_mimic(jmodel.derived(), scaling_factor, offset);
  JointDataMimic jdata_mimic = jmodel_mimic.createData();

  // Non-const ref accessors trigger asserts, usefull const ref to call const ref accessors...
  const JointDataMimic & jdata_mimic_const_ref{jdata_mimic};
  BOOST_CHECK(&jdata_mimic_const_ref == &jdata_mimic); // sanity check

  BOOST_CHECK(jmodel_mimic.nq() == 0);
  BOOST_CHECK(jmodel_mimic.nv() == 0);

  BOOST_CHECK(jmodel_mimic.idx_q() == jmodel.idx_q());
  BOOST_CHECK(jmodel_mimic.idx_v() == jmodel.idx_v());

  typedef typename JointModel::ConfigVector_t ConfigVectorType;
  typedef typename LieGroup<JointModel>::type LieGroupType;
  ConfigVectorType q0 =
    LieGroupType().randomConfiguration(-ConfigVectorType::Ones(), ConfigVectorType::Ones());
  ConfigVectorType q0_mimic;
  MimicConfigurationTransform::run(q0, scaling_factor, offset, q0_mimic);

  jmodel.calc(jdata, q0_mimic);
  jmodel_mimic.calc(jdata_mimic, q0);

  BOOST_CHECK(((SE3)jdata.M).isApprox((SE3)jdata_mimic.M()));
  BOOST_CHECK((scaling_factor * jdata.S.matrix()).isApprox(jdata_mimic.S.matrix()));

  typedef typename JointModel::TangentVector_t TangentVectorType;

  q0 = LieGroupType().randomConfiguration(-ConfigVectorType::Ones(), ConfigVectorType::Ones());
  MimicConfigurationTransform::run(q0, scaling_factor, offset, q0_mimic);
  TangentVectorType v0 = TangentVectorType::Random();
  TangentVectorType v0_mimic = v0 * scaling_factor;
  jmodel.calc(jdata, q0_mimic, v0_mimic);
  jmodel_mimic.calc(jdata_mimic, q0, v0);

  BOOST_CHECK(((SE3)jdata.M).isApprox((SE3)jdata_mimic.M()));
  BOOST_CHECK((scaling_factor * jdata.S.matrix()).isApprox(jdata_mimic.S.matrix()));
  BOOST_CHECK(((Motion)jdata.v).isApprox((Motion)jdata_mimic.v()));
}

template<typename MimicConfigurationTransform, bool MimicIdentity>
struct TestJointMimic
{

  template<typename JointModel>
  void operator()(const JointModelBase<JointModel> &) const
  {
    JointModel jmodel;
    jmodel.setIndexes(1, 0, 0, 0);

    test_joint_mimic<JointModel, MimicConfigurationTransform, MimicIdentity>(jmodel);
  }

  void operator()(const JointModelBase<JointModelRevoluteUnaligned> &) const
  {
    JointModelRevoluteUnaligned jmodel(1.5, 1., 0.);
    jmodel.setIndexes(1, 0, 0, 0);

    test_joint_mimic<JointModelRevoluteUnaligned, MimicConfigurationTransform, MimicIdentity>(
      jmodel);
  }

  void operator()(const JointModelBase<JointModelPrismaticUnaligned> &) const
  {
    JointModelPrismaticUnaligned jmodel(1.5, 1., 0.);
    jmodel.setIndexes(1, 0, 0, 0);

    test_joint_mimic<JointModelPrismaticUnaligned, MimicConfigurationTransform, MimicIdentity>(
      jmodel);
  }

  void operator()(const JointModelBase<JointModelSpline> &) const
  {
    JointModelSpline jmodel = makeSpline();
    jmodel.setIndexes(1, 0, 0, 0);

    test_joint_mimic<JointModelSpline, MimicConfigurationTransform, MimicIdentity>(jmodel);
  }
};

BOOST_AUTO_TEST_CASE(test_joint)
{
  using namespace pinocchio;
  typedef boost::variant<
    JointModelRX, JointModelRY, JointModelRZ, JointModelRevoluteUnaligned, JointModelPX,
    JointModelPY, JointModelPZ, JointModelPrismaticUnaligned, JointModelSpline>
    VariantLinear;

  typedef boost::variant<JointModelRUBX, JointModelRUBY, JointModelRUBZ> VariantUnboundedRevolute;

  // Test specific transforms for non trivial affine values
  boost::mpl::for_each<VariantLinear::types>(TestJointMimic<LinearAffineTransform, false>());
  boost::mpl::for_each<VariantUnboundedRevolute::types>(
    TestJointMimic<UnboundedRevoluteAffineTransform, false>());
}

BOOST_AUTO_TEST_CASE(test_transform_linear_affine)
{
  typedef JointModelRX::ConfigVector_t ConfigVectorType;
  double scaling = 1., offset = 0.;

  ConfigVectorType q0 = ConfigVectorType::Random();
  ConfigVectorType q1;
  LinearAffineTransform::run(q0, scaling, offset, q1);
  BOOST_CHECK(q0 == q1);

  scaling = 2.5;
  offset = 1.5;
  LinearAffineTransform::run(ConfigVectorType::Zero(), scaling, offset, q1);
  BOOST_CHECK(q1 == ConfigVectorType::Constant(offset));

  LinearAffineTransform::run(q0, scaling, offset, q1);
  BOOST_CHECK((scaling * q0 + ConfigVectorType::Ones() * offset) == q1);
}

BOOST_AUTO_TEST_CASE(test_transform_linear_revolute_unbounded)
{
  typedef JointModelRUBX::ConfigVector_t ConfigVectorType;
  double scaling = 1., offset = 0.;

  ConfigVectorType q0 = ConfigVectorType::Random().normalized();
  ConfigVectorType q1;
  UnboundedRevoluteAffineTransform::run(q0, scaling, offset, q1);
  BOOST_CHECK(q0.isApprox(q1));

  scaling = 2.5;
  offset = 1.5;
  UnboundedRevoluteAffineTransform::run(q0, scaling, offset, q1);
  const double theta = atan2(q0[1], q0[0]);
  BOOST_CHECK(
    q1
    == ConfigVectorType(math::cos(theta * scaling + offset), math::sin(theta * scaling + offset)));
}

BOOST_AUTO_TEST_CASE(test_joint_generic_cast)
{
  JointModelRX jmodel_ref;
  jmodel_ref.setIndexes(1, 2, 3, 3);

  JointModelMimic jmodel(jmodel_ref, 2., 1.);
  jmodel.setIndexes(2, -1, -1, 3);

  BOOST_CHECK(jmodel.idx_q() == jmodel_ref.idx_q());
  BOOST_CHECK(jmodel.idx_v() == jmodel_ref.idx_v());

  JointModel jmodel_generic(jmodel);
  jmodel_generic.setIndexes(2, -2, -2, 3);

  BOOST_CHECK(jmodel_generic.id() == jmodel.id());
}

// Joint collection without JointModelMimicTpl.
template<typename _Scalar, int _Options>
struct RevoluteJointCollectionTpl
{
  typedef _Scalar Scalar;
  static constexpr int Options = _Options;

  typedef JointModelRevoluteTpl<Scalar, Options, 0> JointModelRX;
  typedef JointModelRevoluteTpl<Scalar, Options, 1> JointModelRY;
  typedef JointModelRevoluteTpl<Scalar, Options, 2> JointModelRZ;
  typedef boost::variant<JointModelRX, JointModelRY, JointModelRZ> JointModelVariant;

  typedef JointDataRevoluteTpl<Scalar, Options, 0> JointDataRX;
  typedef JointDataRevoluteTpl<Scalar, Options, 1> JointDataRY;
  typedef JointDataRevoluteTpl<Scalar, Options, 2> JointDataRZ;
  typedef boost::variant<JointDataRX, JointDataRY, JointDataRZ> JointDataVariant;
};

BOOST_AUTO_TEST_CASE(test_collection_without_mimic)
{
  typedef ModelTpl<double, 0, RevoluteJointCollectionTpl> RevoluteModel;
  typedef DataTpl<double, 0, RevoluteJointCollectionTpl> RevoluteData;

  // ModelTpl::addJoint
  RevoluteModel model;
  const JointIndex j1 = model.addJoint(0, JointModelRZ(), SE3::Identity(), "j1");
  model.addJointFrame(j1);
  const JointIndex j2 = model.addJoint(j1, JointModelRX(), SE3::Identity(), "j2");
  model.addJointFrame(j2);
  BOOST_CHECK(model.mimicking_joints.empty());

  // DataTpl(const ModelTpl &) and ModelTpl::check(const DataTpl &)
  RevoluteData data(model);
  BOOST_CHECK(model.check(data));

  // buildReducedModel
  const std::vector<JointIndex> joints_to_lock = {j1};
  RevoluteModel reduced_model =
    buildReducedModel(model, joints_to_lock, Eigen::VectorXd::Zero(model.nq));
  BOOST_CHECK(reduced_model.njoints == model.njoints - 1);
}

/// A spline joint mimicking a revolute joint, q_spline = scaling * q + offset, against the same
/// tree where the spline coordinate is free: the kinematics agree for (q, scaling * q + offset),
/// and the generalized forces and the mass matrix project with G = [1; scaling]. The motion
/// subspace of the spline depends on its configuration, so the mimic must use the subspace at the
/// current one.
BOOST_AUTO_TEST_CASE(test_mimic_spline)
{
  std::vector<SE3> ctrlFrames;
  for (int k = 0; k < 5; k++)
    ctrlFrames.push_back(SE3::Random());
  const JointModelSpline spline = JointModelSplineBuilder()
                                    .withControlFrameVector(ctrlFrames)
                                    .withDegree(3)
                                    .withOpenUniformKnots(0., 1.)
                                    .build();

  // q in [-1, 1] maps into [0.1, 0.9], inside the spline domain [0, 1].
  const double scaling = 0.4, offset = 0.5;
  const SE3 p1 = SE3::Random(), p2 = SE3::Random();
  const Inertia Y1 = Inertia::Random(), Y2 = Inertia::Random();

  Model model_mimic, model_full;
  JointIndex j = model_mimic.addJoint(0, JointModelRX(), p1, "rx");
  model_mimic.appendBodyToJoint(j, Y1);
  j = model_mimic.addJoint(
    j, JointModelMimic(spline, model_mimic.joints[1], scaling, offset), p2, "spline");
  model_mimic.appendBodyToJoint(j, Y2);

  j = model_full.addJoint(0, JointModelRX(), p1, "rx");
  model_full.appendBodyToJoint(j, Y1);
  j = model_full.addJoint(j, spline, p2, "spline");
  model_full.appendBodyToJoint(j, Y2);

  BOOST_CHECK_EQUAL(model_mimic.nq, 1);
  Data data_mimic(model_mimic), data_full(model_full);

  Eigen::MatrixXd G(2, 1);
  G << 1., scaling;
  for (int trial = 0; trial < 5; ++trial)
  {
    const Eigen::VectorXd q = Eigen::VectorXd::Random(1), v = Eigen::VectorXd::Random(1),
                          a = Eigen::VectorXd::Random(1);
    const Eigen::Vector2d qf(q[0], scaling * q[0] + offset);
    const Eigen::VectorXd vf = G * v, af = G * a;

    forwardKinematics(model_mimic, data_mimic, q, v, a);
    forwardKinematics(model_full, data_full, qf, vf, af);
    BOOST_CHECK(data_mimic.oMi[2].isApprox(data_full.oMi[2]));
    BOOST_CHECK(data_mimic.v[2].isApprox(data_full.v[2]));
    BOOST_CHECK(data_mimic.a[2].isApprox(data_full.a[2]));

    const Eigen::VectorXd tau = rnea(model_mimic, data_mimic, q, v, a);
    const Eigen::VectorXd tau_full = rnea(model_full, data_full, qf, vf, af);
    BOOST_CHECK(tau.isApprox(G.transpose() * tau_full, 1e-10));

    crba(model_mimic, data_mimic, q, Convention::WORLD);
    crba(model_full, data_full, qf, Convention::WORLD);
    data_full.M.triangularView<Eigen::StrictlyLower>() =
      data_full.M.transpose().triangularView<Eigen::StrictlyLower>();
    BOOST_CHECK(data_mimic.M.isApprox(G.transpose() * data_full.M * G, 1e-10));
  }
}
BOOST_AUTO_TEST_SUITE_END()
