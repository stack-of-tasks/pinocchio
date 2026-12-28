# Changelog

All notable changes to this project will be documented in this file.

Change that doesn't affect end user should not be listed:
- CI change
- Github specific file change

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]

### Added
- Add second-order partial derivatives of the Articulated Body Algorithm (forward dynamics) with respect to joint configuration, velocity and torque ([#2891](https://github.com/stack-of-tasks/pinocchio/pull/2891))
- Add Python bindings of the second-order RNEA and ABA derivatives (`computeRNEASecondOrderDerivatives`, `computeABASecondOrderDerivatives`) and of the related `Data` tensors ([#2891](https://github.com/stack-of-tasks/pinocchio/pull/2891))

## [4.2.0] - 2026-12-23

### Added
- Make the spline joint (`JointModelSplineTpl`) mimicable: its configuration is mapped linearly by `JointModelMimicTpl` ([#2985] (https://github.com/stack-of-tasks/pinocchio/pull/2985))
- Make joint with non constant motion subspace mimicale by updating it in `JointModelMimicTpl::calc`. It is now refreshed from the mimicking joint at every call. ([#2985] (https://github.com/stack-of-tasks/pinocchio/pull/2985))
- Add allocation argument to DataTpl to handle heavy memory allocation due to tensors ([#2953] (https://github.com/stack-of-tasks/pinocchio/pull/2953))
- Add functions to load MJCF from XML content ([#2952](https://github.com/stack-of-tasks/pinocchio/pull/2952))
- Add core single-precision Python bindings through the `pinocchio.float32` module ([#2942](https://github.com/stack-of-tasks/pinocchio/pull/2942))
- Add `DataTpl::lastChild` deprecation notice in Python binding ([#2928](https://github.com/stack-of-tasks/pinocchio/pull/2927))
- Add spline joint (JointModelSplineTpl) to default joint collection ([#2784](https://github.com/stack-of-tasks/pinocchio/pull/2784))
  - Python example [here](./examples/spline-joint.py) and [here](./examples/spline-joint-knee.py)
- Add `EllipsoidPointConstraintModelTpl`/`EllipsoidPointConstraintDataTpl`, a scalar constraint keeping a
  material point on the surface of an ellipsoid. The residual is scaled to be homogeneous to a length (the
  signed distance to the surface to first order), and its gradient is exact away from the surface too. It is
  part of the default constraint collection and is exposed to Python, along with the
  `examples/ellipsoid-point-constraint-kinematics.py` example
- Add `ConstantLengthConstraintModelTpl`/`ConstantLengthConstraintDataTpl`, a scalar constraint enforcing a
  constant distance between two material points. It is part of the default constraint collection
  (`ConstraintModelTpl`/`ConstraintDataTpl` variants) and is exposed to Python, along with two
  examples visualized with Viser: `examples/constant-length-constraint-kinematics.py` (constrained
  forward kinematics of a four-bar linkage) and `examples/constant-length-constraint-3d.py`
  (constrained forward dynamics of a spherical pendulum)
- Add capsule geometry support to `ViserVisualizer` ([#2982](https://github.com/stack-of-tasks/pinocchio/pull/2982))

### Fixed
- Fix `addFrame` to ignore frame without inertial to preserse parent body's CoM ([#2929](https://github.com/stack-of-tasks/pinocchio/pull/2929))
- Fix scalar-generic Python bindings ([#2939](https://github.com/stack-of-tasks/pinocchio/pull/2939))
- Fix `ellipsoid-joint-kinematics.py` example ([#2935](https://github.com/stack-of-tasks/pinocchio/pull/2935))
- Fix `biais` typo in documentation and comments (English is `bias`) ([#2936](https://github.com/stack-of-tasks/pinocchio/pull/2936))
- Fix GCC 10 compilation of aligned matrix map comparisons ([#2930](https://github.com/stack-of-tasks/pinocchio/issues/2930))
- Fix MJCF parser dropping the `pos`/`quat` of a fixed base root body, which offset the whole kinematic tree and left its inertia at the origin ([#2934](https://github.com/stack-of-tasks/pinocchio/pull/2934))
- Fix MJCF parser placing the sites of a jointless body relative to its parent body instead of its supporting joint ([#2934](https://github.com/stack-of-tasks/pinocchio/pull/2934))
- Fix `GeometryModel::collisionPairMapping` not being updated in `removeGeometryObject` ([#2937](https://github.com/stack-of-tasks/pinocchio/pull/2937)
- Fix `beta_alt` sign flip in small-angle Taylor expansion of quaternion Log map (log6) ([#2955](https://github.com/stack-of-tasks/pinocchio/pull/2955))
- Fix doxygen documentation generation ([#2970](https://github.com/stack-of-tasks/pinocchio/pull/2970))
- Fix the use of spline joint with more joints in the model ([#2975](https://github.com/stack-of-tasks/pinocchio/pull/2975))
- Reject missing joint frames during model reduction instead of reading past the frame vector ([#2960](https://github.com/stack-of-tasks/pinocchio/pull/2960))
- Forward the model name, the gravity (inherited from the parent model) and the joint armature in `appendModel` ([#2976](https://github.com/stack-of-tasks/pinocchio/pull/2976))
- Fix MJCF body-based connect constraints to express body-local anchors in supporting-joint coordinates ([#2961](https://github.com/stack-of-tasks/pinocchio/pull/2961)).
- Fix `RobotWrapper.buildReducedRobot` crash when called with a RobotWrapper without visual and geometry model ([#2981](https://github.com/stack-of-tasks/pinocchio/pull/2981))
- Fix MJCF body-based weld constraints to express them in supporting-joint coordinates ([#2984](https://github.com/stack-of-tasks/pinocchio/pull/2984)).
- Fix joint accelerations in `aba` with `Convention::LOCAL` when world placements are missing or stale ([#2996](https://github.com/stack-of-tasks/pinocchio/pull/2996))
- Fix compilation of `ModelTpl`, `DataTpl`, `checkData` and `buildReducedModel` with a joint collection without mimic joint ([#2997](https://github.com/stack-of-tasks/pinocchio/pull/2997))
- `aba` cleanup ([#3003](https://github.com/stack-of-tasks/pinocchio/pull/3003)):
  - Fix the world body forces `Data::of` not being propagated to the parents at the end of `aba` with `Convention::WORLD` and external forces
  - The root entries `Data::f[0]` and `Data::of[0]` are now left untouched by `aba`, as for `rnea`
- Fix `DataTpl::dhg` computation in `computeAllTerms` ([#3004](https://github.com/stack-of-tasks/pinocchio/pull/3004))
- Fix the broadphase collision callback dropping the GJK warm start stored in `GeometryData::collisionRequests` ([#2999](https://github.com/stack-of-tasks/pinocchio/pull/2999))
- Fix Doxygen warnings and errors ([#3006](https://github.com/stack-of-tasks/pinocchio/pull/3006))

### Changed
- Set `PINOCCHIO_MODEL_DIR` a cached CMake variable to allow when cross-compiling to run tests in a target architecture ([#3002](https://github.com/stack-of-tasks/pinocchio/pull/3002))

## [4.1.0] - 2026-07-07

### Added

- URDF v1.2 support ([#2909](https://github.com/stack-of-tasks/pinocchio/pull/2909)):
  - Capsule geometry parsed directly as `CAPSULE` collision/visual shape
  - Extended joint limits: `acceleration`, `jerk` read from URDF v1.2 `<limit>` element
    - New `ModelTpl` fields: `lowerAccelerationLimit`, `upperAccelerationLimit`, `lowerJerkLimit`, `upperJerkLimit`
    (tangent-space vectors, default -inf/+inf)
    - Extended `ModelTpl::addJoint` overload to accept `min_acceleration`, `max_acceleration`, `min_jerk`, `max_jerk` parameters
- Add `PINOCCHIO_BUILD_BINDING_WITH_PCH` CMake option to use PCH to build Python bindings (default OFF) ([#2886](https://github.com/stack-of-tasks/pinocchio/pull/2886))
- Add PINOCCHIO_BUILD_VISUALIZERS option ([#2900](https://github.com/stack-of-tasks/pinocchio/pull/2900))

### Fixed

- Use _WIN32 definition instead of WIN32 ([#2900](https://github.com/stack-of-tasks/pinocchio/pull/2900))
- Remove extra `}` in modernize_target_link_libraries function ([#2900](https://github.com/stack-of-tasks/pinocchio/pull/2900))
- Fix `loadFromStringStream` unable to parse `-inf/+inf` values (broke Python pickle of models with acceleration/jerk limits) ([#2909](https://github.com/stack-of-tasks/pinocchio/pull/2909))
- Fix Viser visualizer: apply URDF `<mesh scale>` to mesh vertices instead of scaling the link translation ([#2878](https://github.com/stack-of-tasks/pinocchio/pull/2878))
- Fix build issue with g++ 12 ([#2890](https://github.com/stack-of-tasks/pinocchio/pull/2890))
- Fix useless memory allocation in Python checkers ([#2897](https://github.com/stack-of-tasks/pinocchio/pull/2897) and [#2907](https://github.com/stack-of-tasks/pinocchio/pull/2907))
- Fix Eigen 5 support ([#2886](https://github.com/stack-of-tasks/pinocchio/pull/2886))

### Changed

- nix: switch to flakoboros ([#2882](https://github.com/stack-of-tasks/pinocchio/pull/2882))
- CMake: optionalize `DOXYGEN_USE_MATHJAX` (default to OFF) ([#2915](https://github.com/stack-of-tasks/pinocchio/pull/2915))


## [4.0.0] - 2026-04-13

### Highlights

- `lcaba` algorithm:
  - Compute forward dynamics for constrained system with closed kinematics loops
  - [Python example here](./examples/simulation-lcaba.py)
- New constraint API:
  - `PointContactConstraintModelTpl`, `PointAnchorConstraintModelTpl`, `FrameAnchorConstraintModelTpl`, `JointLimitConstraintModelTpl` and `JointFrictionConstraintModelTpl` constraint models
  - Each constraint model is associated to its own constraint data
  - Variants `ConstraintModelTpl`/`ConstraintDataTpl` encapsulate all constraints models and data
  - Delassus operator API: `DelassusOperatorDenseTpl`, `DelassusOperatorSparseTpl`, `DelassusOperatorCholeskyExpressionTpl`, `DelassusOperatorRigidBodyTpl`
  - These operators are tightly linked to the new constraints API
    All these operators compute the same mathematical operator $J M^{-1} J^T$ ($J$ is the constraints jacobian, $M^{-1}$ is the inverse of the mass matrix),
    but with different algorithms and internal optimizations
- `ADMMConstraintSolverTpl` and `PGSConstraintSolverTpl` algorithms:
  - Solve constrained dynamics expressed with the new constraint API
  - Python examples [here](./examples/admm-constraint-solver.py) and [here](./examples/g1-constraint-simulation.py).
    These examples show how to use each constraint model, how to build a constraint problem, how to compute the associated Delassus operator and how to solve it
- New [header convention](./development/convention.md)
  - Introduce omnibus headers:
    - `pinocchio/math.hpp`
    - `pinocchio/spatial.hpp`
    - `pinocchio/mutlibody.hpp`
    - ...

### Added
- Add `lcaba` algorithm in `pinocchio/algorithm/loop-constrained-aba.hpp`
  - Compute forward dynamics for constrained system with closed kinematics loops
- Add `computeJointMinimalOrdering` in `pinocchio/constraints.hpp`
  - Compute joint processing order for `lcaba`
- Add new constraint API in `pinocchio/constraints.hpp`
  - `PointContactConstraintModel`: models a unilateral contact constraint with coulomb friction cone
  - `PointAnchorConstraintModel`: models a point-wise equality constraint (bilateral constraint)
  - `FrameAnchorConstraintModel`: models a frame-wise equality constraint (bilateral constraint)
  - `JointLimitConstraintModel`: models a component-wise joint limit lower/upper bound constraint
  - `JointFrictionConstraintModel`: models a component-wise joint friction lower/upper bound constraint
- Add new Delassus API in `pinocchio/algorithm/delassus.hpp`
- Add `ADMMConstraintSolverTpl` in `pinocchio/algorithm/solvers/admm-solver.hpp`
  - Solve constrained dynamics using an ADMM algorithm
- Add `PGSConstraintSolverTpl` in `pinocchio/algorithm/solvers/pgs-solver.hpp`
  - Solve constrained dynamics using a projected Gauss Siedel algorithm
- Add new functions in `pinocchio/multibody/liegroup.hpp`
  - `tangentMap`: transforms a configuration variation into a small variation expressed in the parametric space
  - `tangentMapProduct` and `tangentMapTransport`: apply `tangentMap` while exploiting sparsity
- Add mimic joint support for all Lie group related algorithms
- Add new methods to `JointModelBase`:
  - `jointQrows` and `jointQcols` that make selections of size `NQ`
  - `jointQVMap` that make selections of size `NQ x NV`
  - `lieGroup` that returns the Lie group instance associated to a joint
- Add `lieGroup` function that returns the Lie group instance associated to a model
- Add new `mjcf::buildModel` overload to load new constraint API from MJCF
- Add new `sdf::buildModel` overload to load new constraint API from SDF
- Add new Python functions to load MJCF model:
  - Add `pinocchio.buildModelFromMJCFAndRootJoint` load model with a custom root joint
  - Add `pinocchio.buildModelAndConstraintFromMJCF` load model and constraints (new API)
  - Add `pinocchio.buildModelAndLegacyConstraintFromMJCF` load model and constraints (old API)
- Add Python example showcasing the [candlewick visualizer](./examples/candlewick-viewer-solo.py)
- Add `PINOCCHIO_DISABLE_UNSUPPORTED_WARNINGS` C++ definition to disable unsupported algorithm warnings
- Add `PINOCCHIO_BUILD_MPFR_TESTING` CMake option to build MPFR tests
- Add `pinocchio/utils/alloca.hpp`: Helpers for mapping stack allocation for Eigen::Map
- Add `pinochio/container/eigen-storage.hpp`: Introduce `internal::EigenStorageTpl`
- Add `pinochio/container/matrix-stack.hpp`: Introduce `internal::MatrixStackTpl`
- Add `pinochio/container/double-entry-container.hpp`: Introduce `internal::DoubleEntryContainer`
- Add `internal::MatrixBlockElementTpl` in `math.hpp`
- Add `internal::BlockDiagonalMatrixTpl` in `math.hpp`
- Add `internal::matrix_product` in `math.hpp`
- Add `internal::matrix_inversion` in `math.hpp`
- Add `internal::matrix_inversion_code_generated` in `math.hpp`
- Add support to `libsdformat` > 14

### Changed
- C++17 is now the minimal supported version of the C++ standard. Check [cppreference](https://en.cppreference.com/w/cpp/compiler_support/17) to see if your compiler supports it.
- Introduce new header convention [described here](./development/convention.md)
  - Omnibus header as default pinocchio include
  - Replace headers guards by `#pragma once`
- Bindings/python: Add missing arg names in `visualizer-visitor.hpp`
- Renamed `PINOCCHIO_PRAGMA_DEPRECATED_HEADER` to `PINOCCHIO_MOVED_HEADER`
- Docs: update documentation stylesheet, fix some Doxygen config options
- Replace `hpp-fcl` by `coal` (see `doc/_porting.md`):
  - C++:
    - Deprecate `pinocchio/multibody/fcl.hpp` moved at `pinocchio/multibody/coal.hpp`
    - Deprecate `pinocchio/serialization/fcl.hpp` moved at `pinocchio/serialization/coal.hpp`
    - Deprecate `pinocchio/collision/fcl-pinocchio-conversions.hpp` moved at `pinocchio/collision/coal-pinocchio-conversions.hpp`
    - Deprecate `pinocchio/bindings/python/collision/fcl/transform.hpp` moved at `pinocchio/bindings/python/collision/coal/transform.hpp`
    - Deprecate `pinocchio::toFclTransform3f` replaced by `pinocchio::toCoalTransform3s`
    - Deprecate `PINOCCHIO_WITH_HPP_FCL` replaced by `PINOCCHIO_WITH_COLLISION`
  - Python:
    - Deprecate `pinocchio.WITH_HPP_FCL` and `pinocchio.WITH_HPP_FCL_BINDINGS` replaced by `pinocchio.WITH_COLLISION`
    - Deprecate `pinocchio.hppfcl` replaced by `pinocchio.coal`
    - Deprecate `buildModelFromMJCF(filename, root_joint, root_joint_name)` replaced by `buildModelFromMJCFAndRootJoint` and `buildModelAndLegacyConstraintsFromMJCF`
    - Deprecate `buildModelFromSdf` replaced by `buildModelAndLegacyConstraintsFromSdf`
- Don't use `Eigen::aligned_allocator`:
  - Deprecate `PINOCCHIO_ALIGNED_STD_VECTOR` replaced by `std::vector`
  - Deprecate `PINOCCHIO_STD_VECTOR_WITH_EIGEN_ALLOCATOR` replaced by `std::vector`
  - Deprecate `pinocchio::container::aligned_vector` replaced by `std::allocator`
  - Deprecate `pinocchio/container/aligned-vector.hpp`
  - Deprecate `pinocchio::python::StdAlignedVectorPythonVisitor`
- Deprecate `pinocchio/bindings/python/multibody/joint/joint.hpp` replaced by `pinocchio/bindings/python/multibody/joint/joint-model.hpp`
- Deprecate Python bindings headers already implemented in eigenpy:
  - `pinocchio/bindings/python/utils/registration.hpp` replaced by `eigenpy/registration.hpp`
  - `pinocchio/bindings/python/utils/copyable.hpp` replaced by `eigenpy/copyable.hpp`
  - `pinocchio/bindings/python/utils/deprecation.hpp` replaced by `eigenpy/deprecation-policy.hpp`
- Following algorithms are now unsupported algorithms (no more deprecated):
  - `forwardDynamics`
  - `impulseDynamics`
  - `getKKTContactDynamicMatrixInverse`
- Change arguments in `initConstraintDynamics`
- Change arguments in `BaumgarteCorrectorParametersTpl` constructor: scalar are used instead of vectors
- Deprecate `ContactCholeskyDecompositionTpl`, replaced by  `ConstraintCholeskyDecompositionTpl`
- Deprecate `DelassusCholeskyExpressionTpl`, replaced by  `DelassusOperatorCholeskyExpressionTpl`
- Major refactorization of `ConstraintCholeskyDecompositionTpl` to ease online resizing
- Deprecate `ConstraintCholeskyDecompositionTpl::allocate` replaced by `ConstraintCholeskyDecompositionTpl::rebuild`
- Change arguments in `ConstraintCholeskyDecompositionTpl` constructor

### Removed
- Remove all warnings with G++ and Clang
- Remove unused headers `deprecated-macros.hpp` and `deprecated-namespaces.hpp`
- Remove header `pinocchio/deprecation.hpp`, directly use generated `pinocchio/deprecated.hpp`
- macros.hpp: remove macros already provided by jrl-cmakemodules
- Remove pinocchio 3 deprecated files and functions (see `doc/_porting/porting-3-to-4.md`)
- Remove `PINOCCHIO_WITH_CXX{11,14,17}_SUPPORT` defines
- Remove support to coal < 3
- Remove support to eigenpy < 3
- Eigen 3.4 is now the minimal required version of Eigen:
  - Remove Eigen < 3.4 workaround
  - Remove `PINOCCHIO_WITH_EIGEN_TENSOR_MODULE` define
- Boost 1.74 is the minimal Boost supported version:
  - Remove Boost < 1.74 workaround
- pkg-config file are no more generate
- PyPy interpreter is no more supported
- Use `RTSan` instead of `EIGEN_RUNTIME_NO_MALLOC`:
  - Remove `CHECK_RUNTIME_MALLOC` CMake option
  - Remove `PINOCCHIO_EIGEN_CHECK_MALLOC` C++ definition
  - Deprecate `PINOCCHIO_EIGEN_MALLOC*` macros
- Remove `gettimeofday` definition on Windows
- Remove `operator-(timeval, timeval)` definition

## [3.9.0] - 2026-01-05

### Added
- Add pixi-build support ([#2802](https://github.com/stack-of-tasks/pinocchio/pull/2802))
- Python: add overload of `BaseVisualizer::play()` to `VisualizerPythonVisitor` ([#2796](https://github.com/stack-of-tasks/pinocchio/pull/2796))
- ROS: added jrl_cmakemodules dependency ([#2789](https://github.com/stack-of-tasks/pinocchio/pull/2789))
- Add docker images ([#2776](https://github.com/stack-of-tasks/pinocchio/pull/2776))
- Add names to joints that are inside a composite joint ([#2786](https://github.com/stack-of-tasks/pinocchio/pull/2786))
- Add color support for robot meshes in Viser ([#2793](https://github.com/stack-of-tasks/pinocchio/pull/2793))
- Add Realtime Sanitizer (RTSan) uniittest and CI to track dynamic allocations in main API ([#2809](https://github.com/stack-of-tasks/pinocchio/pull/2809))
- Add Ellipsoid Joint (3-DOF surface constraint), get ready for biomechanics ([#2797](https://github.com/stack-of-tasks/pinocchio/pull/2797))

### Changed
- Python version update ([#2802](https://github.com/stack-of-tasks/pinocchio/pull/2802)):
  - Project is now tested with Python 3.10 and 3.14
  - Python 3.10 is the minimal supported Python version
- Homogenize python viewers examples ([#2771](https://github.com/stack-of-tasks/pinocchio/pull/2771))

### Fixed
- Remove pixi 0.57 warnings ([#2802](https://github.com/stack-of-tasks/pinocchio/pull/2802))
- CMake: use `sdformat.cmake` from `jrl-cmakemodules` ([#2800](https://github.com/stack-of-tasks/pinocchio/pull/2800))
- Fix doxygen document hierarchy ([#2811](https://github.com/stack-of-tasks/pinocchio/pull/2811))
- Fix `appendModel` issues ([#2807](https://github.com/stack-of-tasks/pinocchio/pull/2807)):
  - Bad inertia transformation when multiple frame with inertia have non null placement
  - Undefined behavior when more than two frame was attached to universe
- Simplify and fix DAE loading in Viser visualizer ([#2830](https://github.com/stack-of-tasks/pinocchio/pull/2830))

### Removed
- Remove CMake < 3.22 details ([#2790](https://github.com/stack-of-tasks/pinocchio/pull/2790))

## [3.8.0] - 2025-09-17

### Added
- Continuous joints can now be parsed as mimic from a urdf file ([#2756](https://github.com/stack-of-tasks/pinocchio/pull/2756))
- Beta version of Viser visualizer ([#2718](https://github.com/stack-of-tasks/pinocchio/pull/2718))
- Add `pinocchio::graph::ModelGraph` class
  - Simple API to build a model
  - Manage joint offset
  - Create a `pinocchio::Model` with any frame as root frame
  - Create a `pinocchio::Model` with any joint as root joint
  - Reliably merge two models with `pinocchio::graph::mergeGraphs` function
  - Reliably fix joints at any configuration with `pinocchio::graph::fixJointsGraph`
  - [C++ example](./examples/model-graph.cpp)
  - [Python example](./examples/model-graph.py)
  - Create a `pinocchio::geometryModel` using a `pinocchio::graph::ModelGraph`
  - [Python example](./examples/model-graph-geometry.py)
- Add `pinocchio::graph::ModelConfigurationConverter` class
  - Convert configuration or tangent vector from two model with different root
  - [C++ example](./examples/model-configuration-converter.cpp)
  - [Python example](./examples/model-configuration-converter.py)
- CMake: Added support for `BUILD_STANDALONE_PYTHON_INTERFACE` ([#2714](https://github.com/stack-of-tasks/pinocchio/pull/2714))

### Fixed
- Set axis of unaligned mimic joint ([#2763](https://github.com/stack-of-tasks/pinocchio/pull/2763))
- Fixed explicit conversions to Scalar type in log.hxx ([#2730](https://github.com/stack-of-tasks/pinocchio/pull/2730))
- Check row dimensions of input Jacobians when computing kinematics Jacobian ([#2684](https://github.com/stack-of-tasks/pinocchio/pull/2684))
- Fix case joint_id == 0 in getJointKinematicHessian ([#2705](https://github.com/stack-of-tasks/pinocchio/pull/2705))
- Fix nvSubtree computation in case a mimic joint is the last joint in the branch ([#2707](https://github.com/stack-of-tasks/pinocchio/pull/2707))
- Fix `JointModelMimic::hasConfigurationLimit()` to return empty vector instead of delegating to mimicking joint ([#2715](https://github.com/stack-of-tasks/pinocchio/pull/2715))
- Fix check mimic_subtree_joint ([#2716](https://github.com/stack-of-tasks/pinocchio/pull/2716))
- Fix mimic patch for crba ([#2716](https://github.com/stack-of-tasks/pinocchio/pull/2716))
- Fix missing argument in exposeDelassus() pybind definition ([#2731](https://github.com/stack-of-tasks/pinocchio/pull/2731))
- Fix copy of Model.armature in buidlReducedModel(...) ([#2749](https://github.com/stack-of-tasks/pinocchio/pull/2749))
- Add site attached to a fixed body in MJCF parse ([#2754](https://github.com/stack-of-tasks/pinocchio/pull/2754))
- Fix Viser visualizer loading DAE files as trimesh.Scene ([#2748](https://github.com/stack-of-tasks/pinocchio/pull/2748))
- Normalize CasADi link target across versions ([#2743](https://github.com/stack-of-tasks/pinocchio/pull/2743))

### Changed
- Disable coal/hpp-fcl warnings when building Pinocchio ([#2686](https://github.com/stack-of-tasks/pinocchio/pull/2686))
- CMake: allow use of system example-robot-data ([#2728](https://github.com/stack-of-tasks/pinocchio/pull/2728))

## [3.7.0] - 2025-05-21

### Changed
- Change the default branch to `devel` ([#2666](https://github.com/stack-of-tasks/pinocchio/pull/2666))
- Implement `captureImage` for Panda3D visualizer for video recording ([#2668](https://github.com/stack-of-tasks/pinocchio/pull/2668))
- Drop Ubuntu 20.04 support ([#2680](https://github.com/stack-of-tasks/pinocchio/pull/2680))

## [3.6.0] - 2025-04-28

### Fixed
- Fix getters for models and data in `VisualizerPythonVisitor` ([#2647](https://github.com/stack-of-tasks/pinocchio/pull/2647))
- Fix `pinocchio::cholesky::Mv` build with `CppAd` scalar ([#2659](https://github.com/stack-of-tasks/pinocchio/pull/2659))
- Fix `pinocchio::contactABA` build with `casadi` scalar ([#2659](https://github.com/stack-of-tasks/pinocchio/pull/2659))

### Added
- Add explicit template instantiation for constraint algorithms for `casadi`, `CppAD` and `CppADCodeGen` scalar ([#2659](https://github.com/stack-of-tasks/pinocchio/pull/2659))
- Add `casadi` bindings for `pinocchio.initConstraintDynamics` and `pinocchio.constraintDynamics` ([#2659](https://github.com/stack-of-tasks/pinocchio/pull/2659))

## [3.5.0] - 2025-04-02

### Added
- Added C++ visualization API, `pinocchio::pinocchio_visualizers` target ([#2574](https://github.com/stack-of-tasks/pinocchio/pull/2574))
- Added forward declaration for class `SE3Tpl`, and typedef `pinocchio::context::SE3` ([#2574](https://github.com/stack-of-tasks/pinocchio/pull/2574))
- Add macros PINOCCHIO_COMMON_TYPEDEF and PINOCCHIO_OPTIONS_DEFAULT ([#2574](https://github.com/stack-of-tasks/pinocchio/pull/2574))
- Add mimic joint support to the following algorithms: ([#2441](https://github.com/stack-of-tasks/pinocchio/pull/2441))
  - Forward kinematics
  - Jacobians and frames
  - Centroid algorithms (ccrba)
  - RNEA
  - CRBA
  - Reachable workspace
- Add `mimic` argument in `pinocchio::urdf::buildModel` to parse URDF mimic field (default to false) ([#2441](https://github.com/stack-of-tasks/pinocchio/pull/2441))
- Add `pinocchio::transformJointIntoMimic` to turn a joint into a mimic joint and `buildMimicModel` to transform multiple joints into mimic joints ([#2441](https://github.com/stack-of-tasks/pinocchio/pull/2441))
- Add `JointModelBase` methods: ([#2441](https://github.com/stack-of-tasks/pinocchio/pull/2441))
  - `nvExtended` to get the DoF of the extended model
  - `idx_vExtended` to get the joint index in the extended vector of velocity
  - `jointExtendedModel{Cols,Rows,Block}` to get joint columns/rows/block in extended model matrix
  - `JointMapped{Config,Velocity}Selector` to get mimicked joint configuration/velocity from the mimicking joint
- Add precomputed members in `DataTpl` to accelerate algorithms on mimic: ([#2441](https://github.com/stack-of-tasks/pinocchio/pull/2441))
  - `idx_vExtended_to_idx_v_fromRow`
  - `mimic_subtree_joint`
  - `mimic_parents_fromRow`
  - `non_mimic_parents_fromRow`
- Add precomputed members in `ModelTpl` to accelerate algorithms on mimic: ([#2441](https://github.com/stack-of-tasks/pinocchio/pull/2441))
  - `nvExtended`
  - `nvExtendeds`
  - `idx_vExtendeds`
  - `mimicking_joints`
  - `mimicked_joints`
  - `mimic_joint_supports`

### Changed
- Rewrite `JointModelMimic` and rename it `JointModelMimicTpl`, since `JointModelMimic` wasn't working, we don't consider it a breaking change ([#2441](https://github.com/stack-of-tasks/pinocchio/pull/2441))
- Stop using context::Scalar for GeometryObject([#2441](https://github.com/stack-of-tasks/pinocchio/pull/2441))
- Use [Google benchmark](https://github.com/google/benchmark/tree/main) in benchmarks ([#2607](https://github.com/stack-of-tasks/pinocchio/pull/2607))

### Fixed
- Fix `ModelTpl::check()` link ([#2624](https://github.com/stack-of-tasks/pinocchio/pull/2624))
- Add missing Python examples ([#2528](https://github.com/stack-of-tasks/pinocchio/pull/2528))
- Fix nominal accuracy check for Quaternion based on the scalar type ([#2608](https://github.com/stack-of-tasks/pinocchio/pull/2608))

## [3.4.0] - 2025-02-12

### Added
- Add parsing meshes with vertices for MJCF format ([#2537](https://github.com/stack-of-tasks/pinocchio/pull/2537))

### Fixed
- Fix mjcf Euler angle parsing: use xyz as a default value for eulerseq compiler option ([#2526](https://github.com/stack-of-tasks/pinocchio/pull/2526))
- Fix variable naming in Python ([#2530](https://github.com/stack-of-tasks/pinocchio/pull/2530))
- Fix aba explicit template instantiation ([#2541](https://github.com/stack-of-tasks/pinocchio/pull/2541))
- CMake: fix RPATH on macos ([#2546](https://github.com/stack-of-tasks/pinocchio/pull/2546))
- Fix aba explicit template instantiation ([#2541](https://github.com/stack-of-tasks/pinocchio/pull/2541))
- Fix mjcf parsing of keyframe qpos with newlines ([#2535](https://github.com/stack-of-tasks/pinocchio/pull/2535))
- Fix sites parsing for MJCF format ([#2548](https://github.com/stack-of-tasks/pinocchio/pull/2548))
- Fix register `std::shared_ptr<{,Geometry}{Model,Data}>` in bindings ([#2566](https://github.com/stack-of-tasks/pinocchio/pull/2566))
- Removed useless uses of `PINOCCHIO_WITH_CXX11_SUPPORT` ([#2564](https://github.com/stack-of-tasks/pinocchio/pull/2564))

## [3.3.1] - 2024-12-13

### Added
- Add `pinocchio_python_parser` target ([#2475](https://github.com/stack-of-tasks/pinocchio/pull/2475))

### Fixed
- Fix mjcf parsing of armature and of the default tag in models ([#2477](https://github.com/stack-of-tasks/pinocchio/pull/2477))
- Fix undefined behavior when using the site attribute in mjcf ([#2477](https://github.com/stack-of-tasks/pinocchio/pull/2477))
- Fix the type of image paths when loading textures in the meshcat visualizer ([#2478](https://github.com/stack-of-tasks/pinocchio/pull/2478))
- Fix meshcat examples ([#2503])[https://github.com/stack-of-tasks/pinocchio/pull/2503]
- Fix `pinocchio-test-cpp-parallel-geometry` when built with Coal ([#2502](https://github.com/stack-of-tasks/pinocchio/pull/2502))
- Fix scaling support for meshcat ([#2511](https://github.com/stack-of-tasks/pinocchio/pull/2511))

### Changed
- On GNU/Linux and macOS, hide all symbols by default ([#2469](https://github.com/stack-of-tasks/pinocchio/pull/2469))
- Build `pinocchio_default` with collision features ([#2517](https://github.com/stack-of-tasks/pinocchio/pull/2517))

## [3.3.0] - 2024-11-06

### Added

- Default visualizer can be changed with `PINOCCHIO_VIEWER` environment variable ([#2419](https://github.com/stack-of-tasks/pinocchio/pull/2419))
- Add more Python and C++ examples related to inverse kinematics with 3d tasks ([#2428](https://github.com/stack-of-tasks/pinocchio/pull/2428))
- Add parsing of equality/connect tag for closed-loop chains for MJCF format ([#2413](https://github.com/stack-of-tasks/pinocchio/pull/2413))
- Add compatibility with NumPy 2 `__array__` API ([#2436](https://github.com/stack-of-tasks/pinocchio/pull/2436))
- Added argument to let users decide of root joint name when parsing models (urdf, mjcf, sdf) ([#2402](https://github.com/stack-of-tasks/pinocchio/pull/2402))
- Allow use of `pathlib.Path | str` for paths in python bindings ([#2431](https://github.com/stack-of-tasks/pinocchio/pull/2431))
- Add Pseudo inertia and Log-cholesky parametrization ([#2296](https://github.com/stack-of-tasks/pinocchio/pull/2296))
- Add Pixi support ([#2459](https://github.com/stack-of-tasks/pinocchio/pull/2459))

### Fixed
- Fix linkage of Boost.Serialization on Windows ([#2400](https://github.com/stack-of-tasks/pinocchio/pull/2400))
- Fix mjcf parser appending of inertias at root joint ([#2403](https://github.com/stack-of-tasks/pinocchio/pull/2403))
- Fix unit tests with GCC 13.3 ([#2406](https://github.com/stack-of-tasks/pinocchio/pull/2416)
- Fix class abstract error for Rviz viewer ([#2425](https://github.com/stack-of-tasks/pinocchio/pull/2425))
- Fix compilation issue with MSCV and C++17 ([#2437](https://github.com/stack-of-tasks/pinocchio/pull/2437))
- Fix `pinocchio-test-py-robot_wrapper` when building with SDF and collision support ([#2437](https://github.com/stack-of-tasks/pinocchio/pull/2437))
- Fix crash when calling `Inertia::FromDynamicParameters` in Python with wrong vector size ([#2296](https://github.com/stack-of-tasks/pinocchio/pull/2296))
- Fix `examples/cassie-simulation.py` and `examples/talos-simulation.py` ([#2443](https://github.com/stack-of-tasks/pinocchio/pull/2443))
- Fix build with CppAd 2024 ([#2459](https://github.com/stack-of-tasks/pinocchio/pull/2459))
- Fix `pinocchio-test-cpp-mjcf` unittest with Boost 1.86 ([#2459](https://github.com/stack-of-tasks/pinocchio/pull/2459))
- Fix `pinocchio-test-cpp-constraint-variants` uninitialized values ([#2459](https://github.com/stack-of-tasks/pinocchio/pull/2459))
- Fix mixing library symbols between Pinocchio scalar bindings ([#2459](https://github.com/stack-of-tasks/pinocchio/pull/2459))
- Fix bug for get{Joint,Frame}JacobianTimeVariation ([#2466](https://github.com/stack-of-tasks/pinocchio/pull/2466))

### Changed

- Modernize python code base with ruff ([#2418](https://github.com/stack-of-tasks/pinocchio/pull/2418))
- Does not create a root_joint frame from parsed models (urdf, mjcf and sdf) when no root joint is provided ([#2402](https://github.com/stack-of-tasks/pinocchio/pull/2402))

## [3.2.0] - 2024-08-27

### Fixed
- Append pinocchio optional libraries into pkg-config file ([#2322](https://github.com/stack-of-tasks/pinocchio/pull/2322))
- Fixed support of DAE meshes with MeshCat ([#2331](https://github.com/stack-of-tasks/pinocchio/pull/2331))
- Fixed pointer casts in urdf parser ([#2339](https://github.com/stack-of-tasks/pinocchio/pull/2339))
- Remove CMake CMP0167 warnings ([#2347](https://github.com/stack-of-tasks/pinocchio/pull/2347))
- Fixed urdfdom in ROS packaging ([#2341](https://github.com/stack-of-tasks/pinocchio/pull/2341))
- Fixed overview-urdf cpp example ([#2384](https://github.com/stack-of-tasks/pinocchio/pull/2384))
- Fixed mjcf model without a base link parsing ([#2386](https://github.com/stack-of-tasks/pinocchio/pull/2386))
- Fixed talos-simulation.py, simulation-contact-dynamics.py and simulation-closed-kinematic-chains.py examples ([#2392](https://github.com/stack-of-tasks/pinocchio/pull/2392))

### Added
- Add getMotionAxis method to helical, prismatic, revolute and ubounded revolute joint ([#2315](https://github.com/stack-of-tasks/pinocchio/pull/2315))
- Add initial compatiblity with coal (coal needs `-DCOAL_BACKWARD_COMPATIBILITY_WITH_HPP_FCL=ON`) ([#2323](https://github.com/stack-of-tasks/pinocchio/pull/2323))
- Add compatibility with jrl-cmakemodules workspace ([#2333](https://github.com/stack-of-tasks/pinocchio/pull/2333))
- Add ``collision_color`` parameter to `MeshcatVisualizer.loadViewerModel` ([#2350](https://github.com/stack-of-tasks/pinocchio/pull/2350))
- Add ``BuildFromMJCF`` function to RobotWrapper ([#2363](https://github.com/stack-of-tasks/pinocchio/pull/2363))
- Add more CasADi examples ([#2388](https://github.com/stack-of-tasks/pinocchio/pull/2388))

### Removed
- Remove deprecated headers related to joint constraints ([#2382](https://github.com/stack-of-tasks/pinocchio/pull/2382))

### Changed
- Use eigenpy to expose `GeometryObject::meshMaterial` variant ([#2315](https://github.com/stack-of-tasks/pinocchio/pull/2315))
- GepettoViewer is no more the default viewer for RobotWrapper ([#2331](https://github.com/stack-of-tasks/pinocchio/pull/2331))
- Modernize python code base with ruff ([#2367](https://github.com/stack-of-tasks/pinocchio/pull/2367))
- Restructure CppAD and CasADi examples ([#2388](https://github.com/stack-of-tasks/pinocchio/pull/2388))
- Enhance and fix CppAD benchmarks outputs ([#2393](https://github.com/stack-of-tasks/pinocchio/pull/2393))

## [3.1.0] - 2024-07-04

### Fixed

- Fix `appendModel` when joints after the base are in parallel ([#2295](https://github.com/stack-of-tasks/pinocchio/pull/2295))
- Fix `appendModel` build when called with template arguments different than the ones from `context` ([#2284](https://github.com/stack-of-tasks/pinocchio/pull/2284))
- Fix `TransformRevoleTpl::rotation` and `TransformHelicalTpl::rotation` build ([#2284](https://github.com/stack-of-tasks/pinocchio/pull/2284))
- Fix compilation issue for Boost 1.85 ([#2255](https://github.com/stack-of-tasks/pinocchio/pull/2255))
- Fix python bindings of `contactInverseDynamics` ([#2263](https://github.com/stack-of-tasks/pinocchio/pull/2263))
- Deactivate `BUILD_WITH_LIBPYTHON` when building with PyPy ([#2274](https://github.com/stack-of-tasks/pinocchio/pull/2274))
- Fix Python bindings cross building with `hpp-fcl` ([#2288](https://github.com/stack-of-tasks/pinocchio/pull/2288))
- Fix build issue on Windows when a deprecated header is included ([#2292](https://github.com/stack-of-tasks/pinocchio/pull/2292))
- Fix build issue on Windows when building in Debug mode ([#2292](https://github.com/stack-of-tasks/pinocchio/pull/2292))
- Fix visualization of meshes in meshcat ([#2294](https://github.com/stack-of-tasks/pinocchio/pull/2294))
- Fix Anymal simulation test ([#2299](https://github.com/stack-of-tasks/pinocchio/pull/2299))
- Fix contact derivatives and impulse dynamics tests ([#2300](https://github.com/stack-of-tasks/pinocchio/pull/2300))
- Fix CMake compatibility with old console_bridge version ([#2312](https://github.com/stack-of-tasks/pinocchio/pull/2312))

### Added

- Python unittest for `contactInverseDynamics` function ([#2263](https://github.com/stack-of-tasks/pinocchio/pull/2263))
- Added helper functions to return operation count of CasADi functions. ([#2275](https://github.com/stack-of-tasks/pinocchio/pull/2275))
- C++ and Python unittest for `dIntegrateTransport` to check vector transport and its inverse ([#2273](https://github.com/stack-of-tasks/pinocchio/pull/2273))
- Add kinetic and potential energy regressors ([#2282](https://github.com/stack-of-tasks/pinocchio/pull/2282))

### Removed

- Remove header `list.hpp` include for bindings of model and rnea ([#2263](https://github.com/stack-of-tasks/pinocchio/pull/2263))

## [3.0.0] - 2024-05-27

### Added

#### Automatic differentiation

- Full support of Casadi in the main library by [@jcarpent](https://github.com/jcarpent) and [@ManifoldFR](https://github.com/ManifoldFR)
- Full support of Casadi for Python bindings by [@jcarpent](https://github.com/jcarpent)
- Full support of Boost.Multiprecision in the main library by [@jcarpent](https://github.com/jcarpent)
- Full support of Boost.Multiprecision for Python bindings by [@jcarpent](https://github.com/jcarpent)
- Full support of CppAD and CppADCodeGen in the main library by [@jcarpent](https://github.com/jcarpent)
- Full support of CppAD and CppADCodeGen for Python bindings by [@jcarpent](https://github.com/jcarpent) and [@proyan](https://github.com/proyan)

#### Core features

- Full support of constrained dynamical systems by [@jcarpent](https://github.com/jcarpent)
- Full support of derivatives of constrained dynamical systems by [@jcarpent](https://github.com/jcarpent) and [@proyan](https://github.com/proyan)
- Extended algorithms for constrained dynamics: constrained ABA, PV solvers, etc. by [@jcarpent](https://github.com/jcarpent) and [@AjSat](https://github.com/AjSat)
- Add frictional contact solvers (PGS, ADMM) by [@jcarpent](https://github.com/jcarpent)
- Add contact inverse dynamics by [@quentinll](https://github.com/quentinll)
- Full support of broadphase algorithms in Pinocchio by [@jcarpent](https://github.com/jcarpent)
- New joint supports (Helicoidal, Universal) by [@fabinsch](https://github.com/fabinsch) and [@MegMll](https://github.com/MegMll)
- Add new algorithms for supporting Delassus factorizations for sparse, dense and tree-based systems by [@jcarpent](https://github.com/jcarpent)
- Add full OpenMP support for many algorithms (ABA, RNEA, collision detection, etc.) by [@jcarpent](https://github.com/jcarpent)
- Full support of GeometryModel, GeometryObject serialization by [@jcarpent](https://github.com/jcarpent)
- Extended support of Meshcat by [@jcarpent](https://github.com/jcarpent), [@ManifoldFR](https://github.com/ManifoldFR) and [@jorisv](https://github.com/jorisv)
- Extended testing and support of Lie groups operations by [@jcarpent](https://github.com/jcarpent) and [@ManifoldFR](https://github.com/ManifoldFR)
- Full support of AVX512 and AVX2 vectorization for Python bindings by [@jcarpent](https://github.com/jcarpent)
- Full support of the robot armature in RNEA, CRBA and ABA
- Extended formulation of CRBA and ABA using WORLD convention for reduced computational burden in the derivative algorithms

#### Parsers

- Support of SDF format by [@proyan](https://github.com/proyan)
- Support of MuJoCo format by [@MegMll](https://github.com/MegMll) and [@jorisv](https://github.com/jorisv)

### Extra Algorithms
- Added reachable workspace computation and vizualisation in collaboration with [@askuric](https://github.com/askuric) based on [pycapacity](https://gitlab.inria.fr/auctus-team/people/antunskuric/pycapacity) by [@MegMll](https://github.com/MegMll) and [@jorisv](https://github.com/jorisv)

#### Packaging

- Full support of template instantiation by [@fabinsch](https://github.com/fabinsch) and [@jorisv](https://github.com/jorisv)
- Enhance support for Windows-based systems by [@jorisv](https://github.com/jorisv)
- Splitting of the Pinocchio into sub-library for isolation by [@jorisv](https://github.com/jorisv)

#### Compatibility

- Add `PINOCCHIO_ENABLE_COMPATIBILITY_WITH_VERSION_2` define to activate compatibility with Pinocchio 2 API

### Changed

#### C++

- Change minimum required version of C++ to C++11. Check for compatibility here: https://en.cppreference.com/w/cpp/compiler_support/11
- Replace `pinocchio::BiasZeroTpl` by `pinocchio::MotionZeroTpl`
- Replace `pinocchio::fusion::JointVisitorBase` by `pinocchio::fusion::JointUnaryVisitorBase`
- Replace `pinocchio::fusion::push_front` by `pinocchio::fusion::append`
- Replace `pinocchio::regressor::computeStaticRegressor` by `pinocchio::computeStaticRegressor`
- Replace `pinocchio::jointJacobian` by `pinocchio::computeJointJacobian`
- Replace `pinocchio::frameJacobian` by `pinocchio::computeFrameJacobian`
- Replace `pinocchio::framesForwardKinematics` by `pinocchio::updateFramePlacements`
- Replace `pinocchio::kineticEnergy` by `pinocchio::computeKineticEnergy`
- Replace `pinocchio::potentialEnergy` by `pinocchio::computePotentialEnergy`
- Replace `pinocchio::computeCentroidalDynamics` by `pinocchio::computeCentroidalMomentum` and `pinocchio::computeCentroidalMomentumTimeVariation`
- Replace `pinocchio::centerOfMass(const ModelTpl&, DataTpl&, int, bool)` by `pinocchio::centerOfMass(const ModelTpl&, DataTpl&, KinematicLevel, bool)`
- Replace `pinocchio::copy(const ModelTpl&, const DataTpl&, DataTpl&, int)` by `pinocchio::copy(const ModelTpl&, const DataTpl&, DataTpl&, KinematicLevel)`
- Replace `pinocchio/algorithm/dynamics.hpp` by `pinocchio/algorithm/constrained-dynamics.hpp`
- Change the order of arguments in some of `pinocchio::GeometryObject`'s constructors
- Deprecate `pinocchio/algorithm/parallel/geometry.hpp` moved at `pinocchio/collision/parallel/geometry.hpp`
- Deprecate `pinocchio/spatial/fcl-pinocchio-conversions.hpp` moved at `pinocchio/collision/fcl-pinocchio-conversions.hpp`
- Deprecate `pinocchio/parsers/sample-models.hpp` moved at `pinocchio/multibody/sample-models.hpp`
- Deprecate `pinocchio/math/cppad.hpp` moved at `pinocchio/autodiff/cppad.hpp`
- Deprecate `pinocchio/math/cppadcg.hpp` moved at `pinocchio/autodiff/cppadcg.hpp`
- Deprecate `pinocchio/math/casadi.hpp` moved at `pinocchio/autodiff/casadi.hpp`
- Deprecate `pinocchio::FrameTpl::parent` replaced by `pinocchio::FrameTpl::parentJoint`
- Deprecate `pinocchio::FrameTpl::previousFrame` replaced by `pinocchio::FrameTpl::parentFrame`
- Deprecate `pinocchio/algorithm/contact-dynamics.hpp` algorithms replaced by `pinocchio/algorithm/constrained-dynamics.hpp`

#### Python

- Replace `pinocchio.utils.skew` by `pinocchio.skew`
- Replace `pinocchio.utils.se3ToXYZQUAT` by `pinocchio.SE3ToXYZQUATtuple`
- Replace `pinocchio.utils.XYZQUATToSe3` by `pinocchio.XYZQUATToSE3`
- Replace `pinocchio.robot_wrapper.RobotWrapper.frameClassicAcceleration` by `pinocchio.robot_wrapper.RobotWrapper.frameClassicalAcceleration`
- Replace `pinocchio.robot_wrapper.RobotWrapper.jointJacobian` by `pinocchio.robot_wrapper.RobotWrapper.computeJointJacobian`
- Replace `pinocchio.robot_wrapper.RobotWrapper.frameJacobian` by `pinocchio.robot_wrapper.RobotWrapper.computeFrameJacobian`
- Replace `pinocchio.robot_wrapper.RobotWrapper.initDisplay` by `pinocchio.robot_wrapper.RobotWrapper.initViewer`
- Replace `pinocchio.robot_wrapper.RobotWrapper.loadDisplayModel` by `pinocchio.robot_wrapper.RobotWrapper.loadViewerModel`
- Replace `pinocchio.deprecated.se3ToXYZQUATtuple` by `pinocchio.SE3ToXYZQUATtuple`
- Replace `pinocchio.deprecated.se3ToXYZQUAT` by `pinocchio.SE3ToXYZQUAT`
- Replace `pinocchio.deprecated.XYZQUATToSe3` by `pinocchio.XYZQUATToSE3`
- Replace `pinocchio.deprecated.buildGeomFromUrdf(model, filename, [str])` by `pinocchio.buildGeomFromUrdf(model, filename, type, package_dirs, mesh_loader)`
- Replace `pinocchio.rpy.npToTTuple` by `pinocchio.utils.npToTTuple`
- Replace `pinocchio.rpy.npToTuple` by `pinocchio.utils.npToTuple`
- Replace `pinocchio.jacobianSubtreeCoMJacobian` by `pinocchio.jacobianSubtreeCenterOfMass`

### Removed

#### C++

- Remove `pinocchio::setGeometryMeshScales`
- Remove some `pinocchio::forwardDynamics` signatures
- Remove some `pinocchio::impulseDynamics` signatures

#### Python

- Remove `pinocchio.utils.cross`
- Remove `pinocchio.robot_wrapper.RobotWrapper.initMeshcatDisplay`
- Remove `pinocchio.deprecated.setGeometryMeshScales` by `pinocchio`


## [2.7.1] - 2024-04-26

### Changed
- Modify algorithm that appends a model to another ([#2218](https://github.com/stack-of-tasks/pinocchio/pull/2218))
- Set NOMINMAX as a public definitions on Windows ([#2139](https://github.com/stack-of-tasks/pinocchio/pull/2139))
- Improve documentation of `enum ReferenceFrame` ([#2190](https://github.com/stack-of-tasks/pinocchio/pull/2190))
- Improve documentation of `getJointJacobian` ([#2193](https://github.com/stack-of-tasks/pinocchio/pull/2193)).

### Fixed
- CMake now uses Relative Path instead of Absolute ([#2202](https://github.com/stack-of-tasks/pinocchio/pull/2202))
- Order of frames in `ReducedModel` is now the same as in the full model ([#2160](https://github.com/stack-of-tasks/pinocchio/pull/2160))
- Remove a lot of warnings ([#2139](https://github.com/stack-of-tasks/pinocchio/pull/2139))
- `MeshcatVisualizer` doesn't crash anymore when there is no collision model defined ([#2147](https://github.com/stack-of-tasks/pinocchio/pull/2147))
- Fix MSVC build ([#2155](https://github.com/stack-of-tasks/pinocchio/pull/2155))
- Fix stub generation ([#2166](https://github.com/stack-of-tasks/pinocchio/pull/2166))
- Clean up empty documentation pages and sections ([#2167](https://github.com/stack-of-tasks/pinocchio/pull/2167))
- Fix SO(3) title and cross-section reference in the documentation ([#2210](https://github.com/stack-of-tasks/pinocchio/pull/2210))

### Added
- Add `examples/floating-base-velocity-viewer.py` to visualize floating base velocity ([#2143](https://github.com/stack-of-tasks/pinocchio/pull/2143))
- Add remark to the documentation of `getFrame(Classical)Acceleration` functions ([#2169](https://github.com/stack-of-tasks/pinocchio/pull/2169))
- Allow use of installed jrl-cmakemodules ([#2216](https://github.com/stack-of-tasks/pinocchio/pull/2216))

## [2.7.0] - 2024-01-23

### Added
- Add `GeometryObject::meshMaterial` attribute ([#2084](https://github.com/stack-of-tasks/pinocchio/issues/2084))
- Add Parser for mujoco mjcf models `pinocchio::mjcf::buildModel` and `pinocchio::mjcf::buildGeom`

### Fixed

- Use bp::ssize_t for recent version of Windows compilers ([#2102](https://github.com/stack-of-tasks/pinocchio/pull/2102))
- Fix missing include for Boost >= 1.83 ([#2103](https://github.com/stack-of-tasks/pinocchio/pull/2103))
- Remove f-strings to fix install with python 2 ([#2110](https://github.com/stack-of-tasks/pinocchio/pull/2110))
- CMake: stop exporting CppAd/cppadcodegen & fetch submodule if not available ([#2112](https://github.com/stack-of-tasks/pinocchio/pull/2112))
- Fix malloc issue in CRBA algo ([#2126](https://github.com/stack-of-tasks/pinocchio/pull/2126))
- Fix build cppad and cppadcg with Boost < 1.77 ([#2132](https://github.com/stack-of-tasks/pinocchio/pull/2132))

## [2.6.21] - 2023-11-27

### Added

- Add inverse dynamics (`rnea`) Python and C++ example ([#2083](https://github.com/stack-of-tasks/pinocchio/pull/2083))
- Add visualization of Frames in MeshCat viewer ([#2098](https://github.com/stack-of-tasks/pinocchio/pull/2098))

### Fixed

- Re-initialize `Ycrb[0]` in `crbaMinimal` ([#2040](https://github.com/stack-of-tasks/pinocchio/pull/2040))
- Fix custom scalar use in `log` function ([#2047](https://github.com/stack-of-tasks/pinocchio/pull/2047))
- Raise exception on wrong input size in `XYZQUATToSE3` Python binding function ([#2073](https://github.com/stack-of-tasks/pinocchio/pull/2073))
- Remove memory leak in `buildGeomFromUrdf` and `buildGeomFromUrdfString` Python binding functions ([#2082]()https://github.com/stack-of-tasks/pinocchio/pull/2082)
- Fix Panda3D viewer examples ([#2087](https://github.com/stack-of-tasks/pinocchio/pull/2087))
- Fix centroidal dynamics derivatives with respect to time ([#2094](https://github.com/stack-of-tasks/pinocchio/pull/2094)))

### Changed

- Rename freeflyer_joint to root_joint in `humanoid` sample model ([#2043](https://github.com/stack-of-tasks/pinocchio/pull/2043))
- CMake minimal version is now 3.10 ([#2055](https://github.com/stack-of-tasks/pinocchio/pull/2055))
- Split headers and sources in different directories to have a more standard C++ project ([#2070](https://github.com/stack-of-tasks/pinocchio/pull/2070))

### Removed

- Remove support to `hpp-fcl` < v2.0.0 ([#2086](https://github.com/stack-of-tasks/pinocchio/pull/2086))

## [2.6.20] - 2023-08-09

### What's Changed
- Fix support of recent versions of Boost for CppAD and CppADCodeGen by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/2000
- build(deps): bump ros-industrial/industrial_ci from afbf77f39db26785371161d5691ab435b31bb3ba to 1e0c5aff1147d50d58bf4185a55ff564c9b6e027 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/2007
- Enabled copy and deepcopy by [@cmastalli](https://github.com/cmastalli) in https://github.com/stack-of-tasks/pinocchio/pull/1882
- build(deps): bump ros-industrial/industrial_ci from afbf77f39db26785371161d5691ab435b31bb3ba to 9f963f67ebb889792175776c5ee00134d7bb569b by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/2013
- Sync submodule cmake by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/2029

## [2.6.19] - 2023-06-19

### What's Changed
- Add Motion::toHomogeneousMatrix by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1946
- The insatiable English teacher PR 🧙 by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1957
- require C++14 for Boost >= 1.81 by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1949
- CMake: an example require python 3 by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1966
- Fix IK example in the documentation by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1963
- Issue templates by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1971
- build(deps): bump ros-industrial/industrial_ci from 4b78602d67127a63dce62926769d9ec4e2ce72e4 to afbf77f39db26785371161d5691ab435b31bb3ba by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1976
- Enhance CMake packaging for Windows by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1984
- Documentation  by [@drewhamiltonasdf](https://github.com/drewhamiltonasdf) in https://github.com/stack-of-tasks/pinocchio/pull/1986
- Add support for ccache on Conda build by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1987
- build(deps): bump ros-industrial/industrial_ci from 4b78602d67127a63dce62926769d9ec4e2ce72e4 to afbf77f39db26785371161d5691ab435b31bb3ba by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1988
- Enhance compatibility with new Python versions by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1996

### New Contributors
- [@drewhamiltonasdf](https://github.com/drewhamiltonasdf) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1986

## [2.6.18] - 2023-04-29

### What's Changed
- Support force in pybind11 by [@cmastalli](https://github.com/cmastalli) in https://github.com/stack-of-tasks/pinocchio/pull/1868
- Fix some Python bindings signatures and add stub generation. by [@duburcqa](https://github.com/duburcqa) in https://github.com/stack-of-tasks/pinocchio/pull/1869
- Fix IK example by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1875
- Remove empty examples by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1878
- build(deps): bump ros-industrial/industrial_ci from 6a8f546cbd31fbd5c9f77e3409265c8b39abc3d6 to 4b78602d67127a63dce62926769d9ec4e2ce72e4 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1890
- add static-contact-dynamics example by [@PepMS](https://github.com/PepMS) in https://github.com/stack-of-tasks/pinocchio/pull/1891
- Update documentation of `JointModel.shortname` in python bindings by [@Danfoa](https://github.com/Danfoa) in https://github.com/stack-of-tasks/pinocchio/pull/1892
- update doc by [@fabinsch](https://github.com/fabinsch) in https://github.com/stack-of-tasks/pinocchio/pull/1898
- Document that joints need to be added in depth-first order by [@traversaro](https://github.com/traversaro) in https://github.com/stack-of-tasks/pinocchio/pull/1899
- fix INSTALL_RPATH on ROS & OSX by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1908
- Python example: update joint placements after loading a URDF by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1911
- Remove more empty sections from the docs by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1912
- Sync submodule cmake by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1914
- update doc for fixed joint by [@fabinsch](https://github.com/fabinsch) in https://github.com/stack-of-tasks/pinocchio/pull/1920
- doc: more information about frames on cheatsheet by [@fabinsch](https://github.com/fabinsch) in https://github.com/stack-of-tasks/pinocchio/pull/1930
- Define operational frames in the documentation by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1929
- Remove support of np.matrix by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1941
- Fix other np.matrix issues by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1942

### New Contributors
- [@PepMS](https://github.com/PepMS) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1891
- [@Danfoa](https://github.com/Danfoa) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1892

## [2.6.17] - 2023-02-15

### What's Changed
- Fix Jlog6 documentation by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1857
- Add documentation to Jlog3 by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1858
- [python/visualize] Extend visualizer features and implement them for MeshcatVisualizer by [@ManifoldFR](https://github.com/ManifoldFR) in https://github.com/stack-of-tasks/pinocchio/pull/1845
- Second-order RNEA derivatives by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1860
- Sync submodule CMake by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1863
- Fix support of AVX2. by [@duburcqa](https://github.com/duburcqa) in https://github.com/stack-of-tasks/pinocchio/pull/1865

## [2.6.16] - 2023-02-02

### What's Changed
- Enforce testing of Python bindings by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1853
- Fix issue with Python 3.6 by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1855

## [2.6.15] - 2023-01-31

### What's Changed
- More documentation for getJointJacobian by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1836
- Error when integrating SE3 with the same vector given as input and output by [@duburcqa](https://github.com/duburcqa) in https://github.com/stack-of-tasks/pinocchio/pull/1775
- Documentation for Jlog6 by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1842
- remove useless header by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1846
- Fix issue with recent change on master branch for ROS-CI by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1847
- Fix issue with old version of Boost and eigenpy >= 2.9.0 by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1851

## [2.6.14] - 2023-01-13

### What's Changed
- Fix registration of ptr to Python by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1832

## [2.6.13] - 2023-01-12

### What's Changed
- build(deps): bump goanpeca/setup-miniconda from 1 to 2 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1790
- Skip collision pairs between geom on same joint in appendGeometryModel by [@jmirabel](https://github.com/jmirabel) in https://github.com/stack-of-tasks/pinocchio/pull/1791
- Fix issue with Boost 1.78 on OSX systems by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1792
- build(deps): bump goanpeca/setup-miniconda from 1 to 2 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1793
- Add helper functions for computing supported inertia and force by frames by [@EtienneAr](https://github.com/EtienneAr) in https://github.com/stack-of-tasks/pinocchio/pull/1796
- Follow-up : Supported inertia by frame by [@EtienneAr](https://github.com/EtienneAr) in https://github.com/stack-of-tasks/pinocchio/pull/1797
- build(deps): bump goanpeca/setup-miniconda from 1 to 2 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1799
- [pre-commit.ci] pre-commit autoupdate by [@pre-commit-ci](https://github.com/pre-commit-ci) in https://github.com/stack-of-tasks/pinocchio/pull/1801
- build(deps): bump goanpeca/setup-miniconda from 1 to 2 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1802
- build(deps): bump goanpeca/setup-miniconda from 1 to 2 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1809
- Sync submodule cmake by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1811
- Fix Python issues by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1821
- Allow to use std::shared_ptr by [@florent-lamiraux](https://github.com/florent-lamiraux) in https://github.com/stack-of-tasks/pinocchio/pull/1822

## [2.6.12] - 2022-11-06

### What's Changed
- Elevate check for ambiguous input argument to an exception by [@wxmerkt](https://github.com/wxmerkt) in https://github.com/stack-of-tasks/pinocchio/pull/1781
- Fix packaging issues + sync submodule CMake by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1782
- Fix issue with clang by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1784

## [2.6.11] - 2022-10-25

### What's Changed
- URDF: fix loading relative mesh path in urdf by [@fabinsch](https://github.com/fabinsch) in https://github.com/stack-of-tasks/pinocchio/pull/1748
- Sync submodule cmake by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1750
- Add [@note](https://github.com/note) to difference documentation by [@stephane-caron](https://github.com/stephane-caron) in https://github.com/stack-of-tasks/pinocchio/pull/1753
- Configuration limits for joints and model by [@fabinsch](https://github.com/fabinsch) in https://github.com/stack-of-tasks/pinocchio/pull/1756
- Address remaining warnings + speed-up build for BUILD_TESTING=OFF by [@wxmerkt](https://github.com/wxmerkt) in https://github.com/stack-of-tasks/pinocchio/pull/1764
- Add status of ROS builds to README by [@wxmerkt](https://github.com/wxmerkt) in https://github.com/stack-of-tasks/pinocchio/pull/1770
- pinocchio/visualize: Add support for cone shape in meshcat dispaly by [@whtqh](https://github.com/whtqh) in https://github.com/stack-of-tasks/pinocchio/pull/1769
- Updates README by [@nikoandpiko](https://github.com/nikoandpiko) in https://github.com/stack-of-tasks/pinocchio/pull/1776
- Enhance cmake packaging by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1777

### New Contributors
- [@stephane-caron](https://github.com/stephane-caron) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1753
- [@whtqh](https://github.com/whtqh) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1769
- [@nikoandpiko](https://github.com/nikoandpiko) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1776

## [2.6.10] - 2022-09-14

### What's Changed
- fix syntax for python 2 by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1734
- Expose `removeGeometryObject` in python binding by [@Jiayuan-Gu](https://github.com/Jiayuan-Gu) in https://github.com/stack-of-tasks/pinocchio/pull/1736
- Fix relocalable by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1738
- Fix relative path in urdf by [@fabinsch](https://github.com/fabinsch) in https://github.com/stack-of-tasks/pinocchio/pull/1742
- Sync submodule CMake by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1744

### New Contributors
- [@Jiayuan-Gu](https://github.com/Jiayuan-Gu) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1736

## [2.6.9] - 2022-08-12

### What's Changed
- build(deps): bump actions/checkout from 2 to 3 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1669
- build(deps): bump actions/cache from 2 to 3 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1670
- Sync example-robot-data by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1671
- update to pybind11 v2.9.2 by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1674
- build(deps): bump actions/checkout from 2 to 3 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1678
- build(deps): bump actions/cache from 2 to 3 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1677
- [pre-commit.ci] pre-commit autoupdate by [@pre-commit-ci](https://github.com/pre-commit-ci) in https://github.com/stack-of-tasks/pinocchio/pull/1679
- build(deps): bump actions/checkout from 2 to 3 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1692
- build(deps): bump actions/cache from 2 to 3 by [@dependabot](https://github.com/dependabot) in https://github.com/stack-of-tasks/pinocchio/pull/1691
- Fix bug in appendModel by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1693
- [pre-commit.ci] pre-commit autoupdate by [@pre-commit-ci](https://github.com/pre-commit-ci) in https://github.com/stack-of-tasks/pinocchio/pull/1695
- Fix geometry color default value by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1699
- Add python example appending Urdf and another model by [@fabinsch](https://github.com/fabinsch) in https://github.com/stack-of-tasks/pinocchio/pull/1698
- SO3 diff impl use quaternion instead of rotation matrix by [@Toefinder](https://github.com/Toefinder) in https://github.com/stack-of-tasks/pinocchio/pull/1702
- add cheat sheet to doc by [@fabinsch](https://github.com/fabinsch) in https://github.com/stack-of-tasks/pinocchio/pull/1705
- cmake/utils: no need for python here by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1709
- Add header only target by [@fabinsch](https://github.com/fabinsch) in https://github.com/stack-of-tasks/pinocchio/pull/1712
- cmake: relocatable package for recent CMake versions by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1716
- cmake: modernize header-only lib by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1718
- ROS2/Colcon integration by [@wxmerkt](https://github.com/wxmerkt) in https://github.com/stack-of-tasks/pinocchio/pull/1719
- CMake: update to eigenpy 2.7.10 by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1720
- Fix weird test failure on Conda by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1723
- [pre-commit.ci] pre-commit autoupdate by [@pre-commit-ci](https://github.com/pre-commit-ci) in https://github.com/stack-of-tasks/pinocchio/pull/1727
- ROS2 release support by [@wxmerkt](https://github.com/wxmerkt) in https://github.com/stack-of-tasks/pinocchio/pull/1681
- Sync submodule CMake by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1732

### New Contributors
- [@fabinsch](https://github.com/fabinsch) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1698

## [2.6.8] - 2022-06-06

### What's Changed
- [pre-commit.ci] pre-commit autoupdate by [@pre-commit-ci](https://github.com/pre-commit-ci) in https://github.com/stack-of-tasks/pinocchio/pull/1648
- Fix integrate method for SO2 by [@Toefinder](https://github.com/Toefinder) in https://github.com/stack-of-tasks/pinocchio/pull/1652
- [pre-commit.ci] pre-commit autoupdate by [@pre-commit-ci](https://github.com/pre-commit-ci) in https://github.com/stack-of-tasks/pinocchio/pull/1653
- [pre-commit.ci] pre-commit autoupdate by [@pre-commit-ci](https://github.com/pre-commit-ci) in https://github.com/stack-of-tasks/pinocchio/pull/1658
- Extend current Coriolis computations to account for Cristoffel symbol of first kind by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1665
- Fix method play() of rviz_visualizer by [@danielcostanzi18](https://github.com/danielcostanzi18) in https://github.com/stack-of-tasks/pinocchio/pull/1667
- chore: Included githubactions in the dependabot config by [@nathannaveen](https://github.com/nathannaveen) in https://github.com/stack-of-tasks/pinocchio/pull/1659
- Enable ubuntu 22.04 on CI by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1668

### New Contributors
- [@pre-commit-ci](https://github.com/pre-commit-ci) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1648
- [@Toefinder](https://github.com/Toefinder) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1652
- [@danielcostanzi18](https://github.com/danielcostanzi18) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1667
- [@nathannaveen](https://github.com/nathannaveen) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1659

## [2.6.7] - 2022-05-03

### What's Changed
- add dummy .pre-commit-config.yaml by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1629
- Avoid triggering multi-line comment in Latex formula by [@wxmerkt](https://github.com/wxmerkt) in https://github.com/stack-of-tasks/pinocchio/pull/1630
- Make Pinocchio v2 compatible with HPP-FCL v2 by [@wxmerkt](https://github.com/wxmerkt) in https://github.com/stack-of-tasks/pinocchio/pull/1631
- Add example of collision with a point cloud by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1636
- follow up on hpp-fcl v2 by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1637
- Fix pickling for Boost >= 1.7.4 by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1640

## [2.6.6] - 2022-03-22

### What's Changed
- Support HPP-FCL for ROS binaries & introduce ROS2 ament integration by [@wxmerkt](https://github.com/wxmerkt) in https://github.com/stack-of-tasks/pinocchio/pull/1622

## [2.6.5] - 2022-02-14

### What's Changed
- Fix warning issue in Python by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1546
- RVizVisualizer update by [@EtienneAr](https://github.com/EtienneAr) in https://github.com/stack-of-tasks/pinocchio/pull/1549
- Correct link to examples. Removed python subdirectory in the link as the directory does not exist anymore by [@olivier-stasse](https://github.com/olivier-stasse) in https://github.com/stack-of-tasks/pinocchio/pull/1561
- Add CONTRIBUTING.md file for newcomers by [@olivier-stasse](https://github.com/olivier-stasse) in https://github.com/stack-of-tasks/pinocchio/pull/1563
- Add list of projects based on Pinocchio by [@olivier-stasse](https://github.com/olivier-stasse) in https://github.com/stack-of-tasks/pinocchio/pull/1566
- Fix constrained dynamics formula by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1567
- Append "/share" to AMENT_PREFIX_PATH by [@proyan](https://github.com/proyan) in https://github.com/stack-of-tasks/pinocchio/pull/1568
- Expose dIntegrateTransport by [@ManifoldFR](https://github.com/ManifoldFR) in https://github.com/stack-of-tasks/pinocchio/pull/1572
- [timings] Reduce allocations in finite-difference baselines by [@wxmerkt](https://github.com/wxmerkt) in https://github.com/stack-of-tasks/pinocchio/pull/1583
- [computeAllTerms] Add missing noalias to avoid temporary allocation by [@wxmerkt](https://github.com/wxmerkt) in https://github.com/stack-of-tasks/pinocchio/pull/1582
- Missing `noalias` by [@duburcqa](https://github.com/duburcqa) in https://github.com/stack-of-tasks/pinocchio/pull/1585
- [multibody/model] add joint arg validation by [@proyan](https://github.com/proyan) in https://github.com/stack-of-tasks/pinocchio/pull/1586
- [multibody/geometry] Add method to remove an object. by [@florent-lamiraux](https://github.com/florent-lamiraux) in https://github.com/stack-of-tasks/pinocchio/pull/1588
- Fix bug in ABAChecker by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1599
- Update README.md by [@jmirabel](https://github.com/jmirabel) in https://github.com/stack-of-tasks/pinocchio/pull/1604
- allow `robot_wrapper` to share data with its `viz` by [@vnghia](https://github.com/vnghia) in https://github.com/stack-of-tasks/pinocchio/pull/1606

### New Contributors
- [@duburcqa](https://github.com/duburcqa) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1585
- [@vnghia](https://github.com/vnghia) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1606

## [2.6.4] - 2021-11-02

### What's Changed
- Change 'typedef' to 'using', add curly braces by [@the-raspberry-pi-guy](https://github.com/the-raspberry-pi-guy) in https://github.com/stack-of-tasks/pinocchio/pull/1476
- [CMake] set INSTALL_RPATH for python on linux by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1482
- [visualize] captureImage() method by [@ManifoldFR](https://github.com/ManifoldFR) in https://github.com/stack-of-tasks/pinocchio/pull/1480
- ci: update ROS CI by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1483
- Fix issue with Pool when FCL is missing by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1485
- fix module name by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1487
- Add RVizVisualizer by [@EtienneAr](https://github.com/EtienneAr) in https://github.com/stack-of-tasks/pinocchio/pull/1488
- fix reshape issues by [@kozakromch](https://github.com/kozakromch) in https://github.com/stack-of-tasks/pinocchio/pull/1489
- Remove useless reference to L-GPL + remove of useless files by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1500
- Update old function, remove mobile robot wrapper by [@kozakromch](https://github.com/kozakromch) in https://github.com/stack-of-tasks/pinocchio/pull/1490
- Allows the display of {COLLISION,VISUAL} in MeshCat by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1502
- Delete submodule travis by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1509
- Add citation by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1511
- badges: add PyPI by [@nim65s](https://github.com/nim65s) in https://github.com/stack-of-tasks/pinocchio/pull/1510
- Add support of Convex within MeshCat + improve GeometryObject bindings by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1530
- [python] Fix BaseVisualizer constructor. by [@jmirabel](https://github.com/jmirabel) in https://github.com/stack-of-tasks/pinocchio/pull/1533
- [python] Add pybind11 header. by [@jmirabel](https://github.com/jmirabel) in https://github.com/stack-of-tasks/pinocchio/pull/1519
- make copy of supports during model cast by [@rubengrandia](https://github.com/rubengrandia) in https://github.com/stack-of-tasks/pinocchio/pull/1536
- [python] Simplify buildGeomFromUrdf and allow to build from string. by [@jmirabel](https://github.com/jmirabel) in https://github.com/stack-of-tasks/pinocchio/pull/1538
- Sync submodule by [@jcarpent](https://github.com/jcarpent) in https://github.com/stack-of-tasks/pinocchio/pull/1542
- Turn off automatic documentation generation by [@wxmerkt](https://github.com/wxmerkt) in https://github.com/stack-of-tasks/pinocchio/pull/1541

### New Contributors
- [@the-raspberry-pi-guy](https://github.com/the-raspberry-pi-guy) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1476
- [@ManifoldFR](https://github.com/ManifoldFR) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1480
- [@EtienneAr](https://github.com/EtienneAr) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1488
- [@kozakromch](https://github.com/kozakromch) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1489
- [@rubengrandia](https://github.com/rubengrandia) made their first contribution in https://github.com/stack-of-tasks/pinocchio/pull/1536

## [2.6.3] - 2021-07-27

This new release fixes bugs in MeshCat rendering, loading of ROS path and in the Centroidal dynamics derivatives

## [2.6.2] - 2021-07-05

This new release provides fixes include orders in the unit tests due to recent versions of Boost.
It also provides more content to the Readme.
This new release prefigures the new Pinocchio 3.x

## [2.6.1] - 2021-06-08

Enhancement:
- extended support of serialization of FCL primitives
- extended support of Boost.Variant in Python

Fixes:
- fix bug when loading URDF on Windows
- fix handling of Frame inertia

## [2.6.0] - 2021-04-11

This new release provides:
- improvement for handling collision/distance requests
- support of parallel computations for ABA, RNEA and collisions algorithms (more to come soon)
- additional features for the RobotWrapper in Python
- support of Capsule for Meshcat
- happened Inertia information to Frames
- fixes for doc issues
- improve numerical robustness when two inertias are Zero

## [2.5.6] - 2021-01-23

This new release comes with a more consistent ABA algorithm (data.a_gf used instead of classic data.a) and more outcomes for computeAllTerms. In addition, it provides some extended supports to PyPy.

## [2.5.5] - 2021-01-07

This maintenance release enhances the whole CMake packaging of the project and provides additional features for the Python bindings.

## [2.5.4] - 2020-11-26

This new release enhances the compatibility of Pinocchio with former distributions, provides better support to Euler angles and fixes some bugs.

## [2.5.3] - 2020-11-13

This new release fixes some issues with the Python bindings, add new examples and extend the whole tests.

## [2.5.2] - 2020-11-02

This new release enhances the compatibility with Windows, provides new tools eitheir to work on joint configurations and also to compute the kinematic regressors.

## [2.5.1] - 2020-10-12

This new release provides:
- improvements on the whole project coverage
- better support of Windows v142
- support of joint friction and damping (only at the interface level)
- new algorithm to retrieve the Coriolis matrix from RNEA/ABA derivatives


## [2.5.0] - 2020-08-31

In this new release, we have:
- a full memory shared in the Python bindings, i.e. that all the Eigen object can now be changed in Python.
- better handling of multiprecision arithmetic
- improved CMake packaging
- fix for Autodiff

## [2.4.7] - 2020-07-20

This new release provides:
- an extended API for dealing with Lie groups and the related computations (integration, difference, derivatives, etc.)
- the Lie groups have now their Python bindings for easy code prototyping
- the kinematics derivatives of the Frames have been introduced as well as the extension of current Joints derivatives
- the packaging of the project has been improved too.

## [2.4.6] - 2020-06-15

This new release of Pinocchio removes the use of pkg-config to check dependencies and provides a full compatibility and support for Windows systems.

## [2.4.5] - 2020-05-23

This new release extends the current frames algorithms to also consider the LOCAL_WORLD_ALIGNED reference frame.
It also exposes the values of the enum_ for simplified usage.

## [2.4.4] - 2020-05-13

This new release provides:
- new helpers function to retrieve frame velocities and accelerations
- for each collision pair, it is now possible to provide specific collision checking settings
- support to display convex hulls in viewers

It also fixes:
- the support of Panda3d

and enhances the global CMake packaging of the project.

## [2.4.3] - 2020-04-24

This new release provides a new Viewer, named Panda3d, for easy code visualization in Python.
It also provides additional fixes to the Code Generation support.

## [2.4.2] - 2020-04-21

This new release of Pinocchio provides new features for dealing with Lie groups:
- improved operations over the differential operations of the integrate function
- new functions for transporting some matrix between the two endpoints of the integrate function
- the RPY functions are now robust over singularities
- the support of autodiff frameworks has been improved to also cope with Lie groups features

This release also provides:
- a packaging fixe with respect to the URDFDOM dependency
- the Python bindings should now be without memory leak

## [2.4.1] - 2020-04-15

This new release fixes a bug introduced in Pinocchio 2.4.0 concerning the method ModelTpl::addFrame.
This release also provides better support for the checking of the CppAD and CppADCodeGen versions.

## [2.4.0] - 2020-04-09

This new release of Pinocchio makes several improvements:
- improve compatibility with hpp-fcl
- improve compatibility with CppAD and notably the Lie algebra features
- a better CMake >= 3.0 export of the project
- new examples for Code generation
- improved Python bindings
- improved support for Boost.Multiprecision
- reduce the memory usage when compilation unit tests

and we have started to move some dependencies like urdfdom to the pinocchio.so library to avoid additional compilations issues and to useless compilations burden.

## [2.3.1] - 2020-02-20

This new release provides:
- some fixes with respect to minor bugs introduced in Pinocchio 2.3.0
- an enhance detection of Python
- improves the compilation memory overhead

## [2.3.0] - 2020-02-18

This new release provides:
- full compatibility with CMake export
- full compatibility with Numpy.Array
- examples for Code generation
- better support of C++11
- minor bug fixes
- improves coverage
- uniformizes function signature
- improves interoperability between Numpy and Pinocchio
- add many examples
- full integration of Python bindings of hpp-fcl
- supports the pickling and the serialization of Data

## [2.2.3] - 2019-12-30

This new release provides:
- pickling and serialization of Data structures
- provide new algorithms to create reduce models

It also improves the compatibility with the Transform used in HPP-FCL.
It also fixes various bugs.
It also comes with new and detailed examples.

## [2.2.2] - 2019-12-11

This new release:
- improves the compatibility with HPP-FCL bindings
- improves the documentation of the project with more examples
- fixes some bugs related to Eigen
- add new algorithms to compute the centroidal matrix and its time derivatives

## [2.2.1] - 2019-11-25

This new release fixes the ROS package version number and updates the robot models.

## [2.2.0] - 2019-11-25

This new release of Pinocchio introduces:
- analytical formula for Hessian of the kinematics
- derivatives of the difference operation
- new derivatives for static torque quantity
- new models for tests and examples.

It adds some signature non-exposed in Python.
It also deletes outdated function signatures that have been deprecated in 2.0.x versions.
It also improves the packaging with respect to ROS or other robotics frameworks.

## [2.1.11] - 2019-10-27

This release fixes missing update of the ROS package.xml file with the new version.

## [2.1.10] - 2019-10-25

This new release allows throwing when some input arguments are not fulfilled (useful feature in Python). It also provides new support for Hessian of the kinematics. Finally, the project is now packaged for ROS integration.

## [2.1.9] - 2019-10-09

This is a maintenance release, with some fixes concerning the contact dynamics, better support of LOCAL_WORLD_ALIGNED option and fixes with respect to some recent versions of CppADCodeGen.

## [2.1.8] - 2019-09-30

This is a maintenance release providing several fixes:
- remove memory allocation in ABA derivatives with contact forces
- better handling of boost::Variant
- better support of Majax

It also provides new features in the documentation of mathematical formula.


## [2.1.7] - 2019-09-10

This new release improves:
- the support of AutoDiff frameworks
- the efficiency of some core algorithms

fixes:
- the support of Majax
- the compatibility with Python 2/3

## [2.1.6] - 2019-08-05

This new release improves the packaging of the project and provides new algorithms to compute the Jacobians of the center of mass of each subtree.

## [2.1.5] - 2019-07-16

This new release provides support for JointMimic and JointRevoluteUnboundedUnaligned.
It also comes with the full support of CasADi.

Thanks to [@mkatliar](https://github.com/mkatliar) for helping us to provide this support.

## [2.1.4] - 2019-06-22

This new release provides some fixes with respect to Python bindings, C++17 as well as new important features:

- dynamic regressor for identification
- add support of multiple viewers
- improve analytical derivatives

## [2.1.3] - 2019-04-30

This new release fixes some issues with Python 3 and C++17 standard.
It also provides additional documentation, enlarges the current Python bindings and uniformizes naming convention in Python.

## [2.1.2] - 2019-04-05

This new release aims at fixing compilations issues when COLLISION module is activated.
It also provides some fixes concerning the loading of meshes.

A new feature provided by this release concerns the possibility of appending two models together.

## [2.1.1] - 2019-03-27

This new release fixes compatibility bugs with previous release 2.1.0.
It also provides a serialization interface for Spatial classes and the Model class.

## [2.1.0] - 2019-02-27

This new release makes some major improvements:
- it is now possible to use MeshCat, another viewer working in the browser directly in Python
- the Python bindings are now hardly tested and uniformized with respect to the C++ API
- this new release is compatible with recent releases of `hpp-fcl`
- the SRDF parsing has been improved. Its now possible to load several reference configuration vectors

We also fixed bugs related to recent versions of Boost mostly.

## [2.0.0] - 2019-01-11

Welcome Pinocchio 2.0.0.

This release makes official the last important and new features for efficiently computing the dynamics of the rigid body systems:

- Analytical derivatives
- Automatic differentiation
- Full scalar type overloading
- Code generation among others

## [1.3.3] - 2018-10-29

This is for real the last release before Pinocchio 2.0.0 and more.

This release fixes the packaging when hpp-fcl is missing.
Thanks to [@aelkhour](https://github.com/aelkhour) for raising this issue.

## [1.3.2] - 2018-10-26

This release is the last one before Pinocchio 2.0.0.

It mostly:
- fixes issues introduced by new API of frame functionalities;
- introduces new sample models for manipulator and humanoid systems;
- fixes bugs due to boost 1.58.0;
- improve the readme with credits section.


## [1.3.1] - 2018-09-25

This new release corrects some bugs or bad deprecations concerning Pinocchio 1.3.0.

## [1.3.0] - 2018-08-28

This new release introduces analytical derivatives in the corpus of Pinocchio.
This feature is still under development but can already be used both in C++ and Python.

This new release also fixes a bunch of bugs related to Eigen and Boost.

## [1.2.9] - 2018-06-01

This is mostly a maintenance release:

- Fix bug in. lower bounds in Model class
- Update documentation structure (additional work is needed)
- Improve the compatibility with Python 3.x

## [1.2.8] - 2018-05-18

This is mostly a maintenance release:

- Fix some bugs in JointModel{Translation,Spherical} for ABA algorithm
- Fix a duplication issue in RobotWrapper
- Improve compatibility with recent version of Boost >= 1.67.0
- Romeo is now loaded from the official romeo_description repository



## [1.2.7] - 2018-04-03

This is mostly a maintenance release:

- Fixes and computation improvements for Lie group operations.
- Adding pickle for spatial classes.
- Allow loading of URDF tree directly from an XML stream.

## [1.2.6] - 2018-01-15

This is mostly a maintenance release with various fixes to comply with Boost variadic macro on recent OS.
It also adds new convention with a LOCAL and  a WORLD frame to express Jacobian quantities.

## [1.2.5] - 2017-10-10

This a maintenance Release. We added some algo to compute the time variation of the Jacobians together with the variation with respect to time of the centroidal momemtum matrix.
HPP-FCL works now with Eigen for linear algebra.

## [1.2.4] - 2017-06-09

This is mostly a maintenance release, with some fix with respect new `urdfdom` versions, it handles Eigen support with `hpp-fcl`.

## [1.2.3] - 2017-02-14

This release fixes some issues with respect to 1.2.1.

### API modifications

Interpolate, Differentiate, Integrate are now algorithmic struct which can be efficiently overloaded.

### Bindings

Add FCL object bindings


## [1.2.1] - 2016-10-17

### Summary

This release is a minor patch of the previous release 1.2.0.

This release is directly accessible as a Debian package. Please see https://github.com/stack-of-tasks/pinocchio/wiki/installation for further details.

### New
- The Python bindings are aligned and free of unnecessary allocations
- Add documentation option which allows to not install the documentation
- Introduces container::aligned_vector to automatically create an std::vector with specific aligned allocator

### API modifications
- Remove JointDense.
- Remove JointGeneric

### Fixes
- Solves the parsing of geometries in URDF module
- Fixes alignment issues on 32 bits architecture


## [1.2.0] - 2016-09-29

### Summary

The main modifications concern the update of the code to comply with the Humanoid Path Planner (HPP).

This release is directly accessible as a Debian package. Please see https://github.com/stack-of-tasks/pinocchio/wiki/installation for further details.

### New Features
- Add Joint{Model,Data} classes based on Joint{Model,Data}Base and Joint{Model,Data}Variant. Those classes call directly the visitors and make Variant accessible throw methods
- Add partial Joint{Model,Data}Composite. They allow a stack of joints without adding any Inertia.
- Increase Frame class. Frames can be of several types (BODY, JOINT, SENSOR, etc) and reflect the robot tree as it appears in the URDF conventions. Frames have two attributes: parent which the direct Joint parent in the Joint tree, previousFrame which correspond to the parent Frame in the tree of Frames).
- Adding Python parser which is able to read models written in Python.
- Add algo checker to check the validity of a model.
- Improve documentation.

### API modifications
- Model has some methods deprecated. The default name has been removed.
- The Geometry classes have been updated and several methods have been set to deprecated. They now use Frames as parent instead of Joint directly: a Geometry is now supported by a BODY.
- Add active collision pair flags in GeomData which define the active collision pairs.
- Unify naming conventions (nframes, njoints, etc).

### Fixes
- The UDRF parser can now deal with more complex topologies. It properly handles the stack of geometries for each BODY.
- Improve packaging mainly around the Python part.


## [1.1.2] - 2016-05-31

### Summary

This release is directly accessible as a Debian package. Please see https://github.com/stack-of-tasks/pinocchio/wiki/installation for further details.

### New Features
- Added operational frames (that are a Plucker coordinate frame attached to a parent joint inside a kinematic tree). Position and Jacobian of such frames can be computed
- Geometry primitives can now be handled (and added to the Pinocchio GeometryModel) when encountered in an urdf file
- Implemented simple srdf parsing for GeometryData : parse the desactivated collision pairs
- Added Articulated Body Algorithm (ABA), and CCRBA
- When parsing a urdf file, now look in the environment variable ROS_PACKAGE_PATH for directories where to search for meshes. Users can provide hint directories to search in as a priority. Updated python RobotWrapper consequently
- Added forward dynamics with contact algorithm
- Added algorithms working with vectors of configuration or velocity(either on a JointModel or on a Model, iterating through all the kinematic tree)
  - One can integrate a configuration at a constant velocity during a unit time
  - One can differentiate two configurations (i.e compute the velocity that must be integrated during a unit time to go from first configuration to the other )
  - One can interpolate between two configurations
  - One cancompute the distance between two configurations ( such as dist = norm ( difference) )
  - One can shoot a configuration uniformly sampled between specified limits
- Added Impulse Dynamic Algorithm
- Completed the list of method to access or call Joint's data or method when joint are stored in a variant.
- Added JointAccessor that is a general joint encapsulating a JointVariant ( abstracting the use of visitors for the user).

### API modifications
- Moved limits from joint models to Model as vectors of size nq for position limits and size nv for velocity and effort limits
- The Geometry objects stored in GeometryModel are now splitted in two types : visual and collision

### Minor
- Improved documentation of Data, Model, Spatial Classes
- Improved efficiency when executing algorithms
- One can now create Inertia for simple shapes such as cylinders, boxes, ellipsoid
- Rework some unittests to increase to coverage of whole package ( C++ and Python )

### Bugs Fixed
- Fixed operator Inertia x constraint in JointSphericalZYX
- Fixed the Dense conversion of joints (models and datas)
- Fixed bugs in JointRevoluteUnaligned and JointPrismaticUnaligned to access the access when visiting a variant containing such joints with boost::fusion


## [1.1.0] - 2016-02-04

### Summary

### New Features
- Spatial classes now follow the CRTP Design Pattern, for performance reasons.
- JointModels are now exposed in Python. This feature enables one to load a URDF model with a precise root joint and to create his/her own model.
- Python models can now be created by hand ( ex: buildEmptyModel() + calls to addBody() )
- Added utility tools to check an urdf model ( same as check_urdf but dislpay the Pinocchio model created from urdf parsing)
- Add unaligned prismatic joint
- Add geometry through Flexible Collision Library ([hpp-fcl](https://github.com/humanoid-path-planner/hpp-fcl))
  - Add dedicated structs  to handle geometry. GeometryModel (list of geometry objects and its relation wrt kinematic model) and GeometryData
  - When parsing urdf, meshes can be read from collada files and handled in Pinocchio
  - Created parser that handles geometry and exposed it in python
  - Add algorithms to update the geometry kinematics, to compute the distances for pairs of collision or if they are colliding or not.
- Added algorithms to compute the kinetic energy, the potential energy and exposed it in python
- The complete documentation is in progress

### API modifications
- Change name of kinematics algorithms: now forwardKinematics instead of previous geometry, kinematics and dynamics.

### Minor
- SimpleHumanoid is now built with joint limits
- Handle floating joints in urdf parsing
- Slight separation between joints and body in Model to avoid confusion
- Internally, Motion and Force classes now use a 6D-vector instead of two 3D-vectors for linear and angular part

### Bugs Fixed
- Fixed a bug when trying to merge a link with its parent in case of fixed joint. Now merge only if it has an inertial tag.
- All the algorithms are now set to inline
- Fix compilation errors

### Installation

The source of the release are available in the file **pinocchio-1.1.0.tar.gz** just below along with a binary version for 64-bits Debian architecture of Pinocchio **pinocchio_1.1.0_amd64.deb** and its dependencies. For information, those packages will be installed in _/opt/openrobots_ directory.


## [1.0.2] - 2015-09-14

### Summary

### New Features
- The limits in position, velocity and torque for joints Revolute and Prismatic are now parsed from urdf model and accessible
- Implementation of exp and log functions on SE3 in C++ with its python binding thanks to [@aelkhour](https://github.com/aelkhour)
- Data now contains information relative to the center of mass position, velocity and acceleration
- Add Lua parser - compatible with RBDL
- Add translational joint
- Add planar joint

### Minor
- Reduction of compilation warnings.

### Bugs Fixed
- Fixed bug in operator Y*S in JointRevoluteUnaligned


## [1.0.0] - 2015-04-03

The following algorithms are implemented.
    • Recursive Newton-Euler algorithm (RNEA, i.e inverse dynamics)
    • Composite Rigid Body algorithm (CRBA, i.e generalized inertia matrix)
    • Sparse Cholesky decomposition of the inertia matrix (for constrained forward-dynamics resolution)
    • Placement Jacobians (i.e application from configuration velocities to end-effector spatial velocities), along with computation of body placements, velocities and accelerations.
    • Center of mass and its Jacobian

The model can either be parsed from a URDF format or be created by appendending bodies. The following joint models are implemented.
    • Revolute X, Y, Z (optimized) and unaligned with Cartesian directions
    • Prismatic X, Y, Z
    • Spherical (with and withoug singularities)
    • FreeFlyer (i.e. no constraint, for mobile robots like humanoids -- using quaternion representation for the rotation)
        • Fixed (concatenation of two consecutive bodies)


[Unreleased]: https://github.com/stack-of-tasks/pinocchio/compare/v4.2.0...HEAD
[4.2.0]: https://github.com/stack-of-tasks/pinocchio/compare/v4.1.0...v4.2.0
[4.1.0]: https://github.com/stack-of-tasks/pinocchio/compare/v4.0.0...v4.1.0
[4.0.0]: https://github.com/stack-of-tasks/pinocchio/compare/v3.9.0...v4.0.0
[3.9.0]: https://github.com/stack-of-tasks/pinocchio/compare/v3.8.0...v3.9.0
[3.8.0]: https://github.com/stack-of-tasks/pinocchio/compare/v3.7.0...v3.8.0
[3.7.0]: https://github.com/stack-of-tasks/pinocchio/compare/v3.6.0...v3.7.0
[3.6.0]: https://github.com/stack-of-tasks/pinocchio/compare/v3.5.0...v3.6.0
[3.5.0]: https://github.com/stack-of-tasks/pinocchio/compare/v3.4.0...v3.5.0
[3.4.0]: https://github.com/stack-of-tasks/pinocchio/compare/v3.3.1...v3.4.0
[3.3.1]: https://github.com/stack-of-tasks/pinocchio/compare/v3.3.0...v3.3.1
[3.3.0]: https://github.com/stack-of-tasks/pinocchio/compare/v3.2.0...v3.3.0
[3.2.0]: https://github.com/stack-of-tasks/pinocchio/compare/v3.1.0...v3.2.0
[3.1.0]: https://github.com/stack-of-tasks/pinocchio/compare/v3.0.0...v3.1.0
[3.0.0]: https://github.com/stack-of-tasks/pinocchio/compare/v2.7.1...v3.0.0
[2.7.1]: https://github.com/stack-of-tasks/pinocchio/compare/v2.7.0...v2.7.1
[2.7.0]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.21...v2.7.0
[2.6.21]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.20...v2.6.21
[2.6.20]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.19...v2.6.20
[2.6.19]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.18...v2.6.19
[2.6.18]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.17...v2.6.18
[2.6.17]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.16...v2.6.17
[2.6.16]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.15...v2.6.16
[2.6.15]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.14...v2.6.15
[2.6.14]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.13...v2.6.14
[2.6.13]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.12...v2.6.13
[2.6.12]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.11...v2.6.12
[2.6.11]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.10...v2.6.11
[2.6.10]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.9...v2.6.10
[2.6.9]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.8...v2.6.9
[2.6.8]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.7...v2.6.8
[2.6.7]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.6...v2.6.7
[2.6.6]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.5...v2.6.6
[2.6.5]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.4...v2.6.5
[2.6.4]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.3...v2.6.4
[2.6.3]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.2...v2.6.3
[2.6.2]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.1...v2.6.2
[2.6.1]: https://github.com/stack-of-tasks/pinocchio/compare/v2.6.0...v2.6.1
[2.6.0]: https://github.com/stack-of-tasks/pinocchio/compare/v2.5.6...v2.6.0
[2.5.6]: https://github.com/stack-of-tasks/pinocchio/compare/v2.5.5...v2.5.6
[2.5.5]: https://github.com/stack-of-tasks/pinocchio/compare/v2.5.4...v2.5.5
[2.5.4]: https://github.com/stack-of-tasks/pinocchio/compare/v2.5.3...v2.5.4
[2.5.3]: https://github.com/stack-of-tasks/pinocchio/compare/v2.5.2...v2.5.3
[2.5.2]: https://github.com/stack-of-tasks/pinocchio/compare/v2.5.1...v2.5.2
[2.5.1]: https://github.com/stack-of-tasks/pinocchio/compare/v2.5.0...v2.5.1
[2.5.0]: https://github.com/stack-of-tasks/pinocchio/compare/v2.4.7...v2.5.0
[2.4.7]: https://github.com/stack-of-tasks/pinocchio/compare/v2.4.6...v2.4.7
[2.4.6]: https://github.com/stack-of-tasks/pinocchio/compare/v2.4.5...v2.4.6
[2.4.5]: https://github.com/stack-of-tasks/pinocchio/compare/v2.4.4...v2.4.5
[2.4.4]: https://github.com/stack-of-tasks/pinocchio/compare/v2.4.3...v2.4.4
[2.4.3]: https://github.com/stack-of-tasks/pinocchio/compare/v2.4.2...v2.4.3
[2.4.2]: https://github.com/stack-of-tasks/pinocchio/compare/v2.4.1...v2.4.2
[2.4.1]: https://github.com/stack-of-tasks/pinocchio/compare/v2.4.0...v2.4.1
[2.4.0]: https://github.com/stack-of-tasks/pinocchio/compare/v2.3.1...v2.4.0
[2.3.1]: https://github.com/stack-of-tasks/pinocchio/compare/v2.3.0...v2.3.1
[2.3.0]: https://github.com/stack-of-tasks/pinocchio/compare/v2.2.3...v2.3.0
[2.2.3]: https://github.com/stack-of-tasks/pinocchio/compare/v2.2.2...v2.2.3
[2.2.2]: https://github.com/stack-of-tasks/pinocchio/compare/v2.2.1...v2.2.2
[2.2.1]: https://github.com/stack-of-tasks/pinocchio/compare/v2.2.0...v2.2.1
[2.2.0]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.11...v2.2.0
[2.1.11]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.10...v2.1.11
[2.1.10]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.9...v2.1.10
[2.1.9]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.8...v2.1.9
[2.1.8]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.7...v2.1.8
[2.1.7]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.6...v2.1.7
[2.1.6]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.5...v2.1.6
[2.1.5]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.4...v2.1.5
[2.1.4]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.3...v2.1.4
[2.1.3]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.2...v2.1.3
[2.1.2]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.1...v2.1.2
[2.1.1]: https://github.com/stack-of-tasks/pinocchio/compare/v2.1.0...v2.1.1
[2.1.0]: https://github.com/stack-of-tasks/pinocchio/compare/v2.0.0...v2.1.0
[2.0.0]: https://github.com/stack-of-tasks/pinocchio/compare/v1.3.3...v2.0.0
[1.3.3]: https://github.com/stack-of-tasks/pinocchio/compare/v1.3.2...v1.3.3
[1.3.2]: https://github.com/stack-of-tasks/pinocchio/compare/v1.3.1...v1.3.2
[1.3.1]: https://github.com/stack-of-tasks/pinocchio/compare/v1.3.0...v1.3.1
[1.3.0]: https://github.com/stack-of-tasks/pinocchio/compare/v1.2.9...v1.3.0
[1.2.9]: https://github.com/stack-of-tasks/pinocchio/compare/v1.2.8...v1.2.9
[1.2.8]: https://github.com/stack-of-tasks/pinocchio/compare/v1.2.7...v1.2.8
[1.2.7]: https://github.com/stack-of-tasks/pinocchio/compare/v1.2.6...v1.2.7
[1.2.6]: https://github.com/stack-of-tasks/pinocchio/compare/v1.2.5...v1.2.6
[1.2.5]: https://github.com/stack-of-tasks/pinocchio/compare/v1.2.4...v1.2.5
[1.2.4]: https://github.com/stack-of-tasks/pinocchio/compare/v1.2.3...v1.2.4
[1.2.3]: https://github.com/stack-of-tasks/pinocchio/compare/v1.2.1...v1.2.3
[1.2.1]: https://github.com/stack-of-tasks/pinocchio/compare/v1.2.0...v1.2.1
[1.2.0]: https://github.com/stack-of-tasks/pinocchio/compare/v1.1.2...v1.2.0
[1.1.2]: https://github.com/stack-of-tasks/pinocchio/compare/v1.1.0...v1.1.2
[1.1.0]: https://github.com/stack-of-tasks/pinocchio/compare/v1.0.2...v1.1.0
[1.0.2]: https://github.com/stack-of-tasks/pinocchio/compare/v1.0.0...v1.0.2
[1.0.0]: https://github.com/stack-of-tasks/pinocchio/releases/tag/v1.0.0
