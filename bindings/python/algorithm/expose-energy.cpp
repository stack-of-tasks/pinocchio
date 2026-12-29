//
// Copyright (c) 2015-2020 CNRS INRIA
//

#include "pinocchio/bindings/python/algorithm/algorithms.hpp"
#include "pinocchio/algorithm/energy.hpp"

#include "pinocchio/bindings/python/utils/model-checker.hpp"

namespace pinocchio
{
  namespace python
  {

    void exposeEnergy()
    {
      typedef context::Scalar Scalar;
      typedef context::VectorXs VectorXs;
      using context::Options;

      bp::def(
        "computeKineticEnergy",
        &computeKineticEnergy<Scalar, Options, JointCollectionDefaultTpl, VectorXs, VectorXs>,
        bp::args("model", "data", "q", "v"),
        "Computes the forward kinematics and the kinetic energy of the system for the "
        "joint configuration and velocity given as input. The result is accessible "
        "through data.kinetic_energy.\n"
        "Parameters:\n"
        "\tmodel: model of the kinematic tree\n"
        "\tdata: data related to the model\n"
        "\tq: the joint configuration vector (size model.nq)\n"
        "\tv: the joint velocity vector (size model.nv)\n"
        "Inputs read from data: none\n"
        "Outputs stored in data: kinetic_energy, liMi, oMi, v\n"
        "Returns: the kinetic energy of the system in [J], stored in data.kinetic_energy.",
        mimic_not_supported_function<>(0));

      bp::def(
        "computeKineticEnergy", &computeKineticEnergy<Scalar, Options, JointCollectionDefaultTpl>,
        bp::args("model", "data"),
        "Computes the kinetic energy of the system for the "
        "given joint placement and velocity stored in data. The result is accessible through "
        "data.kinetic_energy.\n"
        "Parameters:\n"
        "\tmodel: model of the kinematic tree\n"
        "\tdata: data related to the model\n"
        "Remarks: pinocchio.forwardKinematics(model, data, q, v) should have been called first.\n"
        "Inputs read from data: v, joints\n"
        "Outputs stored in data: kinetic_energy\n"
        "Returns: the kinetic energy of the system in [J], stored in data.kinetic_energy.",
        mimic_not_supported_function<>(0));

      bp::def(
        "computePotentialEnergy",
        &computePotentialEnergy<Scalar, Options, JointCollectionDefaultTpl, VectorXs>,
        bp::args("model", "data", "q"),
        "Computes the potential energy of the system for the "
        "joint configuration given as input. The result is accessible through "
        "data.potential_energy.\n"
        "Parameters:\n"
        "\tmodel: model of the kinematic tree\n"
        "\tdata: data related to the model\n"
        "\tq: the joint configuration vector (size model.nq)\n"
        "Inputs read from data: none\n"
        "Outputs stored in data: potential_energy, liMi, oMi\n"
        "Returns: the potential energy of the system in [J], stored in data.potential_energy.",
        mimic_not_supported_function<>(0));

      bp::def(
        "computePotentialEnergy",
        &computePotentialEnergy<Scalar, Options, JointCollectionDefaultTpl>,
        bp::args("model", "data"),
        "Computes the potential energy of the system for the "
        "given joint placement stored in data. The result is accessible through "
        "data.potential_energy.\n"
        "Parameters:\n"
        "\tmodel: model of the kinematic tree\n"
        "\tdata: data related to the model\n"
        "Remarks: pinocchio.forwardKinematics(model, data, q) should have been called first.\n"
        "Inputs read from data: oMi\n"
        "Outputs stored in data: potential_energy\n"
        "Returns: the potential energy of the system in [J], stored in data.potential_energy.",
        mimic_not_supported_function<>(0));

      bp::def(
        "computeMechanicalEnergy",
        &computeMechanicalEnergy<Scalar, Options, JointCollectionDefaultTpl, VectorXs, VectorXs>,
        bp::args("model", "data", "q", "v"),
        "Computes the forward kinematics and the mechanical energy of the system for the "
        "joint configuration and velocity given as input. The result is accessible through "
        "data.mechanical_energy.\n"
        "A byproduct of this function is the computation of both data.kinetic_energy and "
        "data.potential_energy too.\n"
        "Parameters:\n"
        "\tmodel: model of the kinematic tree\n"
        "\tdata: data related to the model\n"
        "\tq: the joint configuration vector (size model.nq)\n"
        "\tv: the joint velocity vector (size model.nv)\n"
        "Inputs read from data: none\n"
        "Outputs stored in data: mechanical_energy, kinetic_energy, potential_energy, liMi, "
        "oMi, v\n"
        "Returns: the mechanical energy of the system in [J], stored in data.mechanical_energy.",
        mimic_not_supported_function<>(0));

      bp::def(
        "computeMechanicalEnergy",
        &computeMechanicalEnergy<Scalar, Options, JointCollectionDefaultTpl>,
        bp::args("model", "data"),
        "Computes the mechanical energy of the system for the "
        "given joint placement and velocity stored in data. The result is accessible through "
        "data.mechanical_energy.\n"
        "A byproduct of this function is the computation of both data.kinetic_energy and "
        "data.potential_energy too.\n"
        "Parameters:\n"
        "\tmodel: model of the kinematic tree\n"
        "\tdata: data related to the model\n"
        "Remarks: pinocchio.forwardKinematics(model, data, q, v) should have been called first.\n"
        "Inputs read from data: oMi, v, joints\n"
        "Outputs stored in data: mechanical_energy, kinetic_energy, potential_energy\n"
        "Returns: the mechanical energy of the system in [J], stored in data.mechanical_energy.",
        mimic_not_supported_function<>(0));
    }

  } // namespace python
} // namespace pinocchio
