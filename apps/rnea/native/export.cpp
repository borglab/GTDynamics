// Solve each prescribed sample independently with native GTDynamics factors.
#include <gtdynamics/dynamics/Dynamics.h>
#include <gtdynamics/factors/ConstVarFactor.h>
#include <gtdynamics/kinematics/Kinematics.h>
#include <gtdynamics/mechanics/Mechanics.h>
#include <gtdynamics/universal_robot/sdf.h>
#include <gtdynamics/utils/values.h>
#include <gtsam/constrained/NonlinearEqualityConstraint.h>

#include <Eigen/QR>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>

using namespace gtdynamics;
using gtsam::Vector3;
using gtsam::Vector6;

int main(int argc, char** argv) {
  const bool forward = argc == 3 && std::string(argv[2]) == "--forward";
  if (argc != 2 && !forward) return 1;
  const auto robot = CreateRobotFromFile(argv[1]).fixLink("base");
  const Slice slice(0);
  const Kinematics kin;
  const Mechanics mech;
  const auto joints = robot.joints();  // J1, J2, J3 in name order
  // Group columns by physical quantity. QR selects its own pivots,
  // independently of the elimination order used by the walkthrough.
  gtsam::KeyVector columns{TwistAccelKey(robot.link("base")->id())};
  for (const auto& joint : joints)
    columns.push_back(TwistAccelKey(joint->child()->id()));
  for (const auto& joint : joints)
    columns.push_back(WrenchKey(joint->child()->id(), joint->id()));
  for (const auto& joint : joints)
    columns.push_back(WrenchKey(joint->parent()->id(), joint->id()));
  for (const auto& joint : joints)
    columns.push_back(forward ? JointAccelKey(joint->id()) : TorqueKey(joint->id()));

  const auto upper = robot.link("upper")->id();
  const auto load = ContactWrenchKey(upper, 0, 0);
  // These input factors are substituted exactly before assembly.
  const auto scalar = gtsam::noiseModel::Unit::Create(1);
  const auto spatial = gtsam::noiseModel::Unit::Create(6);
  std::cout << std::setprecision(17);

  double gravity, push;
  while (std::cin >> gravity >> push) {
    DynamicsParameters parameters;
    parameters.gravity = Vector3(0, 0, -gravity);
    const Dynamics dyn(parameters);
    auto graph = kin.graph(slice, robot);
    graph.add(kin.fixedLinkObjectives(slice, robot));
    graph.add(kin.fixedLinkTwistObjectives(slice, robot));
    graph.add(kin.twistObjectives(slice, robot));
    graph.add(dyn.aFactors(slice, robot));
    graph.add(dyn.wrenchBalanceFactors(slice, robot, {{upper, {load}}}));
    graph.add(mech.wrenchEquivalenceFactors(slice, robot));
    graph.add(mech.torqueFactors(slice, robot));

    gtsam::Values initial;
    for (const auto& joint : joints) {
      const int j = joint->id();
      double q, v, input;
      if (!(std::cin >> q >> v >> input)) return 1;
      const auto prescribed = forward ? TorqueKey(j) : JointAccelKey(j);
      for (const auto& [key, value] : {std::pair{JointAngleKey(j), q},
                                       std::pair{JointVelKey(j), v},
                                       std::pair{prescribed, input}}) {
        graph.addPrior(key, value, scalar);
        initial.insert(key, value);
      }
      initial.insert(forward ? JointAccelKey(j) : TorqueKey(j), 0.0);
      InsertWrench(&initial, joint->parent()->id(), j, 0, Vector6::Zero());
      InsertWrench(&initial, joint->child()->id(), j, 0, Vector6::Zero());
    }
    initial = robot.forwardKinematics(initial, 0);
    for (const auto& link : robot.links())
      InsertTwistAccel(&initial, link->id(), 0, Vector6::Zero());

    // The world force acts 0.07 m beyond the upper arm's center of mass.
    const Vector3 direction(0.7854113652218391, 0.5848363913046567,
                            0.20271996148902824);
    const Vector3 f = Pose(initial, upper).rotation().unrotate(push * direction);
    Vector6 external;
    external << Vector3(0.07, 0, 0).cross(f), f;
    graph.addPrior(load, external, spatial);
    initial.insert(load, external);
    // Substitute q, qdot, qddot or torque, poses, twists and the applied wrench.
    // The remaining residuals are affine, so linearization at zero is exact.
    auto fixed = initial;
    gtsam::Values zero;
    std::map<gtsam::Key, size_t> offset;
    size_t n = 0;
    for (const auto key : columns) {
      offset[key] = n;
      n += initial.at(key).dim();
      zero.insert(key, initial.at(key));
      fixed.erase(key);
    }
    const auto conditioned = ConstVarGraph(graph, fixed);
    const auto equations = gtsam::NonlinearEqualityConstraints::FromCostGraph(conditioned);
    if (n != 63 || equations.dim() != n || equations.size() != columns.size()) return 2;

    // Each unscaled residual is A_i x - b_i. Stack those rows in graph order.
    gtsam::Matrix A = gtsam::Matrix::Zero(n, n);
    gtsam::Vector b(n);
    size_t row = 0;
    for (const auto& equation : equations) {
      std::vector<gtsam::Matrix> blocks(equation->size());
      b.segment(row, equation->dim()) = -equation->unwhitenedError(zero, &blocks);
      for (size_t j = 0; j < blocks.size(); ++j) {
        const auto col = offset.at(equation->keys()[j]);
        A.block(row, col, equation->dim(), blocks[j].cols()) = blocks[j];
      }
      row += equation->dim();
    }

    // Direct solution of the square system. No normal equations or damping.
    const Eigen::ColPivHouseholderQR<gtsam::Matrix> qr(A);
    if (qr.rank() != A.cols()) return 3;
    const gtsam::Vector x = qr.solve(b);
    if (!x.allFinite() || (A * x - b).lpNorm<Eigen::Infinity>() > 1e-10) return 4;

    // Verify every original equation in physical units, including the ones
    // removed by substitution.
    gtsam::VectorValues delta;
    for (const auto key : columns)
      delta.insert(key, x.segment(offset.at(key), zero.at(key).dim()));
    const auto result = zero.retract(delta);
    auto all = fixed;
    all.insert(result);
    const auto residual = gtsam::NonlinearEqualityConstraints::FromCostGraph(graph)
                              .violationVector(all, false);
    if (!residual.allFinite() || residual.cwiseAbs().maxCoeff() > 1e-9) return 5;

    // One record per sample: solved joint quantities, RHS, then (row-major index, value)
    // pairs for the sparse matrix. Suppress only floating-point roundoff.
    for (const auto& joint : joints) {
      const int j = joint->id();
      std::cout << (forward ? JointAccel(result, j) : Torque(result, j)) << ' ';
    }
    for (size_t i = 0; i < n; ++i) std::cout << b(i) << ' ';
    for (size_t i = 0; i < n; ++i)
      for (size_t j = 0; j < n; ++j)
        if (std::abs(A(i, j)) > 1e-12)
          std::cout << i * n + j << ' ' << A(i, j) << ' ';
    std::cout << '\n';
  }
}
