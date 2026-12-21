// Solve each prescribed sample independently with native GTDynamics factors.
#include <gtdynamics/cmopt/ConstraintManifold.h>
#include <gtdynamics/dynamics/Dynamics.h>
#include <gtdynamics/factors/ConstVarFactor.h>
#include <gtdynamics/kinematics/Kinematics.h>
#include <gtdynamics/mechanics/Mechanics.h>
#include <gtdynamics/universal_robot/sdf.h>
#include <gtdynamics/utils/values.h>
#include <gtsam/linear/GaussianBayesNet.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/constrained/NonlinearEqualityConstraint.h>

#include <iomanip>
#include <iostream>

using namespace gtdynamics;
using gtsam::Vector3;
using gtsam::Vector6;

int main(int argc, char** argv) {
  if (argc != 2) return 1;
  const auto robot = CreateRobotFromFile(argv[1]).fixLink("base");
  const Slice slice(0);
  const Kinematics kin;
  const Mechanics mech;
  const auto joints = robot.joints();  // J1, J2, J3 in name order
  // One variable block per assignment. R is the reaction on the parent, F the
  // incoming wrench on the child. Eliminate toward the tip, then back to A0.
  gtsam::Ordering order;
  for (const auto& joint : joints) order.push_back(TorqueKey(joint->id()));
  for (const auto& joint : joints) {
    order.push_back(WrenchKey(joint->parent()->id(), joint->id()));
    order.push_back(WrenchKey(joint->child()->id(), joint->id()));
  }
  for (auto it = joints.rbegin(); it != joints.rend(); ++it)
    order.push_back(TwistAccelKey((*it)->child()->id()));
  order.push_back(TwistAccelKey(robot.link("base")->id()));

  const auto upper = robot.link("upper")->id();
  const auto load = ContactWrenchKey(upper, 0, 0);
  // These input factors are substituted exactly before either solve.
  const auto scalar = gtsam::noiseModel::Unit::Create(1);
  const auto spatial = gtsam::noiseModel::Unit::Create(6);
  std::cout << std::setprecision(15);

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
      double q, v, a;
      if (!(std::cin >> q >> v >> a)) return 1;
      for (const auto& [key, value] : {std::pair{JointAngleKey(j), q},
                                       std::pair{JointVelKey(j), v},
                                       std::pair{JointAccelKey(j), a}}) {
        graph.addPrior(key, value, scalar);
        initial.insert(key, value);
      }
      InsertTorque(&initial, j, 0, 0.);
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
    // Substitute q, qdot, qddot, poses, twists and the applied wrench.
    // The remaining residuals are affine, so linearization at zero is exact.
    auto fixed = initial;
    gtsam::Values zero;
    for (const auto key : order) {
      zero.insert(key, initial.at(key));
      fixed.erase(key);
    }
    const auto conditioned = ConstVarGraph(graph, fixed);
    // Reference calculation. Every factor is an equality. The 63 scalar
    // constraints fix all 63 unknowns, so initial projection is the entire
    // manifold solve. No cost factors or free tangent coordinates remain.
    using Equalities = gtsam::NonlinearEqualityConstraints;
    const auto constraints = std::make_shared<Equalities>(
        Equalities::FromCostGraph(conditioned));
    if (constraints->dim() != 63 || zero.dim() != 63) return 2;
    const ConstraintManifold manifold(constraints, zero);
    const auto& result = manifold.values();
    if (manifold.dim() != 0) return 3;

    // Check even the equations removed by substitution, in physical units.
    auto all = fixed;
    all.insert(result);
    const auto residual = Equalities::FromCostGraph(graph).violationVector(all, false);
    if (!residual.allFinite() || residual.cwiseAbs().maxCoeff() > 1e-9) {
      std::cerr << "Maximum constraint violation " << residual.cwiseAbs().maxCoeff() << '\n';
      return 4;
    }

    // Cross-check the app's elimination order using GTSAM's linear algebra.
    // QR triangularizes the square equality system. Back-substitute only
    // after the complete DAG has been built. No probabilities are assigned.
    const auto linear = conditioned.linearize(zero);
    const auto dag = linear->eliminateSequential(order, gtsam::EliminateQR);
    if (dag->size() != order.size() || conditioned.size() != order.size()) return 5;
    const auto solved = zero.retract(dag->optimize());
    for (const auto key : order)
      if (!solved.at(key).equals_(result.at(key), 1e-8)) return 6;

    // Record only the independent constraint-manifold result.
    for (const auto& joint : joints) std::cout << Torque(result, joint->id()) << ' ';
    std::cout << '\n';
  }
}
