/* ----------------------------------------------------------------------------
 * GTDynamics Copyright 2020, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * See LICENSE for the license information
 * -------------------------------------------------------------------------- */
/** @file testConstrainedOptBenchmark.cpp
 * @brief Check the constrained benchmark examples and solver diagnostics.
 */
#include <CppUnitLite/TestHarness.h>
#include <examples/example_constraint_manifold/CableRobotBenchmark.h>
#include <examples/example_constraint_manifold/TwoVehicleTrajectory.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/PriorFactor.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>

using namespace gtsam;
using namespace gtdynamics;

TEST(ConstrainedOptBenchmark, OppositeVehicleHeadings) {
  using gtsam::symbol_shorthand::A, gtsam::symbol_shorthand::B;
  const Values gt = twoVehicleGroundTruth(100);
  for (size_t k = 1; k <= 100; ++k) {
    const auto &a = gt.at<Pose2>(A(k));
    const auto &b = gt.at<Pose2>(B(k));
    DOUBLES_EQUAL(0.1 * k, b.x(), 1e-12);
    DOUBLES_EQUAL(-a.theta(), b.theta(), 1e-12);
    DOUBLES_EQUAL(-0.1, gt.at<Pose2>(B(k - 1)).between(b).theta(), 1e-12);
  }
}

TEST(ConstrainedOptBenchmark, InitialTrajectoryDirectory) {
  ConstrainedOptBenchmark::Options options;
  options.id = "test_initial";
  const std::filesystem::path path =
      ConstrainedOptBenchmark::InitialTrajectoryPath(options);
  EXPECT(std::filesystem::is_directory(path.parent_path()));
  EXPECT(path.filename() == "test_initial_init_traj.csv");
}

TEST(ConstrainedOptBenchmark, NonlinearIterationCounts) {
  // Leave a free variable so the manifold methods also take nonzero steps.
  NonlinearFactorGraph costs, equalities;
  const auto unit = noiseModel::Unit::Create(1);
  costs.addPrior(1, 2.0, unit);
  costs.addPrior(2, 3.0, unit);
  equalities.addPrior(1, 1.0, unit);
  Values initial;
  initial.insert(1, 0.0);
  initial.insert(2, 0.0);
  const auto constraints =
      NonlinearEqualityConstraints::FromCostGraph(equalities);
  ConstrainedOptBenchmark::Options options;
  options.csvPath = "testBenchmarkIterations.csv";
  std::remove(options.csvPath.c_str());
  ConstrainedOptBenchmark runner(options);
  runner.setProblemFactory(
      [&]() { return EConsOptProblem(costs, constraints, initial); });
  size_t acceptedSteps = 0;
  LevenbergMarquardtParams lm;
  lm.iterationHook = [&](size_t, double before, double after) {
    if (after < before) ++acceptedSteps;
  };
  runner.setOuterLmBaseParams(lm);
  std::ostringstream latex;
  runner.run(latex);

  std::ifstream csv(options.csvPath);
  std::string line;
  std::getline(csv, line);  // Header
  size_t rows = 0, hookedIterations = 0;
  while (std::getline(csv, line)) {
    std::istringstream row(line);
    std::string field;
    for (int i = 0; i < 5; ++i) std::getline(row, field, ',');
    size_t iterations = 0;
    row >> iterations;
    EXPECT(iterations > 0);
    // GTSAM's AL solver reports its own total and does not invoke LM hooks.
    if (line.find("Augmented Lagrangian") == std::string::npos)
      hookedIterations += iterations;
    ++rows;
  }
  EXPECT_LONGS_EQUAL(5, rows);
  EXPECT_LONGS_EQUAL(acceptedSteps, hookedIterations);
  csv.close();
  std::remove(options.csvPath.c_str());
}

TEST(ConstrainedOptBenchmark, OriginalPenaltyAndMultiplierSchedules) {
  const Key key = Symbol('x', 0);
  const double target = 100.0;
  const double weight = 100.0;
  NonlinearFactorGraph costs, equalityCosts;
  costs.addPrior(key, target, noiseModel::Isotropic::Sigma(1, 0.1));
  equalityCosts.addPrior(key, 1.0, noiseModel::Unit::Create(1));
  const auto constraints =
      NonlinearEqualityConstraints::FromCostGraph(equalityCosts);
  Values initial;
  initial.insert(key, 0.0);
  ConstrainedOptBenchmark::Options options;
  options.methods = {ConstrainedOptBenchmark::Method::PENALTY,
                     ConstrainedOptBenchmark::Method::AUGMENTED_LAGRANGIAN};
  options.csvPath = "testConstrainedOptBenchmark.csv";
  ConstrainedOptBenchmark runner(options);
  runner.setProblemFactory(
      [&]() { return EConsOptProblem(costs, constraints, initial); });
  bool penaltyConfigured = false, almConfigured = false;
  runner.setPenaltyConfig([&](PenaltyOptimizerParams *params) {
    configureCableRobotPenalty(params);
    penaltyConfigured = true;
  });
  runner.setAugmentedLagrangianConfig([&](AugmentedLagrangianParams *params) {
    configureCableRobotAugmentedLagrangian(params);
    almConfigured = true;
  });
  size_t numResults = 0;
  runner.setResultCallback(
      [&](ConstrainedOptBenchmark::Method method, const Values &values) {
        ++numResults;
        double expected;
        if (method == ConstrainedOptBenchmark::Method::PENALTY) {
          const double mu = std::pow(2.0, 14);
          expected = (weight * target + mu) / (weight + mu);
        } else {
          // Solve the original scalar AL subproblems analytically, updating
          // lambda without the newer cap and doubling mu only on insufficient
          // contraction.
          double mu = 1, lambda = 0, previous = 0;
          expected = previous;
          for (int iteration = 0; iteration < 12; ++iteration) {
            expected = (weight * target + mu - lambda) / (weight + mu);
            lambda += mu * (expected - 1);
            if (std::abs(expected - 1) >= 0.25 * std::abs(previous - 1))
              mu *= 2;
            previous = expected;
          }
          EXPECT(mu > 10);  // Exercise uncapped dual updates.
        }
        DOUBLES_EQUAL(expected, values.at<double>(key), 1e-5);
      });
  std::ostringstream latex;
  runner.run(latex);
  EXPECT(penaltyConfigured && almConfigured);
  EXPECT_LONGS_EQUAL(2, numResults);
  std::remove(options.csvPath.c_str());
}

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}
