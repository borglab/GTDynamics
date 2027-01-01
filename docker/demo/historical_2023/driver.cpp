// See LICENSE for the license information

/**
 * @file  driver.cpp
 * @brief Reconstruction of the 2023 solvers, not a GTDynamics benchmark.
 * @author OpenSourceRoboticsRepos
 *
 * Runs one scenario of examples/example_constraint_manifold with the authors'
 * problem definition and optimizers, but with the solver schedules of the June
 * 2023 version of the examples (commit a9622650), and prints 17 digits.
 *
 * The violation is evaluated here from the unwhitened error of every factor of
 * the constraint graph (metres, radians, newtons...), not by the benchmark.
 *
 * Environment (two-vehicle scenarios only): OSRR_NOISE, see ReplicaSampler;
 * OSRR_HEADING=2023 (default) or repository, see GroundTruth.
 *
 * Usage: osrr_<scenario> OUTDIR REPEATS METHOD[,METHOD...]
 *        methods: soft penalty alm (2023 loop) almg (GTSAM) sqp cmf cmi
 */
#include <gtdynamics/cmopt/BasisRetractor.h>
#include <gtdynamics/cmopt/NonlinearManifoldOptimizer.h>
#include <gtdynamics/constrained_optimizer/ConstrainedOptBenchmark.h>
#include <gtdynamics/constrained_optimizer/SQPOptimizer.h>
#include <gtsam/constrained/NonlinearEqualityConstraint.h>
#include <gtsam/linear/Sampler.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/sam/RangeFactor.h>
#include <gtsam/slam/BetweenFactor.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#if defined(SCENARIO_CONNECTED) || defined(SCENARIO_RANGE)
#include <cstdlib>
#include <random>

/* Stand-in for gtsam::Sampler. With OSRR_NOISE=libcxx it returns the normal
 * draws that libc++ (macOS) makes from the same engine and seed; with
 * OSRR_NOISE=libstdcxx those of libstdc++, as a test of this class; unset, it
 * calls gtsam::Sampler. Both libraries use the polar method and differ in which
 * value of the pair they return first.
 */
class ReplicaSampler {
 public:
  explicit ReplicaSampler(const gtsam::noiseModel::Diagonal::shared_ptr& model)
      : original_(model), sigmas_(model->sigmas()) {
    const char* mode = std::getenv("OSRR_NOISE");
    mode_ = mode ? mode : "";
  }
  gtsam::Vector sample() {
    if (mode_.empty()) return original_.sample();
    gtsam::Vector out(sigmas_.size());
    for (int i = 0; i < out.size(); ++i) {
      double u, v, r2;
      do {
        u = 2 * uniform() - 1;
        v = 2 * uniform() - 1;
        r2 = u * u + v * v;
      } while (r2 > 1 || r2 == 0);
      out(i) = sigmas_(i) * (mode_ == "libcxx" ? u : v) *
               std::sqrt(-2 * std::log(r2) / r2);
    }
    return out;
  }

 private:
  double uniform() { return std::generate_canonical<double, 53>(engine_); }
  gtsam::Sampler original_;
  gtsam::Vector sigmas_;
  std::string mode_;
  std::mt19937_64 engine_{42u};
};
#define Sampler ReplicaSampler
#endif

#define main upstream_main
#if defined(SCENARIO_CONNECTED)
#include "main_connected_poses.cpp"
#elif defined(SCENARIO_RANGE)
#include "main_range_constraint.cpp"
#endif
#undef main

#include "CableRobotBenchmark.h"
#if defined(SCENARIO_CARTPOLE)
#include "CartPoleUtils.h"
#elif defined(SCENARIO_QUADRUPED)
#include <gtdynamics/cmopt/ProjectionRetractor.h>

#include "QuadrupedUtils.h"
#elif defined(SCENARIO_CABLE)
#include <gtdynamics/cablerobot/utils/CableRobotUtils.h>
#endif

using namespace gtdynamics;
using gtsam::LevenbergMarquardtParams;
using gtsam::NonlinearFactorGraph;
using gtsam::Values;

struct Scenario {
  std::string name;
  NonlinearFactorGraph costs, constraints;
  Values init;
  double softMu = 1.0;
  LevenbergMarquardtParams lmSoft, lmMulti, lmCm;
  size_t itersF = 100, itersI = 1;
  bool finalI = true;
  std::function<ManifoldOptimizerParameters()> mopt;
  std::function<void(const Values&, const std::string&)> dump;
};

/// h(x) + bias, for the 2023 augmented Lagrangian loop.
class ShiftedFactor : public gtsam::NoiseModelFactor {
 public:
  ShiftedFactor(const gtsam::NoiseModelFactor::shared_ptr& f,
                const gtsam::Vector& bias, double mu)
      : gtsam::NoiseModelFactor(gtsam::noiseModel::Diagonal::Sigmas(
                                    f->noiseModel()->sigmas() / std::sqrt(mu)),
                                f->keys()),
        factor_(f),
        bias_(bias) {}
  gtsam::Vector unwhitenedError(
      const Values& x,
      gtsam::OptionalMatrixVecType H = nullptr) const override {
    return factor_->unwhitenedError(x, H) + bias_;
  }

 private:
  gtsam::NoiseModelFactor::shared_ptr factor_;
  gtsam::Vector bias_;
};

/// Transcription of AugmentedLagrangianOptimizer.cpp at commit a9622650.
static Values AugmentedLagrangian2023(const NonlinearFactorGraph& costs,
                                      const NonlinearFactorGraph& constraints,
                                      Values values,
                                      const LevenbergMarquardtParams& lm) {
  std::vector<gtsam::NoiseModelFactor::shared_ptr> h;
  std::vector<gtsam::Vector> z;
  for (const auto& f : constraints) {
    h.push_back(std::dynamic_pointer_cast<gtsam::NoiseModelFactor>(f));
    z.push_back(gtsam::Vector::Zero(f->dim()));
  }
  auto scaled = [&h](const Values& x) {
    double sum = 0;
    for (const auto& f : h)
      sum += f->unwhitenedError(x)
                 .cwiseQuotient(f->noiseModel()->sigmas())
                 .squaredNorm();
    return std::sqrt(sum);
  };
  double mu = 1.0;
  for (int i = 0; i < 12; ++i) {
    NonlinearFactorGraph merit = costs;
    for (size_t j = 0; j < h.size(); ++j)
      merit.emplace_shared<ShiftedFactor>(h[j], z[j] / mu, mu);
    const Values result =
        gtsam::LevenbergMarquardtOptimizer(merit, values, lm).optimize();
    for (size_t j = 0; j < h.size(); ++j)
      z[j] += mu * h[j]->unwhitenedError(result);
    if (scaled(result) >= 0.25 * scaled(values)) mu *= 2;
    values = result;
  }
  return values;
}

static RetractionParams& retraction(const ManifoldOptimizerParameters& p) {
  return *std::dynamic_pointer_cast<RetractorCreator>(
              p.constraintManifoldParams->retractorCreator)
              ->params();
}

#if defined(SCENARIO_CONNECTED) || defined(SCENARIO_RANGE)
static void DumpPoses(const Values& v, const std::string& path) {
  std::ofstream out(path);
  out << std::setprecision(17) << "k,ax,ay,ath,bx,by,bth\n";
  for (size_t k = 0; k <= kNumSteps; ++k) {
    const auto a = v.at<gtsam::Pose2>(A(k)), b = v.at<gtsam::Pose2>(B(k));
    out << k << "," << a.x() << "," << a.y() << "," << a.theta() << "," << b.x()
        << "," << b.y() << "," << b.theta() << "\n";
  }
}

static void DumpOdometry(const NonlinearFactorGraph& costs,
                         const std::string& path) {
  std::ofstream out(path);
  out << std::setprecision(17) << "vehicle,k,dx,dy,dth\n";
  for (const auto& f : costs) {
    auto b = std::dynamic_pointer_cast<gtsam::BetweenFactor<gtsam::Pose2>>(f);
    if (!b) continue;
    const gtsam::Symbol s(b->key1());
    const auto m = b->measured();
    out << s.chr() << "," << s.index() << "," << m.x() << "," << m.y() << ","
        << m.theta() << "\n";
  }
}

/* Ground truth. Until 2026 the examples wrote the heading of B as "-k * 0.1"
 * with an unsigned k, which wraps around: B keeps one heading for all k >= 1.
 * "2023" keeps that, so the reconstruction does not change when the examples
 * are corrected; "repository" takes the function of the compiled revision.
 */
static Values GroundTruth() {
  const char* mode = std::getenv("OSRR_HEADING");
  const std::string heading = mode ? mode : "2023";
  if (heading == "repository") return get_gt_values();
  if (heading != "2023") throw std::invalid_argument("OSRR_HEADING");
  Values gt;
  for (size_t k = 0; k <= kNumSteps; ++k) {
    gt.insert(A(k), gtsam::Pose2(k * 0.1, 5.0, k * 0.1));
    gt.insert(B(k), gtsam::Pose2(k * 0.1, -5.0, -k * 0.1));
  }
  return gt;
}

static Scenario Build(const std::string& outdir) {
  Scenario s;
  const auto gt = GroundTruth();
  s.constraints = get_constraints_graph(gt);
  s.softMu = 1e4;
#if defined(SCENARIO_CONNECTED)
  s.name = "connected";
  const auto odometry = GetOdoMeasurements(gt);
  s.costs = get_costs(gt, odometry);
  s.init = get_init_values(gt, odometry);
  for (auto* p : {&s.lmSoft, &s.lmMulti, &s.lmCm}) p->setlambdaUpperBound(1e10);
#else
  s.name = "range";
  s.costs = get_costs(gt);
  s.init = get_init_values(gt);
#endif
  DumpOdometry(s.costs, outdir + "/" + s.name + "_odometry.csv");
  DumpPoses(gt, outdir + "/" + s.name + "_truth.csv");
  s.mopt = [] {
    auto p = ConstrainedOptBenchmark::DefaultMoptParams();
    retraction(p).lmParams.linearSolverType =
        gtsam::NonlinearOptimizerParams::SEQUENTIAL_CHOLESKY;
    return p;
  };
  s.finalI = false;
  s.dump = DumpPoses;
  return s;
}
#elif defined(SCENARIO_CARTPOLE)
static Scenario Build(const std::string&) {
  Scenario s;
  s.name = "cartpole";
  const size_t n = 200;
  const double dt = 0.01;
  static CartPole cartpole;
  s.constraints.add(cartpole.getDynamicsGraph(n));
  s.constraints.add(cartpole.getUnactuatedGraph(n));
  s.constraints.add(cartpole.initStateGraph());
  s.costs.add(cartpole.finalStateGraph(n));
  s.costs.add(cartpole.getCollocation(n, dt));
  s.costs.add(cartpole.minTorqueCosts(n));
  s.init = cartpole.getInitValues(n, "zero");
  for (auto* p : {&s.lmSoft, &s.lmMulti, &s.lmCm}) p->setlambdaUpperBound(1e10);
  s.lmMulti.setMaxIterations(30);
  s.lmCm.setMaxIterations(30);
  s.mopt = [] {
    auto p = ConstrainedOptBenchmark::DefaultMoptParamsSV(
        cartpole.getBasisKeyFunction(true));
    retraction(p).checkFeasible = true;
    retraction(p).lmParams.linearSolverType =
        gtsam::NonlinearOptimizerParams::SEQUENTIAL_CHOLESKY;
    return p;
  };
  s.dump = [](const Values& v, const std::string& path) {
    std::ofstream out(path);
    out << std::setprecision(17) << "k,x,xd,xdd,force,th,thd,thdd,torque\n";
    const int j0 = cartpole.robot.joint("j0")->id();
    const int j1 = cartpole.robot.joint("j1")->id();
    for (size_t k = 0; k <= 200; ++k) {
      out << k;
      for (int j : {j0, j1})
        out << "," << JointAngle(v, j, k) << "," << JointVel(v, j, k) << ","
            << JointAccel(v, j, k) << "," << Torque(v, j, k);
      out << "\n";
    }
  };
  return s;
}
#elif defined(SCENARIO_QUADRUPED)
static Scenario Build(const std::string&) {
  Scenario s;
  s.name = "quadruped";
  static Vision60Robot robot;
  robot.express_redundancy = false;
  const size_t n = 30;
  const double dt = 0.1;
  const gtsam::Pose3 base(gtsam::Rot3::Identity(),
                          gtsam::Point3(0, 0, robot.nominal_height));
  const std::vector<gtsam::Pose3> goals{
      gtsam::Pose3(gtsam::Rot3::Ry(-0.2),
                   gtsam::Point3(0.2, 0, robot.nominal_height + 0.2))};
  std::vector<double> times{3.0};
  s.constraints = robot.getConstraintsGraphTrajectory(n);
  s.init = robot.getInitValuesTrajectory(n, dt, base, goals, times);
  s.costs.add(robot.collocationCosts(n, dt));
  s.costs.add(
      robot.boundaryCosts(base, gtsam::Vector6::Zero(), goals, times, dt));
  s.costs.add(robot.minTorqueCosts(n));
  s.costs.add(robot.frictionConeCosts(n));
  s.softMu = 1e2;
  for (auto* p : {&s.lmSoft, &s.lmMulti, &s.lmCm}) {
    p->minModelFidelity = 0.3;
    p->setlambdaUpperBound(1e10);
  }
  s.lmCm.setlambdaInitial(1e1);
  s.itersI = 10;
  s.mopt = [] {
    // The 2023 example used the metric projection retractor here; the current
    // example uses BasisRetractor.
    auto p = ConstrainedOptBenchmark::DefaultMoptParamsSV(
        robot.getBasisKeyFunction());
    auto r = std::make_shared<RetractionParams>();
    r->useBasisKeys = true;
    r->sigma = 1.0;
    r->applyBaseRetraction = true;
    r->checkFeasible = true;
    r->lmParams.linearSolverType =
        gtsam::NonlinearOptimizerParams::SEQUENTIAL_CHOLESKY;
    p.constraintManifoldParams->retractorCreator =
        std::make_shared<ProjectionRetractorCreator>(r);
    return p;
  };
  return s;
}
#elif defined(SCENARIO_CABLE)
static Scenario Build(const std::string&) {
  Scenario s;
  s.name = "cable";
  const size_t n = 1000;
  CableRobotParams params;
  params.timeStep = 0.01;
  params.torqueWeight = 1;
  params.waypointWeight = 100;
  params.initialPose = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1.5, 1.0, 0));
  const CableRobot robot(params);
  std::map<int, gtsam::Pose3> waypoints;
  for (size_t k = 0; k < n; ++k) {
    const double f = static_cast<double>(k) / (n - 1);
    waypoints.emplace(
        k, gtsam::Pose3(gtsam::Rot3(),
                        gtsam::Point3(1.5 + 0.2 * f, 1.0 + 0.1 * f, 0)));
  }
  s.constraints = robot.constraintFactors(n);
  for (const auto& [name, group] : robot.costFactors(n, waypoints))
    s.costs.add(group);
  s.init = robot.initialValues(n);
  s.softMu = 100;
  configureCableRobotLm(ConstrainedOptBenchmark::Method::SOFT, &s.lmSoft);
  configureCableRobotLm(ConstrainedOptBenchmark::Method::CM_F, &s.lmCm);
  s.finalI = false;
  s.mopt = [] { return cableRobotManifoldParams(); };
  return s;
}
#endif

int main(int argc, char** argv) {
  if (argc != 4) {
    std::cerr << "usage: " << argv[0] << " OUTDIR REPEATS METHODS\n";
    return 2;
  }
  const std::string outdir = argv[1];
  const int repeats = std::stoi(argv[2]);
  Scenario s = Build(outdir);
  const auto constraints =
      gtsam::NonlinearEqualityConstraints::FromCostGraph(s.constraints);
  const EConsOptProblem problem(s.costs, constraints, s.init);

  std::ofstream csv(outdir + "/" + s.name + "_results.csv", std::ios::app);
  csv << std::setprecision(17);
  if (csv.tellp() == 0)
    csv << "scenario,method,rep,f_dim,v_dim,time_s,init_s,lm_iters,raw_l2,raw_"
           "max,"
           "benchmark_l2,cost\n";

  std::stringstream list(argv[3]);
  std::string method;
  while (std::getline(list, method, ',')) {
    for (int rep = 0; rep < repeats; ++rep) {
      size_t iters = 0;
      double initSeconds = 0;
      std::chrono::steady_clock::time_point t0;
      auto elapsed = [&t0] {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                             t0)
            .count();
      };
      auto counted = [&iters](LevenbergMarquardtParams p) {
        p.iterationHook = [&iters](size_t, double, double) { ++iters; };
        return p;
      };
      size_t fDim = problem.costsDimension() + problem.constraintsDimension();
      size_t vDim = problem.valuesDimension();
      Values result;
      std::function<void()> work;
      if (method == "soft") {
        work = [&] {
          NonlinearFactorGraph graph = problem.costs();
          graph.add(problem.constraints().penaltyGraph(s.softMu));
          result = gtsam::LevenbergMarquardtOptimizer(graph, s.init,
                                                      counted(s.lmSoft))
                       .optimize();
        };
      } else if (method == "alm") {
        work = [&] {
          result = AugmentedLagrangian2023(s.costs, s.constraints, s.init,
                                           counted(s.lmMulti));
        };
      } else if (method == "penalty" || method == "almg") {
        work = [&] {
          NonlinearFactorGraph graph = problem.costs();
          graph.add(problem.constraints());
          if (method == "penalty") {
            auto p = std::make_shared<gtsam::PenaltyOptimizerParams>();
            configureCableRobotPenalty(p.get());
            p->lmParams = counted(s.lmMulti);
            result = gtsam::PenaltyOptimizer(graph, s.init, p).optimize();
          } else {
            auto p = std::make_shared<gtsam::AugmentedLagrangianParams>();
            configureCableRobotAugmentedLagrangian(p.get());
            p->lmParams = counted(s.lmMulti);
            result = gtsam::AugmentedLagrangianOptimizer(graph, s.init, p)
                         .optimize();
          }
        };
      } else if (method == "sqp") {
        work = [&] {
          auto p = std::make_shared<SQPParams>();
          p->lm_params = s.lmSoft;
          SQPOptimizer optimizer(p);
          result = optimizer.optimize(s.costs, constraints, {}, s.init);
          iters = optimizer.details().size();
        };
      } else if (method == "cmf" || method == "cmi") {
        work = [&] {
          auto p = s.mopt();
          retraction(p).lmParams.setMaxIterations(method == "cmf" ? s.itersF
                                                                  : s.itersI);
          if (method == "cmi" && s.finalI) p.retractFinalValues = true;
          NonlinearManifoldOptimizer optimizer(p, counted(s.lmCm));
          const auto mp = optimizer.initializeManifoldOptimizationProblem(
              s.costs, constraints, s.init);
          std::tie(fDim, vDim) = mp.problemDimension();
          // The authors' benchmark starts its clock after this projection of
          // the initial values; both parts are recorded.
          initSeconds = elapsed();
          result = optimizer.optimizeManifoldProblem(mp);
        };
      } else {
        std::cerr << "unknown method " << method << "\n";
        return 2;
      }
      t0 = std::chrono::steady_clock::now();
      work();
      const double seconds = elapsed() - initSeconds;

      double sum = 0, worst = 0;
      for (const auto& f : s.constraints) {
        const auto e = std::dynamic_pointer_cast<gtsam::NoiseModelFactor>(f)
                           ->unwhitenedError(result);
        sum += e.squaredNorm();
        worst = std::max(worst, e.cwiseAbs().maxCoeff());
      }
      csv << s.name << "," << method << "," << rep << "," << fDim << "," << vDim
          << "," << seconds << "," << initSeconds << "," << iters << ","
          << std::sqrt(sum) << "," << worst << ","
          << problem.evaluateEConstraintViolationL2Norm(result) << ","
          << s.costs.error(result) << std::endl;
      std::cout << std::setprecision(6) << s.name << " " << method << " "
                << fDim << "x" << vDim << " t=" << seconds << " it=" << iters
                << " viol=" << std::sqrt(sum)
                << " cost=" << s.costs.error(result) << std::endl;
      if (rep == 0 && s.dump)
        s.dump(result, outdir + "/" + s.name + "_" + method + "_traj17.csv");
    }
  }
  return 0;
}
