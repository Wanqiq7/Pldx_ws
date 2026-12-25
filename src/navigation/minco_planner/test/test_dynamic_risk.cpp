#include "minco_core/components/dynamic_guard.hpp"
#include "minco_core/components/trajectory_safety_checker.hpp"
#include "minco_core/header.hpp"
#include "minco_core/minco_planner.hpp"
#include "minco_core/minco_utils.hpp"
#include "rog_map/query_adapter.hpp"
#include "rog_map/terrain_types.hpp"
#include "traj_opt/dynamic_risk.hpp"
#include "traj_opt/minco_optimizer.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace minco_planner {

// Production declares this peer as a friend so the finite-difference tests can
// drive costFunctional directly without changing the optimizer's public API.
class MincoOptimizerTestPeer
{
public:
  using OptVars = MincoOptimizer::OptVars;

  static bool setup(MincoOptimizer & optimizer,
    const std::vector<Eigen::Vector3d> & waypoints,
    const Eigen::Matrix3d & head,
    const Eigen::Matrix3d & tail,
    const VecDf & local_magnitudes,
    const DynamicRisk * risk)
  {
    optimizer.opt_vars_.iter_num = 0;
    optimizer.opt_vars_.query_failure_count = 0;
    optimizer.opt_vars_.risk = risk;
    if (!optimizer.setupProblemAndCheck(waypoints, head, tail)) {
      return false;
    }
    optimizer.opt_vars_.local_magnitudes = local_magnitudes;
    optimizer.opt_vars_.penalty_log.resize(6);
    optimizer.opt_vars_.penalty_log.setZero();
    return true;
  }

  static void setRisk(MincoOptimizer & optimizer, const DynamicRisk * risk)
  {
    optimizer.opt_vars_.risk = risk;
  }

  static void setTimesAndPoints(MincoOptimizer & optimizer, const VecDf & times, const Mat3Df & points)
  {
    optimizer.opt_vars_.times = times;
    optimizer.opt_vars_.points = points.topRows<2>();
  }

  static OptVars & vars(MincoOptimizer & optimizer) { return optimizer.opt_vars_; }

  static double cost(MincoOptimizer & optimizer, const VecDf & x, VecDf & gradient)
  {
    return MincoOptimizer::costFunctional(&optimizer.opt_vars_, x, gradient);
  }

  static VecDf pack(const MincoOptimizer & optimizer)
  {
    const auto & vars = optimizer.opt_vars_;
    VecDf x(vars.dim_t + vars.dim_p);
    Eigen::Map<VecDf> tau(x.data(), vars.dim_t);
    gcopter::backwardMapTToTau(vars.times, tau);
    if (vars.dim_p > 0) {
      Eigen::Map<VecDf> xi(x.data() + vars.dim_t, vars.dim_p);
      xi = Eigen::Map<const VecDf>(vars.points.data(), vars.points.size());
    }
    return x;
  }

  static traj_opt::Trajectory trajectory(const MincoOptimizer & optimizer)
  {
    const auto & vars = optimizer.opt_vars_;
    vars.minco_solver_->setParameters(vars.points, vars.times);
    traj_opt::Trajectory traj;
    vars.minco_solver_->getTrajectory(traj);
    return traj;
  }
};

class MincoPlannerTestPeer
{
public:
  static VecDf allocateStoppingSeed(const MincoOptimizer::Config & cfg,
    const std::vector<Eigen::Vector3d> & path,
    const Eigen::Matrix3d & head,
    vec_Vec3f & points,
    VecDf & times,
    VecDf & local_limits,
    const VecDf & terrain = {})
  {
    MincoPlanner planner;
    planner.minco_config = cfg;
    return planner.PTAllocation(path, head, 0.0, points, times, local_limits, terrain);
  }
};

}  // namespace minco_planner

using namespace minco_planner;

namespace {

MincoOptimizer::Config riskConfig()
{
  MincoOptimizer::Config cfg;
  cfg.safe_dist = 0.3;
  cfg.max_vel = 1.5;
  cfg.max_acc = 2.0;
  cfg.rho = 0.01;
  cfg.smooth_eps = 0.01;
  cfg.magnitudeBounds = Eigen::Vector3d(cfg.safe_dist, cfg.max_vel, cfg.max_acc);
  cfg.penaltyWeights = Eigen::VectorXd::Zero(5);
  cfg.penaltyWeights << 0.0, 0.0, 0.0, 0.0, 10.0;
  cfg.integral_res = 16;
  cfg.print_optimizer_log = false;
  return cfg;
}

Eigen::Isometry3d rotatedTranslation()
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = (Eigen::AngleAxisd(0.75, Eigen::Vector3d::UnitZ()) *
                        Eigen::AngleAxisd(-0.28, Eigen::Vector3d::UnitY()) *
                        Eigen::AngleAxisd(0.22, Eigen::Vector3d::UnitX()))
                         .toRotationMatrix();
  transform.translation() = Eigen::Vector3d(2.4, -1.1, 0.35);
  return transform;
}

struct FiniteDifference
{
  double cost{};
  VecDf analytic;
  VecDf numeric;
  double max_abs_error{};
  double max_scaled_error{};
  int worst{};
};

FiniteDifference centralDifference(MincoOptimizer & optimizer, const VecDf & x, double step = 1e-6)
{
  FiniteDifference result;
  result.analytic = VecDf::Zero(x.size());
  result.cost = MincoOptimizerTestPeer::cost(optimizer, x, result.analytic);
  result.numeric = VecDf::Zero(x.size());
  VecDf perturbed = x;
  VecDf scratch = VecDf::Zero(x.size());
  for (int i = 0; i < x.size(); ++i) {
    perturbed = x;
    perturbed(i) += step;
    const double cost_plus = MincoOptimizerTestPeer::cost(optimizer, perturbed, scratch);
    perturbed = x;
    perturbed(i) -= step;
    const double cost_minus = MincoOptimizerTestPeer::cost(optimizer, perturbed, scratch);
    result.numeric(i) = (cost_plus - cost_minus) / (2.0 * step);
    const double error = std::abs(result.analytic(i) - result.numeric(i));
    if (error > result.max_abs_error) {
      result.max_abs_error = error;
      result.worst = i;
    }
    const double scale = std::max({1.0, std::abs(result.analytic(i)), std::abs(result.numeric(i))});
    result.max_scaled_error = std::max(result.max_scaled_error, error / scale);
  }
  return result;
}

struct RiskDerivative
{
  DynamicRisk::Sample sample;
  double max_gradient_error{};
  double time_derivative_error{};
};

RiskDerivative checkRiskDerivative(
  const DynamicRisk & risk, const Eigen::Vector3d & position, double time, double step = 1e-6)
{
  RiskDerivative result;
  result.sample = risk.evaluate(position, time);
  for (int axis = 0; axis < 3; ++axis) {
    Eigen::Vector3d plus = position;
    Eigen::Vector3d minus = position;
    plus(axis) += step;
    minus(axis) -= step;
    const double numeric =
      (risk.evaluate(plus, time).cost - risk.evaluate(minus, time).cost) / (2.0 * step);
    result.max_gradient_error =
      std::max(result.max_gradient_error, std::abs(numeric - result.sample.gradient(axis)));
  }
  const double numeric_time =
    (risk.evaluate(position, time + step).cost - risk.evaluate(position, time - step).cost) / (2.0 * step);
  result.time_derivative_error = std::abs(numeric_time - result.sample.timeDerivative);
  return result;
}

class ObstacleEsdf : public StaticPriorCostmap
{
public:
  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override
  {
    const Eigen::Vector3d delta = pos - Eigen::Vector3d(2.0, 0.0, 0.0);
    rog_map::QueryResult result;
    result.ok = true;
    result.status = rog_map::QueryStatus::OK;
    result.distance = delta.norm() - 0.55;
    result.gradient = delta.normalized();
    return result;
  }
};

traj_opt::Trajectory linearTrajectory()
{
  Eigen::MatrixXd coefficients = Eigen::MatrixXd::Zero(3, 6);
  coefficients(0, 4) = 1.0;
  coefficients(2, 4) = 0.5;
  traj_opt::Trajectory trajectory;
  trajectory.emplace_back(2.0, coefficients);
  return trajectory;
}

}  // namespace

TEST(MincoOptimizer, ActiveTimeBarrierAndAttractorMatchCentralDifference)
{
  auto cfg = riskConfig();
  cfg.penaltyWeights(3) = 25.0;
  MincoOptimizer optimizer(cfg);
  const std::vector<Eigen::Vector3d> waypoints{{0.0, 0.0, 0.0}, {0.65, -0.14, 0.09}, {1.4, 0.0, 0.0}};
  Eigen::Matrix3d head = Eigen::Matrix3d::Zero(), tail = head;
  head.col(1) = Eigen::Vector3d(1.1, 0.0, 0.0);
  tail.col(0) = waypoints.back();
  const VecDf local = VecDf::Constant(2, cfg.max_vel);
  ASSERT_TRUE(MincoOptimizerTestPeer::setup(optimizer, waypoints, head, tail, local, nullptr));

  const Eigen::Vector2d times(0.55, 0.60);
  Mat3Df points(3, 1);
  points.col(0) = Eigen::Vector3d(0.9, 0.0, 0.0);
  MincoOptimizerTestPeer::setTimesAndPoints(optimizer, times, points);
  const VecDf x = MincoOptimizerTestPeer::pack(optimizer);
  VecDf gradient(x.size());
  MincoOptimizerTestPeer::cost(optimizer, x, gradient);
  const auto & penalty_log = MincoOptimizerTestPeer::vars(optimizer).penalty_log;
  EXPECT_GT(penalty_log(4), 0.0);
  EXPECT_NEAR(penalty_log(5), std::sqrt(0.5) - times(1), 1e-12);

  const auto diff = centralDifference(optimizer, x);
  EXPECT_LT(diff.max_scaled_error, 1e-5);
}

TEST(MincoOptimizer, ReturnsObjectiveValue)
{
  auto cfg = riskConfig();
  cfg.rho = 10.0;
  MincoOptimizer optimizer(cfg);
  const std::vector<Eigen::Vector3d> waypoints{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}};
  Eigen::Matrix3d head = Eigen::Matrix3d::Zero(), tail = head;
  tail.col(0) = waypoints.back();
  traj_opt::Trajectory trajectory;
  const double cost =
    optimizer.optimize(waypoints, head, tail, VecDf::Constant(1, cfg.max_vel), trajectory);
  ASSERT_TRUE(std::isfinite(cost));
  ASSERT_NE(optimizer.lastReturnCode(), lbfgs::LBFGS_CONVERGENCE);
  EXPECT_DOUBLE_EQ(cost, optimizer.lastObjectiveTotal());
}

TEST(TerrainProfile, SlopeSpeedUsesConfiguredLinearRange)
{
  rog_map::MapSnapshot field;
  field.width = 10;
  field.height = 1;
  field.resolution = .05;
  field.terrain_types.assign(10, static_cast<uint8_t>(rog_map::TerrainType::SLOPE));
  const std::vector<Eigen::Vector3d> path{{.025, .025, 0.}, {.475, .025, 0.}};
  TerrainPolicy policy;
  const auto speed = [&](float angle) {
    field.slope_deg.assign(10, angle);
    return analyzeTerrain(path, field, Eigen::Isometry3d::Identity(), policy, 3.).limits[0];
  };
  EXPECT_DOUBLE_EQ(speed(7.f), 3.);
  EXPECT_DOUBLE_EQ(speed(8.f), 3.);
  EXPECT_DOUBLE_EQ(speed(12.f), 3. - 2. * 4. / 7.);
  EXPECT_DOUBLE_EQ(speed(15.f), 1.);
  EXPECT_DOUBLE_EQ(speed(22.f), 1.);
  policy.flat_slope_max_deg = 10.;
  policy.slope_full_deg = 18.;
  EXPECT_DOUBLE_EQ(speed(12.f), 2.5);
  policy.slope_full_deg = 10.;
  EXPECT_DOUBLE_EQ(speed(10.5f), 2.);
}

TEST(TerrainProfile, SlopedTunnelAndLastSegmentLimitOptimizedEntry)
{
  rog_map::MapSnapshot field;
  field.width = 120;
  field.height = 12;
  field.resolution = .05;
  field.origin_y = -.3;
  field.terrain_types.resize(1440);
  field.slope_deg.resize(1440);
  for (int i = 0; i < 1440; ++i) {
    const int x = i % field.width;
    if (x > 42 && x < 78) {
      field.terrain_types[i] = static_cast<uint8_t>(rog_map::TerrainType::TUNNEL);
    } else if (x > 82) {
      field.terrain_types[i] = static_cast<uint8_t>(rog_map::TerrainType::SLOPE);
      field.slope_deg[i] = 15.f;
    }
  }
  const std::vector<Eigen::Vector3d> path{{0., 0., 0.}, {2., 0., 0.}, {4., 0., 0.}, {5.9, 0., 0.}};
  const auto analyze = [&] {
    return analyzeTerrain(path, field, Eigen::Isometry3d::Identity(), {}, 3.);
  };
  EXPECT_TRUE(analyze().limits.isApprox(Eigen::Vector3d(3., 1.2, 1.)));
  for (int i = 0; i < 1440; ++i) {
    if (field.terrain_types[i] == static_cast<uint8_t>(rog_map::TerrainType::TUNNEL)) {
      field.slope_deg[i] = 22.f;
    }
  }
  const auto profile = analyze();
  ASSERT_TRUE(profile.limits.isApprox(Eigen::Vector3d(3., 1., 1.)));
  auto cfg = riskConfig();
  cfg.max_vel = cfg.magnitudeBounds[1] = 3.;
  cfg.penaltyWeights << 50000., 1500., 1500., 100., 50.;
  cfg.rho = 100.;
  MincoOptimizer optimizer(cfg);
  Eigen::Matrix3d head = Eigen::Matrix3d::Zero(), tail = head;
  tail.col(0) = path.back();
  vec_Vec3f points;
  VecDf times, limits;
  const auto nodes =
    MincoPlannerTestPeer::allocateStoppingSeed(cfg, path, head, points, times, limits, profile.limits);
  EXPECT_TRUE(nodes.isApprox(Eigen::Vector4d(0., 1., 1., 0.)));
  optimizer.setInitPsAndTs(points, times);
  traj_opt::Trajectory traj;
  ASSERT_TRUE(
    std::isfinite(optimizer.optimize(path, head, tail, limits, traj, nullptr, false, nullptr, &nodes)));
  EXPECT_LE(traj.getJuncVel(1).norm(), 1.005);
  EXPECT_LE(traj.getJuncVel(2).norm(), 1.005);
}

TEST(TerrainProfile, OnlyUpperSideOfStepAndRaisedLipReceivesCliffRisk)
{
  rog_map::MapSnapshot field;
  field.width = field.height = 40;
  field.resolution = .05;
  field.has_cliff_edge = true;
  field.terrain_types.resize(1600, static_cast<uint8_t>(rog_map::TerrainType::FLAT_GROUND));
  field.ground_z.resize(1600);
  field.dynamic_foreground.resize(1600);
  Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
  tf.translation().x() = 1.;
  TerrainPolicy policy;
  const auto analyze = [&](double y) {
    return analyzeTerrain({{-.5, y, 0.}, {.5, y, 0.}}, field, tf, policy, 3.);
  };
  for (bool raised : {false, true}) {
    for (int i = 0; i < 1600; ++i) {
      const int y = i / 40;
      field.ground_z[i] = y < 18 ? -.32f : raised ? (y <= 20 ? .027f : -.02f) : -.27f;
      if (y == 20) {
        field.terrain_types[i] = static_cast<uint8_t>(rog_map::TerrainType::CLIFF_EDGE);
      }
    }
    const auto high = analyze(1.425);
    EXPECT_DOUBLE_EQ(high.limits[0], policy.cliff_max_vel);
    ASSERT_FALSE(high.cliff.points.empty());
    EXPECT_NEAR(high.cliff.points.front().y(), 1.025, 1.e-9);
    EXPECT_LT(high.cliff.points.front().x(), 0.);
    const auto low = analyze(.625);
    EXPECT_DOUBLE_EQ(low.limits[0], 3.);
    EXPECT_TRUE(low.cliff.points.empty());
  }
  policy.cliff_slowdown_dist = .3;
  EXPECT_FALSE(analyze(1.425).cliff.points.empty());
  std::fill_n(field.dynamic_foreground.begin() + 800, 40, 1U);
  EXPECT_TRUE(analyze(1.425).cliff.points.empty());
}

TEST(TerrainProfile, CliffRepelsAwayFromEdgeEvenWithCloserOppositeWall)
{
  class Wall : public StaticPriorCostmap
  {
  public:
    rog_map::QueryResult query(const Eigen::Vector3d & p) const override
    {
      rog_map::QueryResult result;
      result.ok = true;
      result.distance = .38 - p.y();
      result.gradient = -Eigen::Vector3d::UnitY();
      return result;
    }
  };
  auto cfg = riskConfig();
  cfg.magnitudeBounds[0] = .35;
  cfg.penaltyWeights << 50000., 1500., 1500., 100., 50.;
  cfg.rho = 100.;
  MincoOptimizer optimizer(cfg);
  optimizer.setMap(std::make_shared<Wall>());
  const std::vector<Eigen::Vector3d> path{{0., 0., 0.}, {1., 0., 0.}, {2., 0., 0.}};
  Eigen::Matrix3d head = Eigen::Matrix3d::Zero(), tail = head;
  tail.col(0) = path.back();
  const VecDf limits = Eigen::Vector2d(1.5, 1.5), nodes = Eigen::Vector3d(0., 1., 0.);
  CliffRisk cliff{{{1., -.4}}, .47, 15000.};
  using Peer = MincoOptimizerTestPeer;
  ASSERT_TRUE(Peer::setup(optimizer, path, head, tail, limits, nullptr));
  auto & vars = Peer::vars(optimizer);
  vars.cliff_risk = &cliff;
  vars.node_limits = &nodes;
  vars.times << 1.1, 1.2;
  vars.points << 1., 0.;
  const auto diff = centralDifference(optimizer, Peer::pack(optimizer));
  EXPECT_LT(diff.max_scaled_error, 1.e-5);
  EXPECT_LT(diff.analytic[3], 0.);
  traj_opt::Trajectory traj;
  ASSERT_TRUE(
    std::isfinite(optimizer.optimize(path, head, tail, limits, traj, nullptr, false, &cliff, &nodes)));
  EXPECT_GT(traj.getJuncPos(1).y(), .01);
}

TEST(DynamicRisk, AllTauAnd2DIntermediatePointsMatchCentralDifference)
{
  MincoOptimizer::Config cfg = riskConfig();
  MincoOptimizer optimizer(cfg);
  const std::vector<Eigen::Vector3d> waypoints{
    {0.0, 0.0, 0.0}, {0.7, 0.25, 0.12}, {1.5, -0.18, 0.25}, {2.3, 0.10, 0.05}};
  Eigen::Matrix3d head = Eigen::Matrix3d::Zero();
  head.col(0) = waypoints.front();
  head.col(1) = Eigen::Vector3d(0.25, 0.05, 0.02);
  Eigen::Matrix3d tail = Eigen::Matrix3d::Zero();
  tail.col(0) = waypoints.back();
  tail.col(1) = Eigen::Vector3d(0.10, -0.02, 0.0);
  const VecDf local = VecDf::Constant(3, cfg.max_vel);
  ASSERT_TRUE(MincoOptimizerTestPeer::setup(optimizer, waypoints, head, tail, local, nullptr));

  VecDf times(3);
  times << 0.85, 0.95, 1.05;
  Mat3Df points(3, 2);
  points.col(0) = waypoints[1] + Eigen::Vector3d(0.06, -0.04, 0.05);
  points.col(1) = waypoints[2] + Eigen::Vector3d(-0.05, 0.07, -0.04);
  MincoOptimizerTestPeer::setTimesAndPoints(optimizer, times, points);
  const auto trajectory = MincoOptimizerTestPeer::trajectory(optimizer);

  DynamicRisk risk;
  risk.toField = rotatedTranslation();
  risk.horizon = 2.9;
  risk.weight = 0.6;
  const std::vector<double> encounter_times{0.35, 1.30, 2.30};
  const std::vector<Eigen::Vector2d> velocities{{0.50, 0.35}, {-0.40, 0.60}, {0.06, -0.03}};
  const std::vector<double> radii{0.55, 0.50, 0.50};
  for (size_t i = 0; i < encounter_times.size(); ++i) {
    const double t = encounter_times[i];
    const Eigen::Vector2d position = (risk.toField * trajectory.getPos(t)).head<2>();
    const Eigen::Vector2d centre = position + Eigen::Vector2d(0.03, -0.02) - t * velocities[i];
    risk.targets.push_back({centre, velocities[i], radii[i]});
  }
  MincoOptimizerTestPeer::setRisk(optimizer, &risk);

  double risk_cost = 0.0;
  for (double t : encounter_times) {
    risk_cost += risk.evaluate(trajectory.getPos(t), t).cost;
  }
  EXPECT_GT(risk_cost, 1e-3);
  const VecDf x = MincoOptimizerTestPeer::pack(optimizer);
  ASSERT_EQ(x.size(), 7);
  const FiniteDifference diff = centralDifference(optimizer, x);
  RecordProperty("total_variables", static_cast<int>(x.size()));
  RecordProperty("max_abs_error", diff.max_abs_error);
  RecordProperty("max_scaled_error", diff.max_scaled_error);
  EXPECT_LT(diff.max_abs_error, 1e-5);
  EXPECT_LT(diff.max_scaled_error, 1e-5);
  // Both tau entries and every xy waypoint coordinate must exercise gradients.
  for (int i = 0; i < x.size(); ++i) {
    EXPECT_GT(std::abs(diff.analytic(i)), 1e-6);
  }
}

TEST(DynamicRisk, OptimizerOutputStaysPlanarWithTiltedRiskFrame)
{
  auto cfg = riskConfig();
  MincoOptimizer optimizer(cfg);
  const std::vector<Eigen::Vector3d> waypoints{{0.0, 0.0, 0.4}, {0.7, 0.25, -0.2}, {1.5, -0.18, 0.3}};
  Eigen::Matrix3d head = Eigen::Matrix3d::Zero();
  head.col(0) = waypoints.front();
  head.col(1) = Eigen::Vector3d(0.25, 0.05, 0.1);
  Eigen::Matrix3d tail = Eigen::Matrix3d::Zero();
  tail.col(0) = waypoints.back();
  tail.col(1) = Eigen::Vector3d(0.10, -0.02, -0.1);
  const VecDf local = VecDf::Constant(2, cfg.max_vel);

  DynamicRisk risk;
  risk.toField = rotatedTranslation();
  risk.horizon = 2.5;
  risk.weight = 0.6;
  risk.targets.push_back({{0.7, 0.1}, {0.1, -0.05}, 0.5});

  traj_opt::Trajectory trajectory;
  const double cost = optimizer.optimize(waypoints, head, tail, local, trajectory, &risk);
  ASSERT_TRUE(std::isfinite(cost));
  ASSERT_GT(trajectory.size(), 0U);
  for (const auto & piece : trajectory) {
    EXPECT_NEAR(piece.getCoeffMat().row(2).norm(), 0.0, 1e-12);
  }
}

TEST(DynamicRisk, RotatedTranslatedMultiTargetMatchFiniteDifference)
{
  DynamicRisk risk;
  risk.toField = rotatedTranslation();
  risk.horizon = 2.0;
  risk.weight = 0.8;
  risk.targets.push_back({{0.3, 0.1}, {0.4, 0.2}, 0.50});
  risk.targets.push_back({{0.1, 0.4}, {0.5, -0.2}, 0.45});
  risk.targets.push_back({{5.0, -3.0}, {0.0, 0.0}, 0.40});
  risk.targets.push_back({{0.75, 0.05}, {0.04, -0.03}, 0.50});

  const Eigen::Vector3d field_position(0.5, 0.2, 0.3);
  const Eigen::Vector3d position = risk.toField.inverse() * field_position;
  const double time = 0.6;
  const RiskDerivative derivative = checkRiskDerivative(risk, position, time);
  RecordProperty("gradient_error", derivative.max_gradient_error);
  RecordProperty("time_derivative_error", derivative.time_derivative_error);
  EXPECT_GT(derivative.sample.cost, 1e-4);
  EXPECT_LT(derivative.max_gradient_error, 1e-6);
  EXPECT_LT(derivative.time_derivative_error, 1e-6);

  // Evaluating in the local field is equivalent to evaluating in the world frame.
  DynamicRisk local = risk;
  local.toField = Eigen::Isometry3d::Identity();
  const auto local_sample = local.evaluate(field_position, time);
  EXPECT_NEAR(local_sample.cost, derivative.sample.cost, 1e-12);
  EXPECT_NEAR(local_sample.timeDerivative, derivative.sample.timeDerivative, 1e-12);
  Eigen::Vector3d field_gradient = Eigen::Vector3d::Zero();
  field_gradient.head<2>() = local_sample.gradient.head<2>();
  const Eigen::Vector3d rotated = risk.toField.linear().transpose() * field_gradient;
  EXPECT_NEAR((derivative.sample.gradient - rotated).norm(), 0.0, 1e-12);

  // The total is the sum of independent targets, including inactive and low-speed ones.
  DynamicRisk::Sample summed;
  for (const auto & target : risk.targets) {
    DynamicRisk one;
    one.toField = risk.toField;
    one.horizon = risk.horizon;
    one.weight = risk.weight;
    one.targets.push_back(target);
    const auto sample = one.evaluate(position, time);
    summed.cost += sample.cost;
    summed.timeDerivative += sample.timeDerivative;
    summed.gradient += sample.gradient;
  }
  EXPECT_NEAR(summed.cost, derivative.sample.cost, 1e-12);
  EXPECT_NEAR(summed.timeDerivative, derivative.sample.timeDerivative, 1e-12);
  EXPECT_NEAR((summed.gradient - derivative.sample.gradient).norm(), 0.0, 1e-12);
}

TEST(DynamicRisk, CrossSegmentTimeTermsMatchCentralDifference)
{
  MincoOptimizer::Config cfg = riskConfig();
  MincoOptimizer optimizer(cfg);
  const std::vector<Eigen::Vector3d> waypoints{{0.0, 0.0, 0.0}, {0.6, 0.0, 0.0}, {1.4, 0.0, 0.0}};
  Eigen::Matrix3d head = Eigen::Matrix3d::Zero();
  head.col(0) = waypoints.front();
  Eigen::Matrix3d tail = Eigen::Matrix3d::Zero();
  tail.col(0) = waypoints.back();
  const VecDf local = VecDf::Constant(2, cfg.max_vel);
  ASSERT_TRUE(MincoOptimizerTestPeer::setup(optimizer, waypoints, head, tail, local, nullptr));

  VecDf times(2);
  times << 0.6, 0.8;
  Mat3Df points(3, 1);
  points.col(0) = waypoints[1];
  MincoOptimizerTestPeer::setTimesAndPoints(optimizer, times, points);
  const auto trajectory = MincoOptimizerTestPeer::trajectory(optimizer);

  DynamicRisk risk;
  risk.toField = Eigen::Isometry3d::Identity();
  risk.horizon = 2.0;
  risk.weight = 0.8;
  risk.targets.push_back({{0.98, -0.82}, {0.0, 0.9}, 0.50});
  MincoOptimizerTestPeer::setRisk(optimizer, &risk);

  double late_risk = 0.0;
  double late_time_derivative = 0.0;
  for (int i = 0; i <= 10; ++i) {
    const double t = 0.6 + 0.08 * i;
    const auto sample = risk.evaluate(trajectory.getPos(t), t);
    late_risk += sample.cost;
    late_time_derivative = std::max(late_time_derivative, std::abs(sample.timeDerivative));
  }
  EXPECT_GT(late_risk, 1e-3);
  EXPECT_GT(late_time_derivative, 1e-2);
  const auto early = risk.evaluate(trajectory.getPos(0.3), 0.3);
  EXPECT_LT(early.cost, late_risk);

  const VecDf x = MincoOptimizerTestPeer::pack(optimizer);
  ASSERT_EQ(x.size(), 4);
  const FiniteDifference diff = centralDifference(optimizer, x);
  RecordProperty("max_abs_error", diff.max_abs_error);
  RecordProperty("max_scaled_error", diff.max_scaled_error);
  RecordProperty("late_time_derivative", late_time_derivative);
  RecordProperty("tau0_gradient", diff.analytic(0));
  RecordProperty("tau1_gradient", diff.analytic(1));
  EXPECT_LT(diff.max_abs_error, 1e-5);
  EXPECT_LT(diff.max_scaled_error, 1e-5);
  EXPECT_GT(std::abs(diff.analytic(0)), 1e-3);
  EXPECT_GT(std::abs(diff.analytic(1)), 1e-3);
  EXPECT_GT(diff.analytic.tail<2>().cwiseAbs().maxCoeff(), 1e-4);
}

TEST(DynamicRisk, PredictionWindowTaperIsSmoothAndMatchesFiniteDifference)
{
  DynamicRisk risk;
  risk.toField = Eigen::Isometry3d::Identity();
  risk.horizon = 1.5;
  risk.weight = 0.8;
  risk.targets.push_back({{0.5, 0.0}, {0.4, 0.1}, 0.50});
  const Eigen::Vector3d initial(0.5, 0.0, 0.0);
  const Eigen::Vector3d position = initial + 1.2 * Eigen::Vector3d(0.4, 0.1, 0.0);

  double max_gradient_error = 0.0;
  double max_time_derivative_error = 0.0;
  for (double time : {0.8, 1.10, 1.30, 1.40}) {
    const RiskDerivative derivative = checkRiskDerivative(risk, position, time);
    EXPECT_GT(derivative.sample.cost, 0.0);
    EXPECT_LT(derivative.max_gradient_error, 1e-6);
    EXPECT_LT(derivative.time_derivative_error, 1e-6);
    max_gradient_error = std::max(max_gradient_error, derivative.max_gradient_error);
    max_time_derivative_error = std::max(max_time_derivative_error, derivative.time_derivative_error);
  }
  RecordProperty("max_gradient_error", max_gradient_error);
  RecordProperty("max_time_derivative_error", max_time_derivative_error);
  // The taper joins the constant weight at 1.15 with continuous value and slope.
  const double fade_start = risk.horizon - std::min(0.35, risk.horizon);
  const double edge_step = 1e-6;
  const auto at_start = risk.evaluate(position, fade_start);
  const auto inside_start = risk.evaluate(position, fade_start + edge_step);
  const auto before_start = risk.evaluate(position, fade_start - edge_step);
  EXPECT_NEAR(inside_start.cost - before_start.cost, 2.0 * edge_step * at_start.timeDerivative, 1e-9);
  EXPECT_NEAR(inside_start.timeDerivative, before_start.timeDerivative, 1e-4);
  // The taper reaches zero with zero slope at the horizon.
  const double before = risk.evaluate(position, risk.horizon - 1e-6).timeDerivative;
  const auto at_horizon = risk.evaluate(position, risk.horizon);
  EXPECT_DOUBLE_EQ(at_horizon.cost, 0.0);
  EXPECT_DOUBLE_EQ(at_horizon.timeDerivative, 0.0);
  EXPECT_EQ(at_horizon.gradient, Eigen::Vector3d::Zero());
  EXPECT_LT(std::abs(before), 1e-3);
  const auto beyond = risk.evaluate(position, risk.horizon + 0.1);
  EXPECT_DOUBLE_EQ(beyond.cost, 0.0);
  EXPECT_EQ(beyond.gradient, Eigen::Vector3d::Zero());
  EXPECT_GT(risk.evaluate(position, risk.horizon - 0.1).cost, 0.0);

  DynamicRisk short_horizon = risk;
  short_horizon.horizon = 0.2;
  const Eigen::Vector3d short_position = initial + 0.1 * Eigen::Vector3d(0.4, 0.1, 0.0);
  const RiskDerivative short_derivative = checkRiskDerivative(short_horizon, short_position, 0.1);
  EXPECT_GT(short_derivative.sample.cost, 0.0);
  EXPECT_LT(short_derivative.max_gradient_error, 1e-6);
  EXPECT_LT(short_derivative.time_derivative_error, 1e-6);
}

TEST(DynamicRisk, CostFunctionalTaperGradientMatchesCentralDifference)
{
  MincoOptimizer::Config cfg = riskConfig();
  MincoOptimizer optimizer(cfg);
  const std::vector<Eigen::Vector3d> waypoints{{0.0, 0.0, 0.0}, {0.7, 0.2, 0.1}, {1.3, 0.35, 0.0}};
  Eigen::Matrix3d head = Eigen::Matrix3d::Zero();
  head.col(0) = waypoints.front();
  head.col(1) = Eigen::Vector3d(0.2, 0.05, 0.0);
  Eigen::Matrix3d tail = Eigen::Matrix3d::Zero();
  tail.col(0) = waypoints.back();
  tail.col(1) = Eigen::Vector3d(0.1, 0.0, 0.0);
  const VecDf local = VecDf::Constant(2, cfg.max_vel);
  ASSERT_TRUE(MincoOptimizerTestPeer::setup(optimizer, waypoints, head, tail, local, nullptr));
  VecDf times(2);
  times << 0.62, 1.12;
  Mat3Df points(3, 1);
  points.col(0) = waypoints[1];
  MincoOptimizerTestPeer::setTimesAndPoints(optimizer, times, points);
  const auto trajectory = MincoOptimizerTestPeer::trajectory(optimizer);

  DynamicRisk risk;
  risk.toField = Eigen::Isometry3d::Identity();
  risk.horizon = 1.5;
  risk.weight = 0.8;
  const Eigen::Vector2d velocity(0.3, -0.2);
  const Eigen::Vector2d position = trajectory.getPos(1.30).head<2>();
  risk.targets.push_back({position + Eigen::Vector2d(0.02, 0.03) - 1.30 * velocity, velocity, 0.50});
  MincoOptimizerTestPeer::setRisk(optimizer, &risk);
  EXPECT_GT(risk.evaluate(trajectory.getPos(1.30), 1.30).cost, 1e-4);
  EXPECT_GT(risk.evaluate(trajectory.getPos(1.45), 1.45).cost, 1e-5);
  EXPECT_DOUBLE_EQ(risk.evaluate(trajectory.getPos(1.50), 1.50).cost, 0.0);

  const VecDf x = MincoOptimizerTestPeer::pack(optimizer);
  const FiniteDifference diff = centralDifference(optimizer, x);
  RecordProperty("max_abs_error", diff.max_abs_error);
  RecordProperty("max_scaled_error", diff.max_scaled_error);
  EXPECT_LT(diff.max_abs_error, 1e-5);
  EXPECT_LT(diff.max_scaled_error, 1e-5);
  EXPECT_GT(std::abs(diff.analytic(0)), 1e-3);
  EXPECT_GT(std::abs(diff.analytic(1)), 1e-3);
  EXPECT_GT(diff.analytic.tail<2>().cwiseAbs().maxCoeff(), 1e-4);
}

TEST(DynamicRisk, LowSpeedFootprintIsIsotropic)
{
  DynamicRisk risk;
  risk.toField = Eigen::Isometry3d::Identity();
  risk.horizon = 2.0;
  risk.weight = 1.0;
  const double time = 0.8;
  const Eigen::Vector2d centre(1.0, -0.5);
  const double radius = 0.5;
  const std::vector<Eigen::Vector2d> velocities{{0.0, 0.0}, {0.05, 0.0}, {0.0, -0.04}, {0.06, -0.02}};
  double max_cost_spread = 0.0;
  double max_gradient_spread = 0.0;
  double max_gradient_error = 0.0;
  double max_time_derivative_error = 0.0;

  for (const auto & velocity : velocities) {
    risk.targets.clear();
    risk.targets.push_back({centre, velocity, radius});
    const Eigen::Vector2d predicted = centre + time * velocity;
    const double offset = 0.25;
    double reference_cost = 0.0;
    double reference_gradient = 0.0;
    for (int i = 0; i < 6; ++i) {
      const double angle = 0.9 * i;
      const Eigen::Vector2d direction(std::cos(angle), std::sin(angle));
      const Eigen::Vector2d p = predicted + offset * direction;
      const Eigen::Vector3d position(p.x(), p.y(), 0.3);
      const auto sample = risk.evaluate(position, time);
      if (i == 0) {
        reference_cost = sample.cost;
        reference_gradient = sample.gradient.head<2>().norm();
      } else {
        max_cost_spread = std::max(max_cost_spread, std::abs(sample.cost - reference_cost));
        max_gradient_spread =
          std::max(max_gradient_spread, std::abs(sample.gradient.head<2>().norm() - reference_gradient));
        EXPECT_NEAR(sample.cost, reference_cost, 1e-12);
        EXPECT_NEAR(sample.gradient.head<2>().norm(), reference_gradient, 1e-12);
      }
      EXPECT_GT(sample.cost, 0.0);
      EXPECT_NEAR(sample.gradient.z(), 0.0, 1e-15);
      // The spatial gradient is radial (cost falls outward).
      EXPECT_LT(sample.gradient.head<2>().dot(direction), 0.0);
      EXPECT_NEAR(
        sample.gradient.head<2>().x() * direction.y() - sample.gradient.head<2>().y() * direction.x(),
        0.0,
        1e-10);
      const RiskDerivative derivative = checkRiskDerivative(risk, position, time);
      EXPECT_LT(derivative.max_gradient_error, 1e-6);
      EXPECT_LT(derivative.time_derivative_error, 1e-6);
      max_gradient_error = std::max(max_gradient_error, derivative.max_gradient_error);
      max_time_derivative_error = std::max(max_time_derivative_error, derivative.time_derivative_error);
    }
  }
  RecordProperty("max_cost_spread", max_cost_spread);
  RecordProperty("max_gradient_spread", max_gradient_spread);
  RecordProperty("max_gradient_error", max_gradient_error);
  RecordProperty("max_time_derivative_error", max_time_derivative_error);

  // Above the low-speed threshold the same footprint becomes anisotropic.
  const Eigen::Vector2d fast_velocity(0.2, 0.0);
  risk.targets.clear();
  risk.targets.push_back({centre, fast_velocity, radius});
  const Eigen::Vector3d along(centre.x() + time * fast_velocity.x() + 0.25, centre.y(), 0.0);
  const Eigen::Vector3d perpendicular(centre.x() + time * fast_velocity.x(), centre.y() + 0.25, 0.0);
  const double anisotropy =
    std::abs(risk.evaluate(along, time).cost - risk.evaluate(perpendicular, time).cost);
  RecordProperty("fast_footprint_cost_difference", anisotropy);
  EXPECT_GT(anisotropy, 1e-4);
}

TEST(DynamicRisk, EmptyTargetsEquivalentToDisabled)
{
  MincoOptimizer::Config cfg = riskConfig();
  cfg.penaltyWeights << 10.0, 5.0, 5.0, 2.0, 7.0;
  const std::vector<Eigen::Vector3d> waypoints{{0.0, 0.0, 0.0}, {0.7, 0.25, 0.12}, {1.4, 0.0, 0.0}};
  Eigen::Matrix3d head = Eigen::Matrix3d::Zero();
  head.col(0) = waypoints.front();
  head.col(1) = Eigen::Vector3d(0.3, 0.0, 0.0);
  Eigen::Matrix3d tail = Eigen::Matrix3d::Zero();
  tail.col(0) = waypoints.back();
  const VecDf local = VecDf::Constant(2, cfg.max_vel);

  MincoOptimizer disabled(cfg);
  MincoOptimizer empty(cfg);
  MincoOptimizer beyond(cfg);
  ASSERT_TRUE(MincoOptimizerTestPeer::setup(disabled, waypoints, head, tail, local, nullptr));
  ASSERT_TRUE(MincoOptimizerTestPeer::setup(empty, waypoints, head, tail, local, nullptr));
  ASSERT_TRUE(MincoOptimizerTestPeer::setup(beyond, waypoints, head, tail, local, nullptr));
  VecDf times(2);
  times << 0.5, 0.6;
  Mat3Df points(3, 1);
  points.col(0) = waypoints[1];
  MincoOptimizerTestPeer::setTimesAndPoints(disabled, times, points);
  MincoOptimizerTestPeer::setTimesAndPoints(empty, times, points);
  MincoOptimizerTestPeer::setTimesAndPoints(beyond, times, points);

  DynamicRisk empty_risk;
  empty_risk.toField = rotatedTranslation();
  empty_risk.horizon = 2.0;
  empty_risk.weight = 1.0;
  DynamicRisk beyond_risk = empty_risk;
  beyond_risk.horizon = 0.0;
  beyond_risk.targets.push_back({{0.5, 0.0}, {0.4, 0.0}, 0.5});
  MincoOptimizerTestPeer::setRisk(empty, &empty_risk);
  MincoOptimizerTestPeer::setRisk(beyond, &beyond_risk);
  EXPECT_DOUBLE_EQ(empty_risk.evaluate({0.5, 0.0, 0.0}, 0.1).cost, 0.0);
  EXPECT_DOUBLE_EQ(beyond_risk.evaluate({0.5, 0.0, 0.0}, 0.0).cost, 0.0);

  const VecDf x = MincoOptimizerTestPeer::pack(disabled);
  VecDf grad_disabled = VecDf::Zero(x.size());
  VecDf grad_empty = VecDf::Zero(x.size());
  VecDf grad_beyond = VecDf::Zero(x.size());
  const double cost_disabled = MincoOptimizerTestPeer::cost(disabled, x, grad_disabled);
  const double cost_empty = MincoOptimizerTestPeer::cost(empty, x, grad_empty);
  const double cost_beyond = MincoOptimizerTestPeer::cost(beyond, x, grad_beyond);
  const double gradient_empty_delta = (grad_empty - grad_disabled).cwiseAbs().maxCoeff();
  const double gradient_beyond_delta = (grad_beyond - grad_disabled).cwiseAbs().maxCoeff();
  RecordProperty("cost_disabled", cost_disabled);
  RecordProperty("cost_empty_delta", std::abs(cost_empty - cost_disabled));
  RecordProperty("cost_beyond_delta", std::abs(cost_beyond - cost_disabled));
  RecordProperty("gradient_empty_delta", gradient_empty_delta);
  RecordProperty("gradient_beyond_delta", gradient_beyond_delta);
  EXPECT_NEAR(cost_empty, cost_disabled, 1e-12);
  EXPECT_NEAR(cost_beyond, cost_disabled, 1e-12);
  EXPECT_LT(gradient_empty_delta, 1e-12);
  EXPECT_LT(gradient_beyond_delta, 1e-12);

  traj_opt::Trajectory disabled_traj;
  traj_opt::Trajectory empty_traj;
  const double opt_disabled = disabled.optimize(waypoints, head, tail, local, disabled_traj, nullptr);
  const double opt_empty = empty.optimize(waypoints, head, tail, local, empty_traj, &empty_risk);
  ASSERT_TRUE(std::isfinite(opt_disabled));
  EXPECT_NEAR(opt_empty, opt_disabled, 1e-12);
  EXPECT_NEAR(empty_traj.getTotalDuration(), disabled_traj.getTotalDuration(), 1e-12);
  EXPECT_LT((empty_traj.getPos(0.5) - disabled_traj.getPos(0.5)).norm(), 1e-12);
}

TEST(DynamicRisk, HardChecksRemainIndependent)
{
  TrajectorySafetyChecker checker;
  checker.configure(0.2, 0.05, rclcpp::get_logger("dynamic_risk"));
  PlanningQuery query;
  query.toField.translation().x() = 8.0;
  traj_opt::Trajectory traj;
  Eigen::MatrixXd coefficients = Eigen::MatrixXd::Zero(3, 6);
  coefficients(0, 4) = 1.0;
  traj.emplace_back(0.4, coefficients);
  GuardView view;
  view.config.radius = 0.2;
  view.config.targetRadius = 0.2;
  view.config.delay = 0.15;
  view.config.braking = 2.0;
  view.config.speed = 1.5;
  view.config.horizon = 1.5;
  view.config.visibility = 4.0;
  view.now = 1.0;
  view.snapshot.stamp = 1.0;
  DBSCANCluster::Track track{};
  track.position = {8.4, -2.0, 0.0};
  track.size = {0.3, 0.3, 0.3};
  track.hitStamp = 1.0;
  track.velocity = {0.0, 2.0};
  track.covariance.setZero();
  track.confirmed = true;
  view.snapshot.tracks.push_back(track);

  EXPECT_FALSE(checker.checkMoving(traj, query, view, 0.0, 1.2));

  DynamicRisk disabled_soft;
  disabled_soft.toField = query.toField;
  disabled_soft.horizon = 1.2;
  disabled_soft.weight = 1.0;
  EXPECT_DOUBLE_EQ(disabled_soft.evaluate({0.4, 0.0, 0.0}, 1.0).cost, 0.0);
  EXPECT_FALSE(checker.checkMoving(traj, query, view, 0.0, 1.2));

  DynamicRisk soft;
  soft.toField = query.toField;
  soft.horizon = 1.2;
  soft.weight = 1.0;
  soft.targets.push_back({{8.4, -2.0}, {0.0, 2.0}, 0.2});
  EXPECT_GT(soft.evaluate({0.4, 0.0, 0.0}, 1.0).cost, 0.0);
  EXPECT_FALSE(checker.checkMoving(traj, query, view, 0.0, 1.2));

  view.snapshot.tracks.clear();
  EXPECT_TRUE(checker.checkMoving(traj, query, view, 0.0, 1.2));
  EXPECT_GT(soft.evaluate({0.4, 0.0, 0.0}, 1.0).cost, 0.0);
}

TEST(ShiftedWarmStart, ReusesObstacleDetourAndReducesIterations)
{
  auto cfg = riskConfig();
  cfg.max_vel = 2.0;
  cfg.magnitudeBounds[1] = cfg.max_vel;
  cfg.rho = 30.0;
  cfg.penaltyWeights << 4000.0, 200.0, 200.0, 60.0, 10.0;
  const auto esdf = std::make_shared<ObstacleEsdf>();
  std::vector<Eigen::Vector3d> path{
    {0.0, 0.0, 0.0}, {1.0, 0.6, 0.0}, {2.0, 0.65, 0.0}, {3.0, 0.6, 0.0}, {4.0, 0.0, 0.0}};
  Eigen::Matrix3d head = Eigen::Matrix3d::Zero(), tail = head;
  tail.col(0) = path.back();
  vec_Vec3f cold_points;
  VecDf cold_times, local_limits;
  MincoPlannerTestPeer::allocateStoppingSeed(cfg, path, head, cold_points, cold_times, local_limits);

  MincoOptimizer cold(cfg), warm(cfg);
  cold.setMap(esdf);
  warm.setMap(esdf);
  cold.setInitPsAndTs(cold_points, cold_times);
  traj_opt::Trajectory previous, replanned;
  ASSERT_TRUE(std::isfinite(cold.optimize(path, head, tail, local_limits, previous)));

  constexpr double shift = 0.15;
  head = previous.getState(shift);
  path.front() = head.col(0);
  MincoPlannerTestPeer::allocateStoppingSeed(cfg, path, head, cold_points, cold_times, local_limits);
  auto warm_points = cold_points;
  VecDf warm_times = cold_times;
  ASSERT_TRUE(utils::applyShiftedWarmStart(previous, shift, path, warm_points, warm_times));
  EXPECT_GT(warm_points[1].y(), cold_points[1].y() + 0.1);
  EXPECT_NEAR(warm_times.sum(), previous.getTotalDuration() - shift, 0.05);

  cold.setInitPsAndTs(cold_points, cold_times);
  warm.setInitPsAndTs(warm_points, warm_times);
  const double cold_cost = cold.optimize(path, head, tail, local_limits, replanned);
  const double warm_cost = warm.optimize(path, head, tail, local_limits, replanned);
  ASSERT_TRUE(std::isfinite(cold_cost));
  ASSERT_TRUE(std::isfinite(warm_cost));
  std::cout << "SHIFTED_WARM_START cold_iterations=" << cold.lastIterationCount()
            << " warm_iterations=" << warm.lastIterationCount() << std::endl;
  EXPECT_LT(warm.lastIterationCount(), cold.lastIterationCount());
  EXPECT_LE(warm_cost, 1.01 * cold_cost);
}

TEST(ShiftedWarmStart, PreservesLookaheadExtension)
{
  const auto previous = linearTrajectory();
  const std::vector<Eigen::Vector3d> path{
    {0.5, 0.0, 0.0}, {1.0, 0.1, 0.0}, {2.0, 0.1, 0.0}, {3.0, 0.0, 0.0}, {4.0, 0.0, 0.0}};
  vec_Vec3f points(path.begin() + 1, path.end() - 1);
  VecDf times = Eigen::Vector4d(0.8, 0.9, 1.0, 1.1);
  ASSERT_TRUE(utils::applyShiftedWarmStart(previous, 0.5, path, points, times));
  EXPECT_TRUE(points[0].isApprox(previous.getPos(1.0)));
  EXPECT_TRUE(points[1].isApprox(previous.getPos(2.0)));
  EXPECT_EQ(points[2], path[3]);
  EXPECT_TRUE(times.isApprox(Eigen::Vector4d(0.5, 1.0, 1.0, 1.1)));
}

TEST(ShiftedWarmStart, KeepsColdSeedWhenDetourChangesSide)
{
  const auto previous = linearTrajectory();
  const std::vector<Eigen::Vector3d> path{
    {0.5, 0.0, 0.0}, {1.0, 0.1, 0.0}, {1.5, -1.0, 0.0}, {2.0, 0.0, 0.0}};
  const vec_Vec3f cold_points(path.begin() + 1, path.end() - 1);
  const VecDf cold_times = Eigen::Vector3d(0.8, 0.9, 1.1);
  auto points = cold_points;
  VecDf times = cold_times;
  EXPECT_FALSE(utils::applyShiftedWarmStart(previous, 0.5, path, points, times));
  EXPECT_EQ(points, cold_points);
  EXPECT_EQ(times, cold_times);
}
