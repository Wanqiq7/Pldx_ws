#include "minco_core/components/dynamic_guard.hpp"
#include <gtest/gtest.h>
#include <rog_map/query_adapter.hpp>

using namespace minco_planner;
TEST(DynamicGuard, DetectsBetweenSamplesAndAllowsCrossingAtAnotherTime)
{
  GuardView view;
  view.config = {.32, .25, .15, 2., 1.5, 1.5, 4.};
  view.now = 10.;
  view.snapshot.stamp = 10.;
  view.position.setZero();
  view.velocity = {1., 0.};
  view.observation.sensor.setZero();
  view.observation.range.fill(4.f);
  DBSCANCluster::Track crossing{};
  crossing.hitStamp = 10.;
  crossing.position = {.5, -1., 0.};
  crossing.velocity = {0, 2.};
  crossing.size = {.35, .35, .35};
  crossing.confirmed = true;
  crossing.covariance.setZero();
  view.snapshot.tracks.push_back(crossing);
  EXPECT_FALSE(view.clearBox({0., 0.}, {1., 0.}, 0, 1));
  EXPECT_TRUE(view.clearBox({0., 0.}, {1., 0.}, 1.1, 1.4));
  EXPECT_FALSE(view.admits(1., 0.));
  view.snapshot.tracks.clear();
  EXPECT_TRUE(view.admits(1., 0.));
  view.observation.range.fill(.5f);
  // Range bins alone are not an occupancy veto; tracked targets and the live
  // map provide the safety decision.
  EXPECT_TRUE(view.admits(1., 0.));
}

#include "minco_core/header.hpp"

TEST(DynamicGuard, AllowsOnlySeparatingMotionInSoftBand)
{
  GuardView view;
  view.config = {.321, .25, .15, 2., 1.5, 1.5, 4.};
  view.now = view.snapshot.stamp = 1.;
  view.position = {.58, 0.};
  view.velocity.setZero();
  DBSCANCluster::Track target{};
  target.hitStamp = 1.;
  target.position.setZero();
  target.velocity.setZero();
  target.size = {.35, .35, .35};
  view.snapshot.tracks.push_back(target);

  EXPECT_TRUE(view.admits(.3, 0.));
  EXPECT_FALSE(view.admits(0., 0.));
  EXPECT_FALSE(view.admits(-.3, 0.));

  TrajectorySafetyChecker checker;
  checker.configure(.321, .05, rclcpp::get_logger("dynamic"));
  const PlanningQuery query;
  auto line = [](double x, double vx) {
    traj_opt::Trajectory trajectory;
    Eigen::MatrixXd coefficients = Eigen::MatrixXd::Zero(3, 6);
    coefficients(0, 4) = vx;
    coefficients(0, 5) = x;
    trajectory.emplace_back(.5, coefficients);
    return trajectory;
  };
  EXPECT_TRUE(checker.checkMoving(line(.58, .3), query, view, 0., .4));
  EXPECT_FALSE(checker.checkMoving(line(.58, -.3), query, view, 0., .4));

  view.position.x() = .56;
  EXPECT_FALSE(view.admits(.3, 0.));
  EXPECT_FALSE(checker.checkMoving(line(.56, .3), query, view, 0., .4));
}

TEST(DynamicGuard, LateralEscapeRequiresOutwardMotionAndHardClearance)
{
  GuardView view;
  view.config = {.321, .36, .15, 2., 1.5, 1.5, 4.};
  DBSCANCluster::Track target{};
  target.hitStamp = view.now = 1.;
  target.position = {1., 0., 0.};
  target.velocity = {-1., 0.};
  target.size.setZero();
  target.confirmed = true;
  view.snapshot.tracks.push_back(target);

  const auto clear = [&](double from, double to) {
    const GuardView::Motion motion{{0., .4}, {0., from}, {0., to}, 0., .9, 1.};
    return view.clearBox({0., std::min(from, to)}, {0., std::max(from, to)}, .82, 1.08, nullptr, &motion);
  };
  EXPECT_TRUE(clear(.69, .71));
  EXPECT_FALSE(clear(.71, .69));
  EXPECT_FALSE(clear(.69, .69));
  EXPECT_FALSE(clear(.68, .71));
}

TEST(DynamicGuard, LimitsStaticCommandSweepToFirstTenthOfASecond)
{
  GuardView view;
  view.config = {.321, .25, .15, 2., 1.5, 1.5, 4.};
  view.now = view.snapshot.stamp = 1.;
  view.position.setZero();
  view.velocity = {1., 0.};
  auto field = std::make_shared<rog_map::MapSnapshot>();
  field->width = field->height = 41;
  field->resolution = .05;
  field->origin_x = field->origin_y = -1.025;
  field->interpolation = rog_map::InterpolationMode::BILINEAR;
  field->values.assign(41 * 41, 0);
  field->distances.resize(41 * 41);
  view.field = field;

  const auto setWall = [&](double x) {
    for (int i = 0; i < 41 * 41; ++i) {
      field->distances[i] = x - (field->origin_x + (i % 41 + .5) * field->resolution);
    }
  };
  setWall(.45);
  EXPECT_TRUE(view.admits(1., 0.));
  setWall(.39);
  EXPECT_FALSE(view.admits(1., 0.));
}

TEST(DynamicGuard, SweepsHeldEndpointInPinnedFrame)
{
  TrajectorySafetyChecker checker;
  checker.configure(.2, .05, rclcpp::get_logger("dynamic"));
  PlanningQuery q;
  q.toField.translation().x() = 8.;
  traj_opt::Trajectory traj;
  Eigen::MatrixXd c = Eigen::MatrixXd::Zero(3, 6);
  c(0, 4) = 1.;
  traj.emplace_back(.4, c);
  GuardView view;
  view.config = {.2, .2, .15, 2., 1.5, 1.5, 4.};
  view.now = view.snapshot.stamp = 1.;
  DBSCANCluster::Track other{};
  other.position = {8.4, -2., 0.};
  other.size = {.3, .3, .3};
  other.hitStamp = 1.;
  other.velocity = {0., 2.};
  other.covariance.setZero();
  other.confirmed = true;
  view.snapshot.tracks.push_back(other);
  EXPECT_TRUE(checker.checkMoving(traj, q, view, 0., .4));
  EXPECT_FALSE(checker.checkMoving(traj, q, view, 0., 1.2));
  q.toField.setIdentity();
  EXPECT_TRUE(checker.checkMoving(traj, q, view, 0., 1.2));
}

TEST(DynamicGuard, DistantTrackAtExactHorizonDoesNotBlock)
{
  TrajectorySafetyChecker checker;
  checker.configure(.2, .05, rclcpp::get_logger("dynamic"));
  PlanningQuery query;
  traj_opt::Trajectory traj;
  Eigen::MatrixXd c = Eigen::MatrixXd::Zero(3, 6);
  c(0, 4) = 1.;
  traj.emplace_back(3., c);
  GuardView view;
  view.config = {.321, .36, .20, 2., 1.55, 1.5, 3.5};
  view.now = view.snapshot.stamp = 1.;
  DBSCANCluster::Track far{};
  far.position = {2., 5., 0.};
  far.velocity.setZero();
  far.size = {.5, .5, .3};
  far.hitStamp = 1.;
  far.covariance.setZero();
  view.snapshot.tracks.push_back(far);
  EXPECT_TRUE(checker.checkMoving(traj, query, view, 0., .65));
}

TEST(DynamicGuard, RejectsNonpositiveConfiguration)
{
  GuardConfig config;
  EXPECT_THROW(config.validate(), std::invalid_argument);
  config = {.321, .36, .20, 2., 1.55, .8, 3.5};
  EXPECT_NO_THROW(config.validate());
}

TEST(DynamicGuard, StopRequiresDistinctContinuousChassisMeasurements)
{
  DynamicGuard guard({.321, .36, .20, 2., 1.55, 1.5, 3.5}, nullptr);
  guard.chassis(1., Eigen::Vector3f::Zero(), Eigen::Vector2d::Zero());
  EXPECT_FALSE(guard.continuouslyStopped(1.));
  guard.chassis(1.02, Eigen::Vector3f::Zero(), {0., .2});
  guard.chassis(1.05, Eigen::Vector3f::Zero(), Eigen::Vector2d::Zero());
  EXPECT_FALSE(guard.continuouslyStopped(1.));
  guard.chassis(1.10, Eigen::Vector3f::Zero(), Eigen::Vector2d::Zero());
  EXPECT_TRUE(guard.continuouslyStopped(1.05));
  guard.chassis(1.30, Eigen::Vector3f::Zero(), Eigen::Vector2d::Zero());
  EXPECT_FALSE(guard.continuouslyStopped(1.10));
  guard.reset();
  EXPECT_FALSE(guard.continuouslyStopped(1.25));
}

TEST(DynamicGuard, PermitCoversOdometryAgeAndRejectsDifferentProgress)
{
  GuardView view;
  view.config = {.32, .36, .2, 2., 1.5, 1.5, 3.5};
  view.now = view.snapshot.stamp = view.chassisStamp = 1.;
  view.position.setZero();
  view.velocity = {1., 0.};
  view.observation.sensor.setZero();
  view.observation.range.fill(.88f);
  DBSCANCluster::Track obstacle{};
  obstacle.hitStamp = 1.;
  obstacle.position = {1.28, 0., 0.};
  obstacle.velocity.setZero();
  obstacle.size.setZero();
  obstacle.covariance.setZero();
  view.snapshot.tracks.push_back(obstacle);
  EXPECT_TRUE(view.admits(1., 0., 1., 0.));
  EXPECT_FALSE(view.admits(1., 0., 1.07, .07));
  view.snapshot.tracks.clear();
  view.config.timeout = .3;
  EXPECT_FALSE(view.admits(1., 0., 1.01, .8));
  EXPECT_TRUE(view.admits(1., 0., 1.19, .19));
  EXPECT_FALSE(view.admits(1., 0., 1.21, .19));
}

TEST(DynamicGuard, BrakingSweepForMeasuredLateCrossingUsesFlatServoEnvelope)
{
  // Measured state just before the false stop at the intersection. A
  // premature stop here leaves the robot in the path of the crossing cart.
  GuardView view;
  view.config = {.321, .36, .20, 2.7, 1.5, 1.5, 3.};
  view.config.enforce = true;
  view.now = 4.07;
  view.chassisStamp = 4.06;
  view.snapshot.stamp = 4.05;
  view.position = {2.014, .025};
  view.velocity = {1.24, 0.};
  view.observation.sensor = {2.f, .025f, .26f};
  view.observation.range.fill(4.f);
  DBSCANCluster::Track box{};
  box.position = {1.971, -2.248, 0.};
  box.velocity = {.054, 1.291};
  box.size = {.5, .5, .35};
  box.covariance = Eigen::Matrix2d::Identity() * .01;
  box.firstHit = 2.05;
  box.hitStamp = 4.05;
  box.confirmed = true;
  view.snapshot.tracks.push_back(box);
  EXPECT_TRUE(view.admits(1.24, 0., 4.095, .025));
  view.snapshot.tracks[0].position.y() = -1.;
  EXPECT_FALSE(view.admits(1.24, 0., 4.095, .025));
}

TEST(DynamicGuard, ReplacingReferenceCannotInstantaneouslyStopMeasuredMotion)
{
  GuardView view;
  view.config = {.321, .36, .20, 2.7, 1.5, 1.5, 3.};
  view.config.enforce = true;
  view.chassisStamp = view.now = 4.27;
  view.snapshot.stamp = 4.20;
  view.position = {2.224, .026};
  view.velocity = {1.247, .009};
  view.observation.sensor = {2.14f, .025f, .26f};
  view.observation.range.fill(4.f);
  DBSCANCluster::Track box{};
  box.position = {2.003, -2.03, 0.};
  box.velocity = {.076, 1.307};
  box.size = {.5, .5, .35};
  box.covariance = Eigen::Matrix2d::Identity() * .01;
  box.firstHit = 2.05;
  box.hitStamp = 4.20;
  box.confirmed = true;
  view.snapshot.tracks.push_back(box);
  EXPECT_TRUE(view.admits(.10, .005, 4.28, .109));
  view.snapshot.tracks[0].position.y() = -1.;
  EXPECT_FALSE(view.admits(.10, .005, 4.28, .109));
}
