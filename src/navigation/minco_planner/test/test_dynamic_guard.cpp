#include "minco_core/components/dynamic_guard.hpp"
#include <gtest/gtest.h>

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
  EXPECT_FALSE(view.admits(1., 0.));
}

#include "minco_core/header.hpp"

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

TEST(DynamicGuard, InvalidCalibrationOrInsufficientHorizonCannotEnableMotion)
{
  GuardConfig config;
  EXPECT_THROW(config.validate(), std::invalid_argument);
  config = {.321, .36, .20, 2., 1.55, .8, 3.5};
  EXPECT_THROW(config.validate(), std::invalid_argument);
  config.horizon = 1.5;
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

TEST(DynamicGuard, LastOccludedBoxNeedsTwoIndependentClearViews)
{
  OcclusionMemory memory;
  GuardView view;
  view.config = {.32, .36, .2, 2., 1.5, 1.5, 3.5};
  view.observation.sensor.setZero();
  view.observation.range.fill(4.f);
  DBSCANCluster::Track box{};
  box.hitStamp = view.now = view.snapshot.stamp = 1.;
  box.position = {2., 0., 0.};
  box.size = {.5, .5, .35};
  box.velocity.setZero();
  box.covariance.setZero();
  view.snapshot.tracks.push_back(box);
  memory.update(view);
  view.snapshot.tracks.clear();
  view.observation.range[0] = 1.;
  for (double now : {1.6, 1.7, 2.}) {
    view.now = view.snapshot.stamp = now;
    memory.update(view);
    EXPECT_FALSE(view.clearBox({1., 0.}, {2., 0.}, 0., .5));
  }
  view.observation.range[0] = 4.;
  view.now = view.snapshot.stamp = 2.05;
  memory.update(view);
  memory.update(view);
  EXPECT_FALSE(view.clearBox({1., 0.}, {2., 0.}, 0., .5));
  view.now = view.snapshot.stamp = 2.10;
  memory.update(view);
  EXPECT_TRUE(view.clearBox({1., 0.}, {2., 0.}, 0., .5));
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
  EXPECT_TRUE(view.admits(1., 0., 1., 0.));
  EXPECT_FALSE(view.admits(1., 0., 1.07, .07));
  view.observation.range.fill(4.f);
  EXPECT_FALSE(view.admits(1., 0., 1.01, .8));
  EXPECT_FALSE(view.admits(1., 0., 1.09, .08));
}

TEST(DynamicGuard, UncalibratedSpeedsAndRealTimeCannotUseSimulationProfile)
{
  GuardConfig config{.321, .36, .20, 2., 1.5, 1.5, 3.};
  EXPECT_NO_THROW(config.validateProfile("mujoco_flat_v1", true));
  EXPECT_THROW(config.validateProfile("mujoco_flat_v1", false), std::invalid_argument);
  EXPECT_THROW(config.validateProfile("", true), std::invalid_argument);
  config.speed = 1.55;
  EXPECT_THROW(config.validateProfile("mujoco_flat_v1", true), std::invalid_argument);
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
  ASSERT_NO_THROW(view.config.validateProfile("mujoco_flat_v1", true));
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
