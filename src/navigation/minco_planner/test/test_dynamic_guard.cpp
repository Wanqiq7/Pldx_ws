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
  crossing.hit_stamp = 10.;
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
  other.hit_stamp = 1.;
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
  far.hit_stamp = 1.;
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
