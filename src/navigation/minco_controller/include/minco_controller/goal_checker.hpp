#pragma once

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <cmath>
#include <stdexcept>

namespace minco_controller {

class NoValidControl : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class GoalChecker
{
public:
  virtual ~GoalChecker() = default;
  virtual void reset() {}
  virtual bool isGoalReached(const geometry_msgs::msg::Pose & query_pose,
    const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity) = 0;
};

struct StoppedGoalCheckerConfig
{
  double xy_goal_tolerance{0.1};
  double yaw_goal_tolerance{0.1};
  double trans_stopped_velocity{0.1};
  double rot_stopped_velocity{0.1};
  bool stateful{false};
};

class StoppedGoalChecker : public GoalChecker
{
public:
  explicit StoppedGoalChecker(StoppedGoalCheckerConfig config = {}) : config_(config) {}

  void setConfig(const StoppedGoalCheckerConfig & config)
  {
    config_ = config;
    reset();
  }

  const StoppedGoalCheckerConfig & config() const { return config_; }

  void reset() override { check_xy_ = true; }

  bool isGoalReached(const geometry_msgs::msg::Pose & query_pose,
    const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity) override
  {
    const double dx = query_pose.position.x - goal_pose.position.x;
    const double dy = query_pose.position.y - goal_pose.position.y;
    const bool xy_ok = !check_xy_ || std::hypot(dx, dy) <= config_.xy_goal_tolerance;
    if (!xy_ok) {
      return false;
    }
    if (config_.stateful) {
      check_xy_ = false;
    }

    const double query_yaw = tf2::getYaw(query_pose.orientation);
    const double goal_yaw = tf2::getYaw(goal_pose.orientation);
    const double dyaw = std::abs(std::atan2(std::sin(query_yaw - goal_yaw), std::cos(query_yaw - goal_yaw)));
    if (dyaw > config_.yaw_goal_tolerance) {
      return false;
    }

    const double trans_speed = std::hypot(velocity.linear.x, velocity.linear.y);
    const double rot_speed = std::abs(velocity.angular.z);
    return trans_speed <= config_.trans_stopped_velocity && rot_speed <= config_.rot_stopped_velocity;
  }

private:
  StoppedGoalCheckerConfig config_{};
  bool check_xy_{true};
};

}  // namespace minco_controller
