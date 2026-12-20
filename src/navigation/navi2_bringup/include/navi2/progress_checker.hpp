#ifndef NAVI2__PROGRESS_CHECKER_HPP_
#define NAVI2__PROGRESS_CHECKER_HPP_

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/time.hpp"

#include <cmath>
#include <memory>

namespace navi2 {

struct ProgressCheckerConfig
{
  double required_movement_radius{0.1};
  double movement_time_allowance{1000.0};
};

// Position-only progress checker matching the repository's navigation contract:
// rotation alone must not reset the movement progress baseline.
class PositionProgressChecker
{
public:
  explicit PositionProgressChecker(
    rclcpp::Clock::SharedPtr clock = nullptr, ProgressCheckerConfig config = {})
  : clock_(std::move(clock)), config_(config)
  {
  }

  void configure(rclcpp::Clock::SharedPtr clock, ProgressCheckerConfig config)
  {
    clock_ = std::move(clock);
    config_ = config;
    reset();
  }

  const ProgressCheckerConfig & config() const { return config_; }

  void reset()
  {
    baseline_set_ = false;
  }

  bool check(const geometry_msgs::msg::PoseStamped & current_pose)
  {
    if (!clock_) {
      return true;
    }
    const rclcpp::Time now = clock_->now();
    if (!baseline_set_) {
      baseline_pose_ = current_pose;
      baseline_time_ = now;
      baseline_set_ = true;
      return true;
    }

    const double dx = current_pose.pose.position.x - baseline_pose_.pose.position.x;
    const double dy = current_pose.pose.position.y - baseline_pose_.pose.position.y;
    if (std::hypot(dx, dy) > config_.required_movement_radius) {
      baseline_pose_ = current_pose;
      baseline_time_ = now;
      return true;
    }

    return (now - baseline_time_).seconds() <= config_.movement_time_allowance;
  }

private:
  rclcpp::Clock::SharedPtr clock_;
  ProgressCheckerConfig config_{};
  bool baseline_set_{false};
  geometry_msgs::msg::PoseStamped baseline_pose_{};
  rclcpp::Time baseline_time_{0, 0, RCL_ROS_TIME};
};

}  // namespace navi2

#endif  // NAVI2__PROGRESS_CHECKER_HPP_
