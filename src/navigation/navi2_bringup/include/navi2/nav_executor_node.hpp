#ifndef NAVI2__NAV_EXECUTOR_NODE_HPP_
#define NAVI2__NAV_EXECUTOR_NODE_HPP_

#include "minco_controller/goal_checker.hpp"
#include "minco_controller/minco_mpc_controller.hpp"
#include "minco_core/minco_planner.hpp"
#include "minco_core/static_prior_costmap.hpp"
#include "navi2/progress_checker.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros_interfaces/action/follow_waypoints.hpp"
#include "ros_interfaces/action/navigate_through_poses.hpp"
#include "ros_interfaces/action/navigate_to_pose.hpp"
#include "ros_interfaces/msg/missed_waypoint.hpp"
#include "ros_interfaces/msg/speed_limit.hpp"
#include "ros_interfaces/srv/load_map.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace navi2 {

// Standalone navigation executor managing prior map, MINCO planning, MPC control,
// and native ROS 2 navigation actions/services without Nav2 dependencies.
class NavExecutorNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using NavigateToPose = ros_interfaces::action::NavigateToPose;
  using NavigateThroughPoses = ros_interfaces::action::NavigateThroughPoses;
  using FollowWaypoints = ros_interfaces::action::FollowWaypoints;
  using GoalHandleToPose = rclcpp_action::ServerGoalHandle<NavigateToPose>;
  using GoalHandleThroughPoses = rclcpp_action::ServerGoalHandle<NavigateThroughPoses>;
  using GoalHandleFollowWaypoints = rclcpp_action::ServerGoalHandle<FollowWaypoints>;

  explicit NavExecutorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~NavExecutorNode() override;

  bool autostartEnabled() const { return autostart_; }

protected:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  enum class TaskType
  {
    NONE,
    NAVIGATE_TO_POSE,
    NAVIGATE_THROUGH_POSES,
    FOLLOW_WAYPOINTS,
    TOPIC_GOAL,
  };

  struct ActiveTask
  {
    TaskType type{TaskType::NONE};
    std::vector<geometry_msgs::msg::PoseStamped> waypoints;
    size_t current_index{0u};
    rclcpp::Time start_time{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_feedback_time{0, 0, RCL_ROS_TIME};
    std::shared_ptr<GoalHandleToPose> to_pose_handle;
    std::shared_ptr<GoalHandleThroughPoses> through_poses_handle;
    std::shared_ptr<GoalHandleFollowWaypoints> follow_waypoints_handle;
    std::vector<ros_interfaces::msg::MissedWaypoint> missed_waypoints;
    bool cancel_requested{false};
  };

  bool loadPriorMap(const std::string & yaml_path);
  void publishPriorMaps();
  void handleLoadMap(const std::shared_ptr<ros_interfaces::srv::LoadMap::Request> request,
    std::shared_ptr<ros_interfaces::srv::LoadMap::Response> response);

  void onGoalPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void onGoalUpdate(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void onSpeedLimit(const ros_interfaces::msg::SpeedLimit::SharedPtr msg);
  void onLocalizationState(const std_msgs::msg::String::SharedPtr msg);
  bool isLocalizationUnsafeLocked() const;

  rclcpp_action::GoalResponse handleToPoseGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const NavigateToPose::Goal> goal);
  rclcpp_action::CancelResponse handleToPoseCancel(std::shared_ptr<GoalHandleToPose> goal_handle);
  void handleToPoseAccepted(std::shared_ptr<GoalHandleToPose> goal_handle);

  rclcpp_action::GoalResponse handleThroughPosesGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const NavigateThroughPoses::Goal> goal);
  rclcpp_action::CancelResponse handleThroughPosesCancel(
    std::shared_ptr<GoalHandleThroughPoses> goal_handle);
  void handleThroughPosesAccepted(std::shared_ptr<GoalHandleThroughPoses> goal_handle);

  rclcpp_action::GoalResponse handleFollowWaypointsGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const FollowWaypoints::Goal> goal);
  rclcpp_action::CancelResponse handleFollowWaypointsCancel(
    std::shared_ptr<GoalHandleFollowWaypoints> goal_handle);
  void handleFollowWaypointsAccepted(std::shared_ptr<GoalHandleFollowWaypoints> goal_handle);

  void controlLoopTick();
  bool lookupRobotPose(geometry_msgs::msg::PoseStamped & pose_out) const;
  bool normalizePoseToGlobalFrame(
    const geometry_msgs::msg::PoseStamped & in, geometry_msgs::msg::PoseStamped & out) const;
  void submitWaypointToPlannerAndControllerLocked(
    const geometry_msgs::msg::PoseStamped & target_pose, bool reset_controller);
  void preemptExistingTaskLocked();
  void finishTaskLocked(bool succeeded, bool canceled, uint16_t error_code, const std::string & reason);
  void stopMotionLocked();
  void publishFeedbackLocked(
    const geometry_msgs::msg::PoseStamped & robot_pose, const geometry_msgs::msg::PoseStamped & final_goal);
  double computeInscribedRadiusFromParams();

  // Parameters
  bool autostart_{true};
  std::string global_frame_{"map"};
  std::string odom_frame_{"camera_init"};
  std::string robot_base_frame_{"base_link_fake"};
  double controller_frequency_{100.0};
  double waypoint_pass_radius_{0.50};
  double transform_tolerance_{0.2};
  bool publish_cmd_vel_nav_{true};
  std::string goal_pose_topic_{"/goal_pose"};
  std::string goal_update_topic_{"goal_update"};
  std::string speed_limit_topic_{"/speed_limit"};
  bool localization_guard_enabled_{true};
  std::string localization_state_topic_{"/gicp_relocalization_node/localization_state"};
  double localization_resume_delay_sec_{0.4};
  std::string planner_prefix_{"planner"};
  std::string controller_prefix_{"controller"};

  std::string prior_map_yaml_{};
  double prior_map_robot_radius_{0.20};
  double prior_map_inflation_radius_{0.80};
  double prior_map_cost_scaling_factor_{6.0};
  bool prior_map_track_unknown_{true};

  // Core modules
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<minco_planner::StaticPriorCostmap> static_costmap_;
  std::unique_ptr<minco_planner::MincoPlanner> planner_;
  std::unique_ptr<minco_controller::MincoMpcController> controller_;
  minco_controller::StoppedGoalChecker goal_checker_;
  PositionProgressChecker progress_checker_;

  // ROS interfaces
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr inflated_map_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_nav_pub_;
  rclcpp::Service<ros_interfaces::srv::LoadMap>::SharedPtr load_map_srv_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_update_sub_;
  rclcpp::Subscription<ros_interfaces::msg::SpeedLimit>::SharedPtr speed_limit_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr localization_state_sub_;

  rclcpp_action::Server<NavigateToPose>::SharedPtr to_pose_server_;
  rclcpp_action::Server<NavigateThroughPoses>::SharedPtr through_poses_server_;
  rclcpp_action::Server<FollowWaypoints>::SharedPtr follow_waypoints_server_;

  rclcpp::CallbackGroup::SharedPtr control_cb_group_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  // Runtime state
  std::atomic_bool active_{false};
  std::mutex task_mutex_;
  std::optional<ActiveTask> active_task_;
  bool has_localization_state_{false};
  bool localization_pose_trusted_{true};
  bool localization_reset_pending_{false};
  uint64_t localization_epoch_{0u};
  std::string localization_status_{"UNKNOWN"};
  bool localization_paused_{false};
  bool localization_resume_pending_{false};
  rclcpp::Time localization_trusted_since_{0, 0, RCL_ROS_TIME};
};

}  // namespace navi2

#endif  // NAVI2__NAV_EXECUTOR_NODE_HPP_
