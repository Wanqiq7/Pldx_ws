#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/bool.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

#include "ros_interfaces/dynamic_execution.hpp"
#include "ros_interfaces/msg/behavior.hpp"
#include "ros_interfaces/msg/mpc_position_command.hpp"

#include "log.hpp"
#include "minco_controller/goal_checker.hpp"
#include "minco_controller/mpc_solver.hpp"
#include "minco_controller/performance/mpc_performance_monitor.hpp"

namespace minco_controller {

class MincoMpcController
{
public:
  // === Constructor & Lifecycle ===
  MincoMpcController() = default;
  ~MincoMpcController();

  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::string global_frame = "camera_init",
    std::string base_frame = "base_link_fake");

  void cleanup();
  void activate();
  void deactivate();

  // === Core Control Interfaces ===
  geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    GoalChecker * goal_checker);

  void applyGravityCompensation(const nav_msgs::msg::Odometry::SharedPtr & odom, double & vx, double & vy);

  void setPlan(const nav_msgs::msg::Path & path);

  void setSpeedLimit(const double & speed_limit, const bool & percentage);
  bool cancel();
  void reset();
  void stopForMissingState();
  bool getLatestOdom(nav_msgs::msg::Odometry & out) const;

private:
  friend class MincoMpcControllerTestPeer;
  struct OdomSample
  {
    nav_msgs::msg::Odometry::SharedPtr message;
    std::chrono::steady_clock::time_point received;
    uint64_t fallback_epoch{0};
  };
  OdomSample selectOdomLocked(const rclcpp::Time & now, bool simulated) const;
  bool inputsFreshLocked(const rclcpp::Time & now, bool simulated, const OdomSample & odom) const;
  bool goalInPoseFrame(const geometry_msgs::msg::PoseStamped & goal,
    const std::string & pose_frame,
    geometry_msgs::msg::PoseStamped & out) const;
  // === Callbacks ===
  void onOptPath(const ros_interfaces::msg::MpcPositionCommand::SharedPtr msg);
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
  void onBehavior(const ros_interfaces::msg::Behavior::SharedPtr msg);
  void publishZeroCommand();
  void writeZeroTwist();
  void applyTunnelCommandPolicy(geometry_msgs::msg::Twist & command) const;

  // === Utility & Helper Functions ===
  void configureMpcPerfLogging(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node);

  // --- Reference and Path Processing ---
  // Find the nearest point on cached trajectory and build horizon reference sequence.
  bool buildReferenceFromOptPath(const State & curr, std::vector<ReferencePoint> & out_ref) const;

  bool transformPathToOdom(const ros_interfaces::msg::MpcPositionCommand::SharedPtr & opt,
    std::vector<ros_interfaces::msg::PositionCommand> & out_cmds) const;

  // --- Motion and Frame Utilities ---
  // --- Interpolation Utilities ---
  static double normalizeYaw(double yaw);
  inline static double interpolateYaw(double yaw1, double yaw2, double alpha)
  {
    double diff = std::atan2(std::sin(yaw2 - yaw1), std::cos(yaw2 - yaw1));
    return yaw1 + diff * alpha;
  }

  inline static double interpolate(double v1, double v2, double alpha) { return v1 + (v2 - v1) * alpha; }

  inline static Eigen::Vector2d interpolate(
    const Eigen::Vector2d & v1, const Eigen::Vector2d & v2, double alpha)
  {
    return v1 + (v2 - v1) * alpha;
  }

  // --- Visualization ---
  void publishVisualization(const std::vector<State> & pred_path, const State & curr_state);

  // === ROS 2 Interfaces (Publishers, Subscribers, Timers) ===
  rclcpp::Subscription<ros_interfaces::msg::MpcPositionCommand>::SharedPtr opt_path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<ros_interfaces::msg::Behavior>::SharedPtr behavior_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr mpc_predict_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr mpc_real_path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_mpc_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr execution_pub_;
  std::shared_ptr<ros_interfaces::DynamicExecution> guard_;
  rclcpp::TimerBase::SharedPtr guardWatchdog_;
  double lastControlStamp_{0.};
  bool guardTrace_{false};
  bool execution_enabled_{false};
  bool planning_failed_{false};
  uint64_t reference_version_{0};
  // First-step QP baseline, before deadzone, speed limits and tunnel policy.
  Eigen::Vector3d last_qp_control_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d applied_control_{Eigen::Vector3d::Zero()};
  std::chrono::steady_clock::time_point reference_received_at_;
  std::chrono::steady_clock::time_point odom_received_at_;
  double reference_timeout_sec_{2.0};
  double odom_timeout_sec_{0.3};
  rclcpp::Time execution_start_;

  // === TF & Frames ===
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("MincoMpcController")};
  std::string name_;

  std::shared_ptr<tf2_ros::Buffer> tf_;

  std::string global_frame_;
  std::string base_frame_;
  std::string odom_frame_;
  std::string map_frame_;

  // === State Variables & Caches ===
  // --- Visualization Cache ---
  std::vector<geometry_msgs::msg::PoseStamped> real_path_history_;
  rclcpp::Time last_real_path_pub_time_;

  // --- Runtime Data Cache ---
  mutable std::mutex data_mtx_;
  ros_interfaces::msg::MpcPositionCommand::SharedPtr latest_opt_path_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  OdomSample previous_odom_;
  uint64_t latest_odom_epoch_{0};
  rclcpp::Clock::SharedPtr odom_clock_;
  std::shared_ptr<std::atomic<uint64_t>> odom_epoch_;
  rclcpp::JumpHandler::SharedPtr odom_jump_handler_;

  // Tunnel preparation is a decision input. Apply its command policy before
  // publishing /cmd_vel_mpc so transport nodes only convert and transmit it.
  bool tunnel_prepare_active_{false};
  bool tunnel_ready_{false};
  bool tunnel_escape_active_{false};
  double tunnel_escape_vx_{0.0};
  double tunnel_escape_vy_{0.0};

  // --- Reference Tracking State ---
  // Track reference index over time when trajectory is not updated to avoid jumping back to start.
  mutable double tracked_ref_idx_{0.0};
  mutable rclcpp::Time tracked_ref_time_;
  mutable uint32_t tracked_opt_traj_id_{0};
  mutable bool has_tracked_ref_{false};

  // --- Nav2 Plan Cache ---
  nav_msgs::msg::Path global_plan_;
  mutable std::mutex plan_mtx_;

  // === Core Modules (Pointers to FSM, Optimizers, etc.) ===
  MPCConfig mpc_config_;
  std::unique_ptr<MpcSolver> solver_;

  // === Configurations & Parameters ===
  // Dynamic speed limit from Nav2 setSpeedLimit().
  double speed_limit_{0.0};
  bool speed_limit_percentage_{false};

  // Other controller parameters.
  double fixed_wz_{0.0};
  double deadzone_speed_threshold_{0.02};
  double control_delay_compensation_{0.25};
  bool use_small_gyro_mode_{true};
  MpcPerformanceMonitor mpc_perf_monitor_;
  long long last_mpc_perf_stamp_ns_{0};

  // Low-pass filter for MPC output to prevent stick-slip oscillation on slopes.
  mutable Eigen::Vector3d prev_u_global_{0.0, 0.0, 0.0};
  double vel_smooth_alpha_{0.3};

  // P0: Integral action for unmodeled disturbances (gravity on slopes, slip).
  // Leaky integrators of along-track and cross-track position errors.
  mutable Eigen::Vector2d integral_err_{0.0, 0.0};
  double k_i_along_{1.5};  // integral gain: along-track (boost on slopes)
  double k_i_cross_{3.0};  // integral gain: cross-track (precision on curves)
  double integral_decay_{0.98};
};

}  // namespace minco_controller
