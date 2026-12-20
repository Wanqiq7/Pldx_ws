#pragma once

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ros_interfaces/msg/lio_session.hpp"
#include "ros_interfaces/srv/reset_lio_frontend.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "color_text.hpp"
#include "icp_relocalization/frame_history.hpp"
#include "icp_relocalization/global_relocalizer.hpp"
#include "icp_relocalization/localization_state_machine.hpp"
#include "icp_relocalization/point_to_plane_registration.hpp"
#include "icp_relocalization/pose_filter.hpp"
#include "icp_relocalization/scan_context.hpp"
#include "icp_relocalization/se3_math.hpp"
#include "log.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace icp_relocalization {

// Independent V2 global localization & drift-recovery backend node.
class GicpRosInterface : public rclcpp::Node
{
public:
  explicit GicpRosInterface(const rclcpp::NodeOptions & options);

private:
  enum class InitMode
  {
    GLOBAL,
    INITIAL_GUESS,
  };

  struct PendingCloud
  {
    double stamp_sec{0.0};
    std::string frame_id;
    v2::Cloud::Ptr cloud_odom;
  };

  void declareAndLoadParameters();
  void setupBackend(const std::string & target_pcd_file);
  void initializePublishersAndServices();
  void initializeResultsRecorder();

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void sessionCallback(const ros_interfaces::msg::LioSession::SharedPtr msg);

  void drainPendingCloudsLocked();
  v2::Cloud::Ptr convertOdomCloudToFilteredLocal(
    const v2::Cloud & cloud_odom, const Eigen::Matrix4d & T_odom_body) const;

  void maintenanceTimerCallback();
  void runRecoveryCycle();
  void runTrackingCycle();
  void tfFallbackTimerCallback();
  void visualizationTimerCallback();

  void publishTransformIfMonotonic(const Eigen::Matrix4d & T_map_odom, const rclcpp::Time & stamp);
  void publishLocalizedPose(
    const Eigen::Matrix4d & T_map_body, const v2::Matrix6d & covariance_local, const rclcpp::Time & stamp);
  void publishLocalizationState();
  void publishDefaultPose();

  bool triggerFrontendReset(const std::string & reason, bool force_lost);
  void sendFrontendResetTransaction(const v2::FrontendResetTransaction & tx, const std::string & reason);
  void handleFrontendResetResponse(
    rclcpp::Client<ros_interfaces::srv::ResetLioFrontend>::SharedFuture future, uint64_t tx_id);

  void handleRelocalizeService(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void handleCoordinatedResetService(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  void recordCsvRow(const std::string & stage,
    const v2::RegistrationResult & reg,
    bool accepted,
    bool localized,
    double nis,
    double nis_p,
    const Eigen::Matrix4d & map_to_odom);

  double nowSteadySeconds() const;
  double nowResetClockSeconds() const;

  // ROS interfaces
  rclcpp::CallbackGroup::SharedPtr callback_group_data_;
  rclcpp::CallbackGroup::SharedPtr callback_group_compute_;
  rclcpp::CallbackGroup::SharedPtr callback_group_tf_;
  rclcpp::CallbackGroup::SharedPtr callback_group_utility_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<ros_interfaces::msg::LioSession>::SharedPtr session_sub_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_pose_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_source_raw_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_source_cropped_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_source_aligned_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_target_raw_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_target_cropped_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr maintenance_timer_;
  rclcpp::TimerBase::SharedPtr tf_publish_timer_;
  rclcpp::TimerBase::SharedPtr visualization_timer_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr relocalize_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr relocalize_private_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_coord_srv_;
  rclcpp::Client<ros_interfaces::srv::ResetLioFrontend>::SharedPtr frontend_reset_client_;

  // Immutable map & algorithms (thread-safe after setupBackend)
  v2::PointToPlaneRegistration registration_;
  v2::ScanContextIndex scan_context_;
  std::unique_ptr<v2::GlobalRelocalizer> relocalizer_;
  v2::Cloud::Ptr target_cloud_viz_;

  // Runtime state protected by state_mtx_
  mutable std::mutex state_mtx_;
  v2::LocalizationStateMachine state_machine_;
  v2::PoseChainFilter pose_filter_;
  v2::TrustedPoseProjector trusted_projector_;
  v2::BackendResetCoordinator reset_coordinator_;
  v2::OdometryHistory odom_history_{5.0};
  v2::SyncedFrameHistory frame_history_{30};
  std::deque<PendingCloud> pending_clouds_;

  uint64_t frontend_instance_id_{0};
  uint64_t active_epoch_{0};
  double epoch_boundary_stamp_{-1.0};
  bool has_odom_{false};
  bool manual_global_recovery_{false};
  v2::OdomSample latest_odom_;
  double last_odom_wall_sec_{-1.0e9};

  double last_tracking_frame_stamp_{-1.0};
  double last_tracking_cycle_wall_{-1.0e9};
  double last_recovery_frame_stamp_{-1.0};
  double last_recovery_cycle_wall_{-1.0e9};
  std::deque<Eigen::Matrix4d> init_confirm_poses_;
  std::deque<double> recent_suspect_recovery_sec_;

  v2::RegistrationResult last_reg_result_;
  v2::InnovationAssessment last_innovation_;
  v2::Cloud::ConstPtr latest_debug_source_local_;
  Eigen::Matrix4d latest_debug_map_body_{Eigen::Matrix4d::Identity()};
  double latest_debug_stamp_sec_{0.0};

  // Single-flight guard for maintenance compute
  std::atomic_bool maintenance_running_{false};

  // TF timestamp monotonicity guard
  std::mutex tf_mtx_;
  int64_t last_tf_stamp_ns_{0};

  // Parameters
  InitMode init_mode_{InitMode::GLOBAL};
  std::string target_pcd_file_;
  std::string map_frame_{"map"};
  std::string odom_frame_{"camera_init"};
  std::string odom_topic_{"/aft_mapped_to_init"};
  std::string source_cloud_topic_{"/cloud_registered_full"};
  std::string session_topic_{"/point_lio/session"};
  std::string reset_service_name_{"/point_lio/reset"};
  bool visualization_en_{false};
  bool publish_planar_tf_{false};
  double tf_publish_frequency_{100.0};
  double maintenance_period_{0.10};
  bool enable_continuous_relocalization_{true};

  double map_filter_min_z_{-100.0};
  double map_filter_max_z_{100.0};
  bool map_filter_strip_underside_slab_{true};
  bool height_filter_enabled_{true};
  double height_filter_min_z_{-0.6};
  double height_filter_max_z_{2.6};
  bool source_crop_enabled_{true};
  double source_crop_min_x_{-12.0};
  double source_crop_max_x_{12.0};
  double source_crop_min_y_{-12.0};
  double source_crop_max_y_{12.0};
  double source_crop_min_z_{-0.6};
  double source_crop_max_z_{2.8};

  bool startup_hint_enabled_{false};
  bool startup_hint_force_until_matched_{false};
  std::vector<double> initial_pose_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  bool enable_timeout_fallback_{false};
  double timeout_seconds_{30.0};
  std::vector<double> default_pose_on_timeout_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  double start_wall_sec_{0.0};

  v2::ScanContextConfig sc_cfg_;
  v2::MapIndexConfig map_idx_cfg_;
  v2::RegistrationConfig reg_cfg_;
  v2::RelocalizationConfig reloc_cfg_;
  v2::OdometryNoiseConfig odom_noise_cfg_;
  v2::SourceWindowConfig tracking_source_cfg_;
  v2::SourceWindowConfig recovery_source_cfg_;

  double tracking_correction_period_{0.25};
  double max_translation_correction_{1.2};
  double max_rotation_correction_rad_{v2::degreesToRadians(15.0)};
  double suspicious_linear_speed_{10.0};
  double suspicious_angular_speed_{30.0};
  double max_odom_step_translation_{0.45};
  double max_odom_step_rotation_rad_{v2::degreesToRadians(20.0)};
  double severe_jump_translation_{0.60};
  double severe_jump_rotation_rad_{v2::degreesToRadians(25.0)};

  double innovation_rejection_probability_{0.001};
  int conflicts_before_suspect_{3};
  int model_invalid_before_suspect_{2};

  double recovery_period_{0.15};
  int suspect_failures_before_lost_{2};
  int init_confirm_windows_{2};
  double init_confirm_xy_spread_{0.15};
  double init_confirm_yaw_spread_{0.05};

  bool reset_enabled_{true};
  bool reset_on_severe_odom_jump_{true};
  double reset_response_timeout_{3.0};
  double reset_min_gap_{2.5};
  double reset_pre_brake_delay_{0.45};

  std::optional<v2::FrontendResetTransaction> deferred_reset_tx_;
  std::string deferred_reset_reason_;
  double deferred_reset_ready_sec_{0.0};

  bool results_recording_enabled_{false};
  std::string results_path_{"/tmp/gicp_relocalization_results.csv"};
  std::ofstream results_stream_;
  std::mutex results_mtx_;
};

}  // namespace icp_relocalization
