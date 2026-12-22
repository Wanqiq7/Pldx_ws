#include "gicp_ros_interface.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iomanip>
#include <iostream>
#include <limits>
#include <pcl/filters/passthrough.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sstream>

namespace icp_relocalization {
namespace {

class SingleFlightGuard
{
public:
  explicit SingleFlightGuard(std::atomic_bool & flag) : flag_(flag)
  {
    bool expected = false;
    acquired_ = flag_.compare_exchange_strong(expected, true);
  }
  ~SingleFlightGuard()
  {
    if (acquired_) {
      flag_.store(false);
    }
  }
  explicit operator bool() const noexcept { return acquired_; }

private:
  std::atomic_bool & flag_;
  bool acquired_{false};
};

double stampToSeconds(const builtin_interfaces::msg::Time & t)
{
  return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1.0e-9;
}

Eigen::Matrix4d poseMsgToMatrix(const geometry_msgs::msg::Pose & p)
{
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T(0, 3) = p.position.x;
  T(1, 3) = p.position.y;
  T(2, 3) = p.position.z;
  Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  if (q.squaredNorm() > 1.0e-12) {
    T.block<3, 3>(0, 0) = q.normalized().toRotationMatrix();
  }
  return T;
}

std::string buildFileFingerprint(const std::string & path_str)
{
  std::error_code ec;
  const std::filesystem::path p(path_str);
  const auto sz = std::filesystem::file_size(p, ec);
  const auto mt = std::filesystem::last_write_time(p, ec);
  std::ostringstream oss;
  oss << std::filesystem::weakly_canonical(p, ec).string() << "|sz=" << sz
      << "|mt=" << mt.time_since_epoch().count();
  return oss.str();
}

}  // namespace

GicpRosInterface::GicpRosInterface(const rclcpp::NodeOptions & options)
: Node("gicp_relocalization_node", options)
{
  start_wall_sec_ = nowSteadySeconds();
  declareAndLoadParameters();
  setupBackend(target_pcd_file_);
  initializePublishersAndServices();
  initializeResultsRecorder();
  publishLocalizationState();
}

double GicpRosInterface::nowSteadySeconds() const
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double GicpRosInterface::nowResetClockSeconds() const
{
  const rclcpp::Time ros_now = this->now();
  if (ros_now.nanoseconds() > 0) {
    return ros_now.seconds();
  }
  return nowSteadySeconds();
}

void GicpRosInterface::declareAndLoadParameters()
{
  const std::string mode_str = this->declare_parameter<std::string>("mode", "global");
  if (mode_str == "initial_guess") {
    init_mode_ = InitMode::INITIAL_GUESS;
  } else {
    init_mode_ = InitMode::GLOBAL;
  }

  target_pcd_file_ = this->declare_parameter<std::string>("target_pcd_file", "map.pcd");
  map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
  odom_frame_ = this->declare_parameter<std::string>("odom_frame", "camera_init");
  odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/aft_mapped_to_init");
  source_cloud_topic_ =
    this->declare_parameter<std::string>("source_cloud_topic", "/cloud_registered_full");
  session_topic_ = this->declare_parameter<std::string>("session_topic", "/point_lio/session");
  visualization_en_ = this->declare_parameter<bool>("visualization_en", false);
  publish_planar_tf_ = this->declare_parameter<bool>("publish_planar_tf", false);
  tf_publish_frequency_ = this->declare_parameter<double>("tf_publish_frequency", 100.0);
  if (!(std::isfinite(tf_publish_frequency_) && tf_publish_frequency_ > 0.0)) {
    tf_publish_frequency_ = 100.0;
  }
  maintenance_period_ = this->declare_parameter<double>("maintenance_period", 0.10);
  if (!(std::isfinite(maintenance_period_) && maintenance_period_ >= 0.02)) {
    maintenance_period_ = 0.10;
  }
  enable_continuous_relocalization_ =
    this->declare_parameter<bool>("enable_continuous_relocalization", true);

  // Backward-compatible parameter declarations (so existing YAMLs & launch overrides load cleanly)
  (void)this->declare_parameter<double>("alignment_frequency", 5.0);
  (void)this->declare_parameter<int>("accumulate_frames", 2);
  (void)this->declare_parameter<double>("gicp.score_threshold", -1.0);
  (void)this->declare_parameter<double>("gicp.normalized_score_threshold", 0.2);
  (void)this->declare_parameter<double>("gicp.min_inlier_ratio", 0.4);
  (void)this->declare_parameter<double>("gicp.min_overlap_ratio", 0.45);
  (void)this->declare_parameter<bool>("gicp.fine_alignment.enable", true);
  (void)this->declare_parameter<bool>("gicp.fine_alignment.coarse_first_window_only", true);
  (void)this->declare_parameter<double>("gicp.fine_alignment.max_correspondence_distance", 0.2);
  (void)this->declare_parameter<bool>("gicp.planar_observability.enable", false);
  (void)this->declare_parameter<double>("gicp.planar_observability.min_eigen_ratio", 0.001);
  (void)this->declare_parameter<double>("gicp.target_voxel_leaf_size", 0.10);
  (void)this->declare_parameter<double>("gicp.source_voxel_leaf_size", 0.15);
  (void)this->declare_parameter<double>("gicp.local_map_radius", 12.0);
  (void)this->declare_parameter<double>("gicp.max_correspondence_distance", 0.40);
  (void)this->declare_parameter<int>("gicp.max_iterations", 20);
  (void)this->declare_parameter<double>("gicp.transformation_epsilon", 0.01);
  (void)this->declare_parameter<double>("gicp.euclidean_fitness_epsilon", 0.01);
  (void)this->declare_parameter<int>("converged_count_threshold", 2);
  (void)this->declare_parameter<double>("convergence.max_xy_spread", 0.15);
  (void)this->declare_parameter<double>("convergence.max_yaw_spread", 0.05);
  (void)this->declare_parameter<bool>("initial_pose_guard.enable", false);
  (void)this->declare_parameter<double>("initial_pose_guard.max_translation_correction", 0.5);
  (void)this->declare_parameter<double>("initial_pose_guard.max_yaw_correction", 0.2);
  (void)this->declare_parameter<int>("max_tracking_lost_count", 3);
  (void)this->declare_parameter<double>("continuous_relocalization.max_translation_jump", 0.5);
  (void)this->declare_parameter<double>("continuous_relocalization.max_yaw_jump", 0.25);
  (void)this->declare_parameter<bool>("require_convergence_before_tf", true);
  auto declareDoubleVector = [this](const std::string & name, const std::vector<double> & default_value) {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.dynamic_typing = true;
    const rclcpp::ParameterValue val =
      this->declare_parameter(name, rclcpp::ParameterValue(default_value), desc);
    if (val.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
      return val.get<std::vector<double>>();
    }
    if (val.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
      const auto ints = val.get<std::vector<int64_t>>();
      std::vector<double> out;
      out.reserve(ints.size());
      for (const int64_t v : ints) {
        out.push_back(static_cast<double>(v));
      }
      return out;
    }
    if (val.get_type() == rclcpp::ParameterType::PARAMETER_BYTE_ARRAY) {
      // ROS 2 YAML parses empty `[]` as an empty byte_array.
      const auto bytes = val.get<std::vector<uint8_t>>();
      if (bytes.empty()) {
        return std::vector<double>{};
      }
    }
    return default_value;
  };

  (void)declareDoubleVector("multi_guess.search_rectangles", std::vector<double>{});
  (void)declareDoubleVector("multi_guess.z_candidates", std::vector<double>{0.0});
  (void)this->declare_parameter<double>("multi_guess.step_x", 2.0);
  (void)this->declare_parameter<double>("multi_guess.step_y", 2.0);
  (void)this->declare_parameter<double>("multi_guess.step_yaw", 0.785398);

  // Optional target prior-map Z filter and automatic CAD underside-slab removal
  map_filter_min_z_ = this->declare_parameter<double>("map_filter.min_z", -100.0);
  map_filter_max_z_ = this->declare_parameter<double>("map_filter.max_z", 100.0);
  map_filter_strip_underside_slab_ = this->declare_parameter<bool>("map_filter.strip_underside_slab", true);

  // Height & source crop filters (applied in gravity-leveled body frame!)
  height_filter_enabled_ = this->declare_parameter<bool>("height_filter.enable", true);
  height_filter_min_z_ = this->declare_parameter<double>("height_filter.min_z", -0.6);
  height_filter_max_z_ = this->declare_parameter<double>("height_filter.max_z", 2.8);
  source_crop_enabled_ = this->declare_parameter<bool>("source_crop.enable", true);
  source_crop_min_x_ = this->declare_parameter<double>("source_crop.min_x", -12.0);
  source_crop_max_x_ = this->declare_parameter<double>("source_crop.max_x", 12.0);
  source_crop_min_y_ = this->declare_parameter<double>("source_crop.min_y", -12.0);
  source_crop_max_y_ = this->declare_parameter<double>("source_crop.max_y", 12.0);
  source_crop_min_z_ = this->declare_parameter<double>("source_crop.min_z", -0.6);
  source_crop_max_z_ = this->declare_parameter<double>("source_crop.max_z", 2.8);

  // Startup hint & timeout fallback
  initial_pose_ = declareDoubleVector("initial_pose", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  startup_hint_enabled_ =
    this->declare_parameter<bool>("startup_hint.enabled", init_mode_ == InitMode::INITIAL_GUESS);
  startup_hint_force_until_matched_ =
    this->declare_parameter<bool>("startup_hint.force_until_matched", false);
  enable_timeout_fallback_ =
    this->declare_parameter<bool>("enable_timeout_fallback", init_mode_ == InitMode::INITIAL_GUESS);
  timeout_seconds_ = this->declare_parameter<double>("timeout_seconds", 30.0);
  default_pose_on_timeout_ = declareDoubleVector("default_pose_on_timeout", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

  // Scan Context config
  sc_cfg_.enabled = this->declare_parameter<bool>("scan_context.enabled", true);
  sc_cfg_.num_rings = this->declare_parameter<int>("scan_context.num_rings", 30);
  sc_cfg_.num_sectors = this->declare_parameter<int>("scan_context.num_sectors", 90);
  sc_cfg_.max_radius = this->declare_parameter<double>("scan_context.max_radius", 25.0);
  sc_cfg_.downsample = this->declare_parameter<double>("scan_context.downsample", 0.30);
  sc_cfg_.lidar_height = this->declare_parameter<double>("scan_context.lidar_height", 0.35);
  sc_cfg_.min_bin_points = this->declare_parameter<int>("scan_context.min_bin_points", 1);
  sc_cfg_.augment_count = this->declare_parameter<int>("scan_context.augment_count", 3);
  sc_cfg_.lateral_shift = this->declare_parameter<double>("scan_context.lateral_shift", 1.5);
  sc_cfg_.search_ratio = this->declare_parameter<double>("scan_context.search_ratio", 1.0);
  sc_cfg_.max_candidates = this->declare_parameter<int>("scan_context.max_candidates", 15);
  sc_cfg_.distance_threshold = this->declare_parameter<double>("scan_context.distance_threshold", 0.85);
  sc_cfg_.level_with_odom_roll_pitch =
    this->declare_parameter<bool>("scan_context.level_with_odom_roll_pitch", true);

  // Map index auto-build config
  map_idx_cfg_.grid_step = this->declare_parameter<double>("map_index.grid_step", 1.5);
  map_idx_cfg_.sensor_height_above_ground =
    this->declare_parameter<double>("map_index.sensor_height_above_ground", 0.35);
  const double fixed_z = this->declare_parameter<double>("map_index.fixed_sensor_z", -9999.0);
  map_idx_cfg_.fixed_sensor_z =
    (std::isfinite(fixed_z) && fixed_z > -1000.0) ? fixed_z : std::numeric_limits<double>::quiet_NaN();
  map_idx_cfg_.fov_down_deg = this->declare_parameter<double>("map_index.fov_down_deg", -10.0);
  map_idx_cfg_.fov_up_deg = this->declare_parameter<double>("map_index.fov_up_deg", 55.0);
  map_idx_cfg_.min_range = this->declare_parameter<double>("map_index.min_range", 0.4);
  map_idx_cfg_.max_range = this->declare_parameter<double>("map_index.max_range", 25.0);
  map_idx_cfg_.occlusion = this->declare_parameter<bool>("map_index.occlusion", true);
  map_idx_cfg_.scan_voxel = this->declare_parameter<double>("map_index.scan_voxel", 0.30);
  map_idx_cfg_.min_scan_points = this->declare_parameter<int>("map_index.min_scan_points", 100);
  map_idx_cfg_.max_keyframes = this->declare_parameter<int>("map_index.max_keyframes", 450);
  map_idx_cfg_.bounds = declareDoubleVector("map_index.bounds", std::vector<double>{});
  map_idx_cfg_.enable_disk_cache = this->declare_parameter<bool>("map_index.enable_disk_cache", true);
  map_idx_cfg_.cache_dir =
    this->declare_parameter<std::string>("map_index.cache_dir", "/tmp/icp_relocalization_sc_cache");

  // Point-to-Plane Registration config
  reg_cfg_.target_voxel_resolution =
    this->declare_parameter<double>("registration.target_voxel_resolution", 0.10);
  reg_cfg_.coarse_voxel_resolution =
    this->declare_parameter<double>("registration.coarse_voxel_resolution", 0.25);
  reg_cfg_.source_voxel_resolution =
    this->declare_parameter<double>("registration.source_voxel_resolution", 0.15);
  reg_cfg_.max_iterations = this->declare_parameter<int>("registration.max_iterations", 20);
  reg_cfg_.coarse_max_iterations = this->declare_parameter<int>("registration.coarse_max_iterations", 14);
  reg_cfg_.max_correspondence_distance =
    this->declare_parameter<double>("registration.max_correspondence_distance", 0.40);
  reg_cfg_.coarse_max_correspondence_distance =
    this->declare_parameter<double>("registration.coarse_max_correspondence_distance", 1.80);
  reg_cfg_.max_plane_neighbor_distance =
    this->declare_parameter<double>("registration.max_plane_neighbor_distance", 0.60);
  reg_cfg_.plane_knn = this->declare_parameter<int>("registration.plane_knn", 10);
  reg_cfg_.tracking_plane_full_weight_ratio =
    this->declare_parameter<double>("registration.tracking_plane_full_weight_ratio", 0.02);
  reg_cfg_.max_plane_eigenvalue_ratio =
    this->declare_parameter<double>("registration.max_plane_eigenvalue_ratio", 0.18);
  reg_cfg_.min_plane_middle_eigenvalue_ratio =
    this->declare_parameter<double>("registration.min_plane_middle_eigenvalue_ratio", 0.08);
  reg_cfg_.min_correspondences = this->declare_parameter<int>("registration.min_correspondences", 60);
  reg_cfg_.min_correspondence_ratio =
    this->declare_parameter<double>("registration.min_correspondence_ratio", 0.35);
  reg_cfg_.coarse_trigger_min_correspondence_ratio =
    this->declare_parameter<double>("registration.coarse_trigger_min_correspondence_ratio", 0.30);
  reg_cfg_.min_overlap_ratio = this->declare_parameter<double>("registration.min_overlap_ratio", 0.45);
  reg_cfg_.overlap_distance = this->declare_parameter<double>("registration.overlap_distance", 0.35);
  reg_cfg_.max_rmse = this->declare_parameter<double>("registration.max_rmse", 0.15);
  reg_cfg_.huber_delta = this->declare_parameter<double>("registration.huber_delta", 0.10);
  reg_cfg_.coarse_huber_delta = this->declare_parameter<double>("registration.coarse_huber_delta", 0.35);
  reg_cfg_.residual_std_floor = this->declare_parameter<double>("registration.residual_std_floor", 0.025);
  reg_cfg_.measurement_translation_std_floor =
    this->declare_parameter<double>("registration.measurement_translation_std_floor", 0.006);
  const double rot_floor_deg =
    this->declare_parameter<double>("registration.measurement_rotation_std_floor_deg", 0.03);
  reg_cfg_.measurement_rotation_std_floor_rad = v2::degreesToRadians(std::max(0.0, rot_floor_deg));
  reg_cfg_.min_coverage_sectors = this->declare_parameter<int>("registration.min_coverage_sectors", 6);
  reg_cfg_.degeneracy_condition_threshold =
    this->declare_parameter<double>("registration.degeneracy_condition_threshold", 10.0);

  // Tracking & anomaly detection config
  tracking_correction_period_ = this->declare_parameter<double>("tracking.correction_period", 0.25);
  tracking_source_cfg_.min_frames = this->declare_parameter<int>("tracking.source_min_frames", 1);
  tracking_source_cfg_.max_frames = this->declare_parameter<int>("tracking.source_max_frames", 2);
  tracking_source_cfg_.max_time_sec = this->declare_parameter<double>("tracking.source_max_time", 0.35);
  tracking_source_cfg_.max_translation_m =
    this->declare_parameter<double>("tracking.source_max_translation", 1.5);
  max_translation_correction_ = this->declare_parameter<double>("tracking.max_translation_correction", 1.2);
  max_rotation_correction_rad_ =
    v2::degreesToRadians(this->declare_parameter<double>("tracking.max_rotation_correction_deg", 15.0));
  suspicious_linear_speed_ = this->declare_parameter<double>("tracking.suspicious_linear_speed", 10.0);
  suspicious_angular_speed_ = this->declare_parameter<double>("tracking.suspicious_angular_speed", 30.0);
  max_odom_step_translation_ = this->declare_parameter<double>("tracking.max_odom_step_translation", 0.45);
  max_odom_step_rotation_rad_ =
    v2::degreesToRadians(this->declare_parameter<double>("tracking.max_odom_step_rotation_deg", 20.0));
  severe_jump_translation_ = this->declare_parameter<double>("tracking.severe_jump_translation", 0.60);
  severe_jump_rotation_rad_ =
    v2::degreesToRadians(this->declare_parameter<double>("tracking.severe_jump_rotation_deg", 25.0));

  // Innovation gating config
  innovation_rejection_probability_ =
    this->declare_parameter<double>("innovation.rejection_probability", 0.001);
  conflicts_before_suspect_ = this->declare_parameter<int>("innovation.conflicts_before_suspect", 3);
  model_invalid_before_suspect_ =
    this->declare_parameter<int>("innovation.model_invalid_before_suspect", 2);

  // Recovery & global relocalization config
  recovery_period_ = this->declare_parameter<double>("recovery.period", 0.15);
  recovery_source_cfg_.min_frames = this->declare_parameter<int>("recovery.source_min_frames", 2);
  recovery_source_cfg_.max_frames = this->declare_parameter<int>("recovery.source_max_frames", 3);
  recovery_source_cfg_.max_time_sec = this->declare_parameter<double>("recovery.source_max_time", 0.5);
  recovery_source_cfg_.max_translation_m =
    this->declare_parameter<double>("recovery.source_max_translation", 1.5);
  reloc_cfg_.suspect_search_radius = this->declare_parameter<double>("recovery.suspect_search_radius", 8.0);
  reloc_cfg_.lost_search_radius = this->declare_parameter<double>("recovery.lost_search_radius", 12.0);
  reloc_cfg_.descriptor_distance_limit =
    this->declare_parameter<double>("recovery.descriptor_distance_limit", sc_cfg_.distance_threshold);
  reloc_cfg_.max_candidates =
    this->declare_parameter<int>("recovery.max_candidates", sc_cfg_.max_candidates);
  reloc_cfg_.global_fallback_candidates =
    this->declare_parameter<int>("recovery.global_fallback_candidates", 10);
  reloc_cfg_.yaw_sweep_count = this->declare_parameter<int>("recovery.yaw_sweep_count", 6);
  reloc_cfg_.cold_start_region_bounds =
    declareDoubleVector("recovery.cold_start_region_bounds", std::vector<double>{});
  suspect_failures_before_lost_ = this->declare_parameter<int>("recovery.suspect_failures_before_lost", 2);
  init_confirm_windows_ = this->declare_parameter<int>("recovery.init_confirm_windows", 2);
  if (init_confirm_windows_ < 1) {
    init_confirm_windows_ = 1;
  }
  init_confirm_xy_spread_ = this->declare_parameter<double>("recovery.init_confirm_xy_spread", 0.15);
  init_confirm_yaw_spread_ = this->declare_parameter<double>("recovery.init_confirm_yaw_spread", 0.05);

  // Pose chain filter odometry noise
  odom_noise_cfg_.translation_variance_per_second =
    this->declare_parameter<double>("filter.translation_variance_per_second", 0.0004);
  odom_noise_cfg_.rotation_variance_per_second =
    this->declare_parameter<double>("filter.rotation_variance_per_second", 1.0e-5);
  odom_noise_cfg_.translation_variance_per_meter =
    this->declare_parameter<double>("filter.translation_variance_per_meter", 0.0005);
  odom_noise_cfg_.rotation_variance_per_radian =
    this->declare_parameter<double>("filter.rotation_variance_per_radian", 2.0e-5);
  pose_filter_.configure(odom_noise_cfg_);

  // Frontend online reset config
  reset_service_name_ = this->declare_parameter<std::string>("reset.service", "/point_lio/reset");
  reset_enabled_ = this->declare_parameter<bool>("reset.enabled", true);
  reset_on_severe_odom_jump_ = this->declare_parameter<bool>("reset.on_severe_odom_jump", true);
  reset_response_timeout_ = this->declare_parameter<double>("reset.response_timeout", 3.0);
  reset_min_gap_ = this->declare_parameter<double>("reset.min_gap", 2.5);
  reset_pre_brake_delay_ =
    std::max(0.0, this->declare_parameter<double>("reset.pre_reset_brake_delay", 0.45));

  // CSV results recorder
  results_recording_enabled_ = this->declare_parameter<bool>("results.enable", false);
  results_path_ =
    this->declare_parameter<std::string>("results.path", "/tmp/gicp_relocalization_results.csv");
  if (results_path_.empty()) {
    results_recording_enabled_ = false;
  }

  RCLCPP_INFO(get_logger(),
    "[LocBackend V2] mode=%s, map_frame=%s, odom_frame=%s, continuous=%s, reset=%s, tf_hz=%.1f, "
    "pcd=%s",
    init_mode_ == InitMode::GLOBAL ? "global" : "initial_guess",
    map_frame_.c_str(),
    odom_frame_.c_str(),
    enable_continuous_relocalization_ ? "true" : "false",
    reset_enabled_ ? "true" : "false",
    tf_publish_frequency_,
    target_pcd_file_.c_str());
}

void GicpRosInterface::setupBackend(const std::string & target_pcd_file)
{
  const auto t0 = std::chrono::steady_clock::now();
  v2::Cloud::Ptr raw_map(new v2::Cloud());
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(target_pcd_file, *raw_map) == -1) {
    RCLCPP_FATAL(get_logger(), "[LocBackend V2] Failed to read prior map PCD: %s", target_pcd_file.c_str());
    rclcpp::shutdown();
    return;
  }

  v2::Cloud::Ptr clean_map = v2::finiteCloudCopy(*raw_map);
  const double effective_min_z =
    height_filter_enabled_ ? std::max(height_filter_min_z_, map_filter_min_z_) : map_filter_min_z_;
  const double effective_max_z =
    height_filter_enabled_ ? std::min(height_filter_max_z_, map_filter_max_z_) : map_filter_max_z_;
  if (height_filter_enabled_ || map_filter_min_z_ > -99.0 || map_filter_max_z_ < 99.0) {
    v2::Cloud::Ptr z_filtered(new v2::Cloud());
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(clean_map);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(static_cast<float>(effective_min_z), static_cast<float>(effective_max_z));
    pass.filter(*z_filtered);
    clean_map = z_filtered;
  }

  v2::UndersideSlabStripResult slab_strip;
  if (map_filter_strip_underside_slab_) {
    slab_strip = v2::stripCadUndersideSlab(*clean_map);
    if (slab_strip.stripped && slab_strip.cloud) {
      clean_map = slab_strip.cloud;
      RCLCPP_INFO(get_logger(),
        "[LocBackend V2] Stripped CAD underside slab: removed %zu pts below z=%.3fm "
        "(underside=%.3fm, floor=%.3fm, xy_overlap=%.1f%%)",
        slab_strip.stripped_points,
        slab_strip.cutoff_z,
        slab_strip.underside_z,
        slab_strip.floor_z,
        slab_strip.xy_overlap * 100.0);
    }
  }

  if (!registration_.setTargetMap(*clean_map, reg_cfg_)) {
    RCLCPP_FATAL(get_logger(), "[LocBackend V2] Failed to build point-to-plane registration target");
    rclcpp::shutdown();
    return;
  }
  const auto t_reg = std::chrono::steady_clock::now();

  target_cloud_viz_ = v2::voxelizeCloud(*clean_map, std::max(0.15, reg_cfg_.target_voxel_resolution));

  std::ostringstream fp_oss;
  fp_oss << buildFileFingerprint(target_pcd_file) << "|z=[" << effective_min_z << "," << effective_max_z
         << "]";
  if (slab_strip.stripped) {
    fp_oss << "|slab_cut=" << std::fixed << std::setprecision(4) << slab_strip.cutoff_z;
  }
  const std::string fingerprint = fp_oss.str();
  if (sc_cfg_.enabled) {
    if (!scan_context_.buildFromGlobalCloud(*clean_map, fingerprint, sc_cfg_, map_idx_cfg_)) {
      RCLCPP_WARN(get_logger(), "[LocBackend V2] Scan Context index build produced 0 keyframes");
    }
  }
  const auto t_sc = std::chrono::steady_clock::now();

  relocalizer_ = std::make_unique<v2::GlobalRelocalizer>(registration_, scan_context_, reloc_cfg_);
  state_machine_.initialize(startup_hint_enabled_ ? "waiting for startup-hint or global scan-to-map"
                                                  : "waiting for initial-pose-free global localization");

  const double reg_ms = std::chrono::duration<double, std::milli>(t_reg - t0).count();
  const double sc_ms = std::chrono::duration<double, std::milli>(t_sc - t_reg).count();
  RCLCPP_INFO(get_logger(),
    "[LocBackend V2] Prior map ready: raw=%zu, fine_target=%zu (%.1f ms), sc_keyframes=%zu (%.1f ms)",
    raw_map->size(),
    registration_.fineTargetCloud() ? registration_.fineTargetCloud()->size() : 0U,
    reg_ms,
    scan_context_.size(),
    sc_ms);
}

void GicpRosInterface::initializePublishersAndServices()
{
  callback_group_data_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  callback_group_compute_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  callback_group_tf_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  callback_group_utility_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
  pub_state_ = this->create_publisher<std_msgs::msg::String>(
    "~/localization_state", rclcpp::QoS(1).reliable().transient_local());
  pub_pose_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "~/localization_pose", rclcpp::QoS(20).reliable());

  if (visualization_en_) {
    pub_source_raw_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("~/debug/source_raw", 10);
    pub_source_cropped_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>("~/debug/source_cropped", 10);
    pub_source_aligned_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>("~/debug/source_aligned", 10);
    pub_target_raw_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("~/debug/target_raw", 10);
    pub_target_cropped_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>("~/debug/target_cropped", 10);
  }

  rclcpp::SubscriptionOptions data_opts;
  data_opts.callback_group = callback_group_data_;
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(odom_topic_,
    rclcpp::SensorDataQoS().keep_last(200),
    std::bind(&GicpRosInterface::odomCallback, this, std::placeholders::_1),
    data_opts);
  lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(source_cloud_topic_,
    rclcpp::SensorDataQoS().keep_last(10),
    std::bind(&GicpRosInterface::lidarCallback, this, std::placeholders::_1),
    data_opts);
  session_sub_ = this->create_subscription<ros_interfaces::msg::LioSession>(session_topic_,
    rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&GicpRosInterface::sessionCallback, this, std::placeholders::_1),
    data_opts);

  frontend_reset_client_ = this->create_client<ros_interfaces::srv::ResetLioFrontend>(
    reset_service_name_, rclcpp::ServicesQoS(), callback_group_utility_);

  relocalize_srv_ = this->create_service<std_srvs::srv::Trigger>("/gicp_recall",
    std::bind(
      &GicpRosInterface::handleRelocalizeService, this, std::placeholders::_1, std::placeholders::_2),
    rclcpp::ServicesQoS(),
    callback_group_utility_);
  relocalize_private_srv_ = this->create_service<std_srvs::srv::Trigger>("~/relocalize",
    std::bind(
      &GicpRosInterface::handleRelocalizeService, this, std::placeholders::_1, std::placeholders::_2),
    rclcpp::ServicesQoS(),
    callback_group_utility_);
  reset_coord_srv_ = this->create_service<std_srvs::srv::Trigger>("/localization_reset",
    std::bind(
      &GicpRosInterface::handleCoordinatedResetService, this, std::placeholders::_1, std::placeholders::_2),
    rclcpp::ServicesQoS(),
    callback_group_utility_);

  maintenance_timer_ = this->create_wall_timer(std::chrono::duration<double>(maintenance_period_),
    std::bind(&GicpRosInterface::maintenanceTimerCallback, this),
    callback_group_compute_);

  tf_publish_timer_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / tf_publish_frequency_),
    std::bind(&GicpRosInterface::tfFallbackTimerCallback, this),
    callback_group_tf_);

  if (visualization_en_) {
    visualization_timer_ = this->create_wall_timer(std::chrono::milliseconds(1000),
      std::bind(&GicpRosInterface::visualizationTimerCallback, this),
      callback_group_utility_);
  }
}

void GicpRosInterface::initializeResultsRecorder()
{
  if (!results_recording_enabled_) {
    return;
  }
  const std::filesystem::path p(results_path_);
  std::error_code ec;
  if (p.has_parent_path()) {
    std::filesystem::create_directories(p.parent_path(), ec);
  }
  if (ec) {
    results_recording_enabled_ = false;
    return;
  }
  const bool write_header =
    !std::filesystem::exists(p, ec) || (!ec && std::filesystem::file_size(p, ec) == 0);
  results_stream_.open(results_path_, std::ios::out | std::ios::app);
  if (!results_stream_.is_open()) {
    results_recording_enabled_ = false;
    return;
  }
  if (write_header) {
    results_stream_
      << "ros_time,status,stage,epoch,accepted,localized,elapsed_ms,rmse,correspondences,source_points,"
         "corr_ratio,overlap_ratio,sectors,rank,nis,nis_p,tx,ty,tz,yaw\n";
    results_stream_.flush();
  }
}

void GicpRosInterface::recordCsvRow(const std::string & stage,
  const v2::RegistrationResult & reg,
  const bool accepted,
  const bool localized,
  const double nis,
  const double nis_p,
  const Eigen::Matrix4d & map_to_odom)
{
  if (!results_recording_enabled_ || !results_stream_.is_open()) {
    return;
  }
  std::lock_guard<std::mutex> lock(results_mtx_);
  results_stream_ << std::fixed << std::setprecision(6) << this->now().seconds() << ','
                  << v2::LocalizationStateMachine::statusName(state_machine_.status()) << ',' << stage
                  << ',' << active_epoch_ << ',' << (accepted ? 1 : 0) << ',' << (localized ? 1 : 0) << ','
                  << reg.elapsed_ms << ',' << reg.quality.rmse << ',' << reg.quality.correspondences << ','
                  << reg.quality.source_points << ',' << reg.quality.correspondence_ratio << ','
                  << reg.quality.overlap_ratio << ',' << reg.quality.coverage_sectors << ','
                  << reg.quality.observable_rank << ',' << nis << ',' << nis_p << ',' << map_to_odom(0, 3)
                  << ',' << map_to_odom(1, 3) << ',' << map_to_odom(2, 3) << ','
                  << v2::yawFromMatrix(map_to_odom) << '\n';
  results_stream_.flush();
}

v2::Cloud::Ptr GicpRosInterface::convertOdomCloudToFilteredLocal(
  const v2::Cloud & cloud_odom, const Eigen::Matrix4d & T_odom_body) const
{
  auto out = std::make_shared<v2::Cloud>();
  out->points.reserve(cloud_odom.points.size());

  const Eigen::Matrix4d T_body_odom = v2::poseInverse(T_odom_body);
  const Eigen::Matrix3d R_bo = T_body_odom.block<3, 3>(0, 0);
  const Eigen::Vector3d t_bo = T_body_odom.block<3, 1>(0, 3);

  // Gravity-leveled body frame: Z matches gravity-up (camera_init Z), origin at body.
  const double yaw_odom = v2::yawFromMatrix(T_odom_body);
  const Eigen::Matrix3d R_level_odom =
    Eigen::AngleAxisd(-yaw_odom, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d t_odom = T_odom_body.block<3, 1>(0, 3);

  for (const auto & p : cloud_odom.points) {
    if (!v2::pointIsFinite(p)) {
      continue;
    }
    const Eigen::Vector3d p_o(p.x, p.y, p.z);
    if (source_crop_enabled_ || height_filter_enabled_) {
      const Eigen::Vector3d p_lvl = R_level_odom * (p_o - t_odom);
      if (height_filter_enabled_ &&
          (p_lvl.z() < height_filter_min_z_ || p_lvl.z() > height_filter_max_z_)) {
        continue;
      }
      if (source_crop_enabled_ && (p_lvl.x() < source_crop_min_x_ || p_lvl.x() > source_crop_max_x_ ||
                                    p_lvl.y() < source_crop_min_y_ || p_lvl.y() > source_crop_max_y_ ||
                                    p_lvl.z() < source_crop_min_z_ || p_lvl.z() > source_crop_max_z_)) {
        continue;
      }
    }
    const Eigen::Vector3d p_b = R_bo * p_o + t_bo;
    out->points.emplace_back(
      static_cast<float>(p_b.x()), static_cast<float>(p_b.y()), static_cast<float>(p_b.z()));
  }

  out->width = static_cast<uint32_t>(out->points.size());
  out->height = 1U;
  out->is_dense = true;
  return out;
}

void GicpRosInterface::drainPendingCloudsLocked()
{
  if (odom_history_.empty()) {
    return;
  }
  const double latest_odom_t = odom_history_.latest().stamp_sec;
  while (!pending_clouds_.empty()) {
    const auto & front = pending_clouds_.front();
    if (epoch_boundary_stamp_ >= 0.0 && front.stamp_sec <= epoch_boundary_stamp_) {
      pending_clouds_.pop_front();
      continue;
    }
    // Wait briefly if odom hasn't reached the cloud timestamp yet so we get exact bracketing interpolation.
    if (front.stamp_sec > latest_odom_t + 0.002 && pending_clouds_.size() < 3U) {
      break;
    }
    const auto odom_pose = odom_history_.poseAt(front.stamp_sec, 0.05);
    if (odom_pose.has_value() && front.cloud_odom && !front.cloud_odom->empty()) {
      v2::SyncedFrame frame;
      frame.epoch = active_epoch_;
      frame.stamp_sec = front.stamp_sec;
      frame.T_odom_body = *odom_pose;
      frame.cloud_local = convertOdomCloudToFilteredLocal(*front.cloud_odom, *odom_pose);
      if (frame.cloud_local && !frame.cloud_local->empty()) {
        frame_history_.append(std::move(frame));
      }
    }
    pending_clouds_.pop_front();
  }
}

void GicpRosInterface::sessionCallback(const ros_interfaces::msg::LioSession::SharedPtr msg)
{
  bool state_changed = false;
  const double boundary_t = stampToSeconds(msg->boundary_stamp);
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (frontend_instance_id_ == 0U) {
      frontend_instance_id_ = msg->instance_id;
      active_epoch_ = msg->epoch;
      if (boundary_t > 0.0) {
        epoch_boundary_stamp_ = std::max(epoch_boundary_stamp_, boundary_t);
      }
      RCLCPP_INFO(get_logger(),
        "[LocBackend V2] Bound to Point-LIO session: instance=%llu, epoch=%llu",
        static_cast<unsigned long long>(frontend_instance_id_),
        static_cast<unsigned long long>(active_epoch_));
      return;
    }

    const bool restarted = (msg->instance_id != frontend_instance_id_);
    const bool new_epoch = restarted || (msg->epoch > active_epoch_);
    if (!new_epoch) {
      return;
    }

    RCLCPP_WARN(get_logger(),
      "[LocBackend V2] Frontend session boundary: instance %llu->%llu, epoch %llu->%llu, boundary=%.6f, "
      "reason=%s",
      static_cast<unsigned long long>(frontend_instance_id_),
      static_cast<unsigned long long>(msg->instance_id),
      static_cast<unsigned long long>(active_epoch_),
      static_cast<unsigned long long>(msg->epoch),
      boundary_t,
      msg->reason.c_str());

    frontend_instance_id_ = msg->instance_id;
    active_epoch_ = msg->epoch;
    if (boundary_t > 0.0) {
      epoch_boundary_stamp_ = std::max(epoch_boundary_stamp_, boundary_t);
    } else if (has_odom_) {
      epoch_boundary_stamp_ = std::max(epoch_boundary_stamp_, latest_odom_.stamp_sec);
    }
    odom_history_.clear();
    frame_history_.clear();
    pending_clouds_.clear();
    pose_filter_.reset();
    has_odom_ = false;
    init_confirm_poses_.clear();
    recent_suspect_recovery_sec_.clear();
    // A new frontend session supersedes any reset still waiting for brake/cooldown.
    reset_coordinator_.cancelUnsent();
    deferred_reset_tx_.reset();
    last_tracking_frame_stamp_ = -1.0;
    last_recovery_frame_stamp_ = -1.0;

    if (restarted && v2::LocalizationStateMachine::poseTrusted(state_machine_.status())) {
      state_machine_.forceLost("frontend process restarted");
    } else {
      state_machine_.onFrontendResetCompleted();
    }
    state_changed = true;
  }

  if (state_changed) {
    publishLocalizationState();
  }
}

void GicpRosInterface::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  const double stamp_sec = stampToSeconds(msg->header.stamp);
  const Eigen::Matrix4d T_odom_body = poseMsgToMatrix(msg->pose.pose);
  const Eigen::Vector3d lin_vel(
    msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.linear.z);
  const Eigen::Vector3d ang_vel(
    msg->twist.twist.angular.x, msg->twist.twist.angular.y, msg->twist.twist.angular.z);

  if (!T_odom_body.allFinite() || !std::isfinite(stamp_sec)) {
    return;
  }

  bool publish_tf = false;
  bool state_changed = false;
  bool should_trigger_reset = false;
  std::string reset_reason;
  Eigen::Matrix4d tf_map_odom = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d pose_map_body = Eigen::Matrix4d::Identity();
  v2::Matrix6d pose_cov = v2::Matrix6d::Identity() * 0.01;

  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (epoch_boundary_stamp_ >= 0.0 && stamp_sec <= epoch_boundary_stamp_) {
      return;
    }

    const v2::OdomSample sample{stamp_sec, T_odom_body, lin_vel, ang_vel};
    const auto st_now = state_machine_.status();
    const bool trusted_now = v2::LocalizationStateMachine::poseTrusted(st_now);
    const bool check_odom_anomaly =
      enable_continuous_relocalization_ && !reset_coordinator_.pending() &&
      (trusted_now || st_now == v2::LocalizationStatus::Suspect);

    // Real-time drift / jump / velocity-spike guard BEFORE forwarding pose to TF!
    if (check_odom_anomaly) {
      bool anomaly = false;
      bool severe = false;
      std::ostringstream reason;
      const double pos_norm = T_odom_body.block<3, 1>(0, 3).norm();
      if (lin_vel.norm() > suspicious_linear_speed_ || ang_vel.norm() > suspicious_angular_speed_ ||
          pos_norm > 200.0) {
        anomaly = true;
        severe = reset_on_severe_odom_jump_;
        reason << "velocity/divergence spike: lin=" << lin_vel.norm() << "m/s, ang=" << ang_vel.norm()
               << "rad/s, |p|=" << pos_norm << "m";
      }
      if (has_odom_ && stamp_sec >= latest_odom_.stamp_sec) {
        const auto step_delta = v2::computePoseDelta(latest_odom_.T_odom_body, T_odom_body, false);
        const double dt = stamp_sec - latest_odom_.stamp_sec;
        if (dt < 0.25 && (step_delta.translation > max_odom_step_translation_ ||
                           step_delta.rotation_rad > max_odom_step_rotation_rad_)) {
          anomaly = true;
          severe = severe || (reset_on_severe_odom_jump_ &&
                              (step_delta.translation >= severe_jump_translation_ ||
                                step_delta.rotation_rad >= severe_jump_rotation_rad_));
          reason << "odom discontinuity: dtrans=" << step_delta.translation
                 << "m, drot=" << v2::radiansToDegrees(step_delta.rotation_rad) << "deg in " << dt << "s";
        }
      }

      if (anomaly) {
        if (!trusted_now && severe && reset_enabled_) {
          const auto tr = state_machine_.forceLost(reason.str());
          state_changed = tr.changed || true;
          frame_history_.beginRecoveryBoundary();
          last_recovery_frame_stamp_ = -1.0;
          last_recovery_cycle_wall_ = -1.0e9;
          RCLCPP_WARN(get_logger(),
            "[LocBackend V2] Severe anomaly in %s -> LOST (%s)",
            v2::LocalizationStateMachine::statusName(tr.previous),
            tr.reason.c_str());
          should_trigger_reset = true;
          reset_reason = tr.reason;
        } else if (trusted_now) {
          const auto tr = state_machine_.onVelocityOrJumpSpike(reason.str(), severe && reset_enabled_);
          if (tr.changed) {
            state_changed = true;
            frame_history_.beginRecoveryBoundary();
            last_recovery_frame_stamp_ = -1.0;
            last_recovery_cycle_wall_ = -1.0e9;
            RCLCPP_WARN(get_logger(),
              "[LocBackend V2] State %s -> %s (%s)",
              v2::LocalizationStateMachine::statusName(tr.previous),
              v2::LocalizationStateMachine::statusName(tr.current),
              tr.reason.c_str());
            if (tr.current == v2::LocalizationStatus::Lost && reset_enabled_) {
              should_trigger_reset = true;
              reset_reason = tr.reason;
            }
          }
        }
      }
    }

    has_odom_ = true;
    latest_odom_ = sample;
    last_odom_wall_sec_ = nowSteadySeconds();
    odom_history_.add(sample);
    drainPendingCloudsLocked();

    const bool still_trusted = v2::LocalizationStateMachine::poseTrusted(state_machine_.status());
    const Eigen::Matrix4d nominal_T_map_odom = pose_filter_.mapFromOdom();
    if (still_trusted && pose_filter_.anchored()) {
      trusted_projector_.updateIfNewer(nominal_T_map_odom * T_odom_body, stamp_sec, active_epoch_);
    }

    const auto proj = trusted_projector_.project(still_trusted, nominal_T_map_odom, T_odom_body);
    if (proj.global_pose_available && state_machine_.status() != v2::LocalizationStatus::Initializing) {
      publish_tf = true;
      tf_map_odom = proj.T_map_odom;
      pose_map_body = proj.T_map_body;
      pose_cov = pose_filter_.lastCovariance();
    }
  }

  if (publish_tf) {
    publishTransformIfMonotonic(tf_map_odom, rclcpp::Time(msg->header.stamp));
    publishLocalizedPose(pose_map_body, pose_cov, rclcpp::Time(msg->header.stamp));
  }
  if (state_changed) {
    publishLocalizationState();
  }
  if (should_trigger_reset) {
    triggerFrontendReset(reset_reason, /*force_lost=*/false);
  }
}

void GicpRosInterface::lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  const double stamp_sec = stampToSeconds(msg->header.stamp);
  if (!std::isfinite(stamp_sec)) {
    return;
  }

  auto raw = std::make_shared<v2::Cloud>();
  pcl::fromROSMsg(*msg, *raw);
  if (raw->empty()) {
    return;
  }

  std::lock_guard<std::mutex> lock(state_mtx_);
  if (epoch_boundary_stamp_ >= 0.0 && stamp_sec <= epoch_boundary_stamp_) {
    return;
  }

  PendingCloud item;
  item.stamp_sec = stamp_sec;
  item.frame_id = msg->header.frame_id;
  item.cloud_odom = std::move(raw);
  pending_clouds_.push_back(std::move(item));
  while (pending_clouds_.size() > 8U) {
    pending_clouds_.pop_front();
  }
  drainPendingCloudsLocked();
}

void GicpRosInterface::tfFallbackTimerCallback()
{
  bool should_publish = false;
  Eigen::Matrix4d tf_map_odom = Eigen::Matrix4d::Identity();
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    const double since_odom = nowSteadySeconds() - last_odom_wall_sec_;
    // When 100Hz odom is actively arriving, odomCallback publishes exact-stamped TF directly.
    // Wait >250ms (more than one 10Hz LiDAR scan period) before fallback timer stamps with
    // this->now(), so fallback never steals timestamps from regular 100Hz odom bursts.
    if (since_odom < 0.25) {
      return;
    }
    const auto st = state_machine_.status();
    if (st == v2::LocalizationStatus::Initializing) {
      return;
    }
    const bool trusted = v2::LocalizationStateMachine::poseTrusted(st);
    const Eigen::Matrix4d odom_pose = has_odom_ ? latest_odom_.T_odom_body : Eigen::Matrix4d::Identity();
    const auto proj = trusted_projector_.project(trusted, pose_filter_.mapFromOdom(), odom_pose);
    if (proj.global_pose_available) {
      should_publish = true;
      tf_map_odom = proj.T_map_odom;
    }
  }
  if (should_publish) {
    publishTransformIfMonotonic(tf_map_odom, this->now());
  }
}

void GicpRosInterface::publishTransformIfMonotonic(
  const Eigen::Matrix4d & T_map_odom, const rclcpp::Time & stamp)
{
  if (!tf_broadcaster_ || !T_map_odom.allFinite()) {
    return;
  }
  const int64_t stamp_ns = stamp.nanoseconds();
  {
    std::lock_guard<std::mutex> lock(tf_mtx_);
    if (stamp_ns <= 0 || stamp_ns <= last_tf_stamp_ns_) {
      return;
    }
    last_tf_stamp_ns_ = stamp_ns;
  }

  const Eigen::Matrix4d T_out = publish_planar_tf_ ? v2::projectPlanar(T_map_odom) : T_map_odom;
  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = stamp;
  tf_msg.header.frame_id = map_frame_;
  tf_msg.child_frame_id = odom_frame_;
  tf_msg.transform.translation.x = T_out(0, 3);
  tf_msg.transform.translation.y = T_out(1, 3);
  tf_msg.transform.translation.z = T_out(2, 3);
  const Eigen::Quaterniond q(T_out.block<3, 3>(0, 0));
  const Eigen::Quaterniond qn = q.normalized();
  tf_msg.transform.rotation.x = qn.x();
  tf_msg.transform.rotation.y = qn.y();
  tf_msg.transform.rotation.z = qn.z();
  tf_msg.transform.rotation.w = qn.w();
  tf_broadcaster_->sendTransform(tf_msg);
}

void GicpRosInterface::publishLocalizedPose(
  const Eigen::Matrix4d & T_map_body, const v2::Matrix6d & covariance_local, const rclcpp::Time & stamp)
{
  if (!pub_pose_ || pub_pose_->get_subscription_count() == 0U || !T_map_body.allFinite()) {
    return;
  }
  geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = map_frame_;
  msg.pose.pose.position.x = T_map_body(0, 3);
  msg.pose.pose.position.y = T_map_body(1, 3);
  msg.pose.pose.position.z = T_map_body(2, 3);
  const Eigen::Quaterniond q = Eigen::Quaterniond(T_map_body.block<3, 3>(0, 0)).normalized();
  msg.pose.pose.orientation.x = q.x();
  msg.pose.pose.orientation.y = q.y();
  msg.pose.pose.orientation.z = q.z();
  msg.pose.pose.orientation.w = q.w();
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      msg.pose.covariance[static_cast<std::size_t>(r * 6 + c)] = covariance_local(r, c);
    }
  }
  pub_pose_->publish(msg);
}

void GicpRosInterface::publishLocalizationState()
{
  if (!pub_state_) {
    return;
  }
  std_msgs::msg::String msg;
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    const auto snap = state_machine_.snapshot();
    std::ostringstream oss;
    oss << "status=" << v2::LocalizationStateMachine::statusName(snap.status)
        << ";pose_trusted=" << (v2::LocalizationStateMachine::poseTrusted(snap.status) ? "true" : "false")
        << ";tf_frozen=" << (v2::LocalizationStateMachine::tfFrozen(snap.status) ? "true" : "false")
        << ";epoch=" << active_epoch_ << ";generation=" << snap.generation
        << ";reset_pending=" << (reset_coordinator_.pending() ? "true" : "false")
        << ";resets_completed=" << reset_coordinator_.completedResets() << ";rmse=" << std::fixed
        << std::setprecision(4) << last_reg_result_.quality.rmse
        << ";overlap=" << last_reg_result_.quality.overlap_ratio
        << ";rank=" << last_reg_result_.quality.observable_rank << ";nis=" << last_innovation_.nis
        << ";reason=" << snap.reason;
    msg.data = oss.str();
  }
  pub_state_->publish(msg);
}

void GicpRosInterface::publishDefaultPose()
{
  const Eigen::Matrix4d default_T = v2::poseFromXyzRpy(default_pose_on_timeout_);
  Eigen::Matrix4d tf_out = default_T;
  rclcpp::Time stamp = this->now();
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    const Eigen::Matrix4d odom_T = has_odom_ ? latest_odom_.T_odom_body : Eigen::Matrix4d::Identity();
    const double t_sec = has_odom_ ? latest_odom_.stamp_sec : stamp.seconds();
    pose_filter_.anchor(default_T * odom_T, odom_T, v2::Matrix6d::Identity() * 0.05, t_sec, active_epoch_);
    trusted_projector_.commitCorrection(default_T * odom_T, t_sec, active_epoch_);
    state_machine_.onTrustedCorrection(
      "timeout fallback to default pose", v2::TrustedCorrectionSource::Relocalization);
    tf_out = pose_filter_.mapFromOdom();
  }
  publishTransformIfMonotonic(tf_out, stamp);
  publishLocalizationState();
}

void GicpRosInterface::maintenanceTimerCallback()
{
  SingleFlightGuard guard(maintenance_running_);
  if (!guard || !registration_.ready()) {
    return;
  }

  // Check if a pre-reset brake settle window has elapsed and the deferred reset should now be sent.
  std::optional<v2::FrontendResetTransaction> due_deferred_tx;
  std::string due_deferred_reason;
  bool waiting_to_send = false;
  std::optional<v2::FrontendResetTransaction> retry_tx;
  v2::LocalizationStatus current_status = v2::LocalizationStatus::Initializing;
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (deferred_reset_tx_.has_value()) {
      if (nowResetClockSeconds() >= deferred_reset_ready_sec_ &&
          reset_coordinator_.tryMarkSent(nowSteadySeconds())) {
        due_deferred_tx = deferred_reset_tx_;
        due_deferred_reason = deferred_reset_reason_;
        deferred_reset_tx_.reset();
      } else {
        waiting_to_send = true;
      }
    } else {
      retry_tx = reset_coordinator_.retryIfExpired(nowSteadySeconds(), reset_response_timeout_);
    }
    current_status = state_machine_.status();
  }
  if (waiting_to_send) {
    return;
  }
  if (due_deferred_tx.has_value()) {
    sendFrontendResetTransaction(*due_deferred_tx, due_deferred_reason);
    return;
  }
  if (retry_tx.has_value()) {
    RCLCPP_WARN(get_logger(),
      "[LocBackend V2] Frontend reset tx=%llu timed out; retrying with same idempotency key",
      static_cast<unsigned long long>(retry_tx->transaction_id));
    sendFrontendResetTransaction(*retry_tx, "idempotent_retry");
    return;
  }

  if (v2::LocalizationStateMachine::recoveryPath(current_status)) {
    runRecoveryCycle();
  } else if (enable_continuous_relocalization_) {
    runTrackingCycle();
  }
}

void GicpRosInterface::runRecoveryCycle()
{
  const double now_wall = nowSteadySeconds();
  v2::RelocalizationRequest req;
  v2::SyncedFrame capture_frame;
  uint64_t capture_epoch = 0;
  uint64_t capture_generation = 0;
  int accumulated_frames = 0;
  bool timed_out = false;

  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    const auto st = state_machine_.status();
    if (!v2::LocalizationStateMachine::recoveryPath(st) || reset_coordinator_.pending()) {
      return;
    }

    if (st == v2::LocalizationStatus::Initializing && enable_timeout_fallback_ &&
        (now_wall - start_wall_sec_) > timeout_seconds_) {
      timed_out = true;
    } else {
      if ((now_wall - last_recovery_cycle_wall_) < recovery_period_) {
        return;
      }
      if (frame_history_.empty()) {
        return;
      }
      const bool recovery_only = (st != v2::LocalizationStatus::Initializing);
      const auto acc = frame_history_.accumulate(recovery_source_cfg_, recovery_only);
      if (acc.frame_count < recovery_source_cfg_.min_frames || !acc.cloud || acc.cloud->empty()) {
        return;
      }
      capture_frame = frame_history_.latest();
      if (capture_frame.stamp_sec <= last_recovery_frame_stamp_ + 1.0e-9) {
        return;
      }

      last_recovery_cycle_wall_ = now_wall;
      last_recovery_frame_stamp_ = capture_frame.stamp_sec;
      capture_epoch = active_epoch_;
      capture_generation = state_machine_.generation();
      accumulated_frames = acc.frame_count;

      req.status = st;
      req.source_local = acc.cloud;
      req.T_odom_body = capture_frame.T_odom_body;
      req.source_information_scale = 1.0 / static_cast<double>(std::max(1, acc.frame_count));
      if (!manual_global_recovery_ && trusted_projector_.hasPose()) {
        req.last_trusted_map_body = trusted_projector_.trustedMapBodyPose();
      }
      if (st == v2::LocalizationStatus::Initializing && active_epoch_ == 0U && startup_hint_enabled_) {
        // initial_pose represents map -> camera_init; compute expected map -> body.
        const Eigen::Matrix4d T_map_init_hint = v2::poseFromXyzRpy(initial_pose_);
        req.startup_hint_map_body = T_map_init_hint * capture_frame.T_odom_body;
        req.force_startup_hint_only = startup_hint_force_until_matched_;
      }
    }
  }

  if (timed_out) {
    RCLCPP_WARN(get_logger(),
      "[LocBackend V2] Initialization timed out after %.1f s; falling back to default pose",
      timeout_seconds_);
    publishDefaultPose();
    return;
  }

  // Heavy Scan Context + parallel coarse-to-fine verification executes OUTSIDE state_mtx_.
  const v2::RelocalizationOutcome outcome = relocalizer_->run(req);

  bool publish_state = false;
  bool publish_tf = false;
  bool should_reset_frontend = false;
  std::string reset_reason;
  Eigen::Matrix4d committed_map_odom = Eigen::Matrix4d::Identity();
  rclcpp::Time committed_stamp = this->now();

  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (active_epoch_ != capture_epoch || state_machine_.generation() != capture_generation ||
        reset_coordinator_.pending()) {
      return;
    }

    last_reg_result_ = outcome.best_registration;
    latest_debug_source_local_ = req.source_local;
    latest_debug_stamp_sec_ = capture_frame.stamp_sec;

    if (outcome.success) {
      bool confirmed = true;
      if (req.status == v2::LocalizationStatus::Initializing && init_confirm_windows_ > 1) {
        init_confirm_poses_.push_back(outcome.T_map_odom);
        while (init_confirm_poses_.size() > static_cast<std::size_t>(init_confirm_windows_)) {
          init_confirm_poses_.pop_front();
        }
        if (static_cast<int>(init_confirm_poses_.size()) < init_confirm_windows_) {
          confirmed = false;
          RCLCPP_INFO(get_logger(),
            "[LocBackend V2] Cold-start match %zu/%d (source=%s, rmse=%.4f, overlap=%.3f, tried=%d)",
            init_confirm_poses_.size(),
            init_confirm_windows_,
            outcome.source_label.c_str(),
            outcome.best_registration.quality.rmse,
            outcome.best_registration.quality.overlap_ratio,
            outcome.tried_verifications);
        } else {
          double max_xy = 0.0;
          double max_yaw = 0.0;
          for (std::size_t i = 0; i < init_confirm_poses_.size(); ++i) {
            for (std::size_t j = i + 1; j < init_confirm_poses_.size(); ++j) {
              const auto d = v2::computePoseDelta(init_confirm_poses_[i], init_confirm_poses_[j], true);
              max_xy = std::max(max_xy, d.translation);
              max_yaw = std::max(max_yaw, d.rotation_rad);
            }
          }
          if (max_xy > init_confirm_xy_spread_ || max_yaw > init_confirm_yaw_spread_) {
            confirmed = false;
            RCLCPP_WARN(get_logger(),
              "[LocBackend V2] Cold-start confirmation spread too large (dxy=%.3fm, dyaw=%.3frad); sliding",
              max_xy,
              max_yaw);
            init_confirm_poses_.pop_front();
          }
        }
      }

      if (confirmed && req.status == v2::LocalizationStatus::Suspect && reset_enabled_ &&
          pose_filter_.anchored()) {
        const auto odom_shift = v2::computePoseDelta(pose_filter_.mapFromOdom(), outcome.T_map_odom, false);
        const double now_reset_t = nowResetClockSeconds();
        while (!recent_suspect_recovery_sec_.empty() &&
               (now_reset_t - recent_suspect_recovery_sec_.front()) > 10.0) {
          recent_suspect_recovery_sec_.pop_front();
        }
        const bool large_odom_shift =
          (odom_shift.translation > 0.80 || v2::radiansToDegrees(odom_shift.rotation_rad) > 10.0);
        const bool repeated_suspect_drift = (recent_suspect_recovery_sec_.size() >= 2U);
        if (large_odom_shift || repeated_suspect_drift) {
          std::ostringstream oss;
          oss << "frontend drift detected in SUSPECT (map->odom shift=" << odom_shift.translation
              << "m, " << v2::radiansToDegrees(odom_shift.rotation_rad)
              << "deg, recent_suspect_recoveries=" << recent_suspect_recovery_sec_.size() << ")";
          state_machine_.forceLost(oss.str());
          publish_state = true;
          should_reset_frontend = true;
          reset_reason = oss.str();
          confirmed = false;
          RCLCPP_WARN(get_logger(), "[LocBackend V2] Escalating SUSPECT -> LOST + reset: %s",
            reset_reason.c_str());
        } else {
          recent_suspect_recovery_sec_.push_back(now_reset_t);
        }
      }

      if (confirmed) {
        manual_global_recovery_ = false;
        init_confirm_poses_.clear();
        pose_filter_.anchor(outcome.T_map_body,
          capture_frame.T_odom_body,
          outcome.covariance_local,
          capture_frame.stamp_sec,
          capture_epoch);
        committed_map_odom = pose_filter_.mapFromOdom();
        const Eigen::Matrix4d latest_odom_T =
          has_odom_ ? latest_odom_.T_odom_body : capture_frame.T_odom_body;
        const double latest_t = has_odom_ ? latest_odom_.stamp_sec : capture_frame.stamp_sec;
        trusted_projector_.commitCorrection(committed_map_odom * latest_odom_T, latest_t, active_epoch_);
        latest_debug_map_body_ = committed_map_odom * capture_frame.T_odom_body;

        const auto tr = state_machine_.onTrustedCorrection(
          "recovered via " + outcome.source_label, v2::TrustedCorrectionSource::Relocalization);
        last_tracking_frame_stamp_ = capture_frame.stamp_sec;
        last_tracking_cycle_wall_ = now_wall;
        publish_state = true;
        publish_tf = true;
        committed_stamp =
          rclcpp::Time(static_cast<int64_t>(latest_t * 1.0e9), this->get_clock()->get_clock_type());
        if (committed_stamp.nanoseconds() <= 0) {
          committed_stamp = this->now();
        }
        RCLCPP_INFO(get_logger(),
          "[LocBackend V2] LOCALIZED -> NORMAL (prev=%s, source=%s, epoch=%llu, frames=%d, "
          "rmse=%.4fm, corr=%d/%d, overlap=%.3f, rank=%d/6, tried=%d, map->odom=[%.3f, %.3f, %.3f, "
          "yaw=%.2fdeg])",
          v2::LocalizationStateMachine::statusName(tr.previous),
          outcome.source_label.c_str(),
          static_cast<unsigned long long>(active_epoch_),
          accumulated_frames,
          outcome.best_registration.quality.rmse,
          outcome.best_registration.quality.correspondences,
          outcome.best_registration.quality.source_points,
          outcome.best_registration.quality.overlap_ratio,
          outcome.best_registration.quality.observable_rank,
          outcome.tried_verifications,
          committed_map_odom(0, 3),
          committed_map_odom(1, 3),
          committed_map_odom(2, 3),
          v2::radiansToDegrees(v2::yawFromMatrix(committed_map_odom)));
        recordCsvRow(
          outcome.source_label, outcome.best_registration, true, true, 0.0, 1.0, committed_map_odom);
      }
    } else {
      const auto tr = state_machine_.onRecoveryFailure(suspect_failures_before_lost_, "scan_context");
      publish_state = true;
      RCLCPP_WARN(get_logger(),
        "[LocBackend V2] Recovery pending: status=%s, reason=%s, tried=%d, outside_radius=%d, "
        "best_sc_dist=%.3f",
        v2::LocalizationStateMachine::statusName(tr.current),
        tr.reason.c_str(),
        outcome.tried_verifications,
        outcome.outside_radius,
        outcome.best_descriptor_distance);
      recordCsvRow("recovery_failed",
        outcome.best_registration,
        false,
        false,
        std::numeric_limits<double>::quiet_NaN(),
        0.0,
        pose_filter_.mapFromOdom());
      // An implausible global match alone is not evidence of a bad frontend.
      if (tr.current == v2::LocalizationStatus::Lost && reset_enabled_ && outcome.outside_radius == 0) {
        should_reset_frontend = true;
        reset_reason = tr.reason;
      }
    }
  }

  if (publish_tf) {
    publishTransformIfMonotonic(committed_map_odom, committed_stamp);
  }
  if (publish_state) {
    publishLocalizationState();
  }
  if (should_reset_frontend) {
    triggerFrontendReset(reset_reason, /*force_lost=*/false);
  }
}

void GicpRosInterface::runTrackingCycle()
{
  const double now_wall = nowSteadySeconds();
  v2::SyncedFrame capture_frame;
  v2::Cloud::Ptr source_cloud;
  v2::FilterPrediction prediction;
  uint64_t capture_epoch = 0;
  uint64_t capture_generation = 0;
  int accumulated_frames = 0;

  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (!v2::LocalizationStateMachine::poseTrusted(state_machine_.status()) || !pose_filter_.anchored() ||
        reset_coordinator_.pending()) {
      return;
    }
    if ((now_wall - last_tracking_cycle_wall_) < tracking_correction_period_) {
      return;
    }
    if (frame_history_.empty()) {
      return;
    }
    capture_frame = frame_history_.latest();
    if (capture_frame.stamp_sec <= last_tracking_frame_stamp_ + 1.0e-9) {
      return;
    }
    const auto acc = frame_history_.accumulate(tracking_source_cfg_, /*recovery_only=*/false);
    if (acc.frame_count < tracking_source_cfg_.min_frames || !acc.cloud || acc.cloud->empty()) {
      return;
    }

    last_tracking_cycle_wall_ = now_wall;
    last_tracking_frame_stamp_ = capture_frame.stamp_sec;
    capture_epoch = active_epoch_;
    capture_generation = state_machine_.generation();
    accumulated_frames = acc.frame_count;
    source_cloud = acc.cloud;
    prediction = pose_filter_.predict(capture_frame.T_odom_body, capture_frame.stamp_sec);
  }

  // Run fine-first adaptive coarse-to-fine registration OUTSIDE state_mtx_.
  const double info_scale = 1.0 / static_cast<double>(std::max(1, accumulated_frames));
  const v2::RegistrationResult reg = registration_.align(*source_cloud,
    prediction.T_map_body,
    info_scale,
    /*force_coarse=*/false,
    v2::PointToPlaneRegistration::Mode::Tracking);

  bool publish_state = false;
  bool publish_tf = false;
  Eigen::Matrix4d updated_map_odom = Eigen::Matrix4d::Identity();
  rclcpp::Time updated_stamp = this->now();

  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (active_epoch_ != capture_epoch || state_machine_.generation() != capture_generation ||
        !v2::LocalizationStateMachine::poseTrusted(state_machine_.status())) {
      return;
    }

    last_reg_result_ = reg;
    latest_debug_source_local_ = source_cloud;
    latest_debug_stamp_sec_ = capture_frame.stamp_sec;

    const bool degraded = state_machine_.status() == v2::LocalizationStatus::ObsDegraded;
    if (!(degraded ? reg.canRestoreTracking() : reg.modelValid())) {
      pose_filter_.propagateOnly(prediction, capture_frame.T_odom_body, capture_frame.stamp_sec);
      std::ostringstream reason;
      reason << "rmse=" << reg.quality.rmse << ", corr=" << reg.quality.correspondences << "/"
             << reg.quality.source_points << ", overlap=" << reg.quality.overlap_ratio
             << ", rank=" << reg.quality.observable_rank;
      const auto tr = state_machine_.onObservationModelInvalid(reason.str(), model_invalid_before_suspect_);
      publish_state = true;
      if (tr.current == v2::LocalizationStatus::Suspect) {
        frame_history_.beginRecoveryBoundary();
        last_recovery_frame_stamp_ = -1.0;
        last_recovery_cycle_wall_ = -1.0e9;
      }
      RCLCPP_WARN(get_logger(),
        "[LocBackend V2] Tracking ModelInvalid -> %s (%s)",
        v2::LocalizationStateMachine::statusName(tr.current),
        tr.reason.c_str());
      recordCsvRow("tracking_model_invalid", reg, false, false, 0.0, 0.0, pose_filter_.mapFromOdom());
    } else {
      const Eigen::Matrix4d corr = v2::poseInverse(prediction.T_map_body) * reg.T_map_source;
      const double delta_t = corr.block<3, 1>(0, 3).norm();
      const double delta_r = v2::rotationAngleFromMatrix(corr);
      const bool physical_conflict =
        (max_translation_correction_ > 0.0 && delta_t > max_translation_correction_) ||
        (max_rotation_correction_rad_ > 0.0 && delta_r > max_rotation_correction_rad_);

      const auto inn = v2::PoseChainFilter::assessInnovation(prediction.T_map_body,
        prediction.covariance_local,
        reg.T_map_source,
        reg.measurement_information.sqrt_information_right);
      last_innovation_ = inn;

      const bool nis_conflict = inn.valid && inn.upper_tail_probability < innovation_rejection_probability_;

      if (physical_conflict || nis_conflict) {
        pose_filter_.propagateOnly(prediction, capture_frame.T_odom_body, capture_frame.stamp_sec);
        std::ostringstream reason;
        if (physical_conflict) {
          reason << "physical cap delta_t=" << delta_t << "m, delta_r=" << v2::radiansToDegrees(delta_r)
                 << "deg";
        } else {
          reason << "NIS=" << inn.nis << "/" << inn.degrees_of_freedom
                 << " p=" << inn.upper_tail_probability << " delta_t=" << delta_t
                 << "m delta_r=" << v2::radiansToDegrees(delta_r) << "deg";
        }
        const auto tr = state_machine_.onCorrectionConflict(reason.str(), conflicts_before_suspect_);
        publish_state = true;
        if (tr.current == v2::LocalizationStatus::Suspect) {
          frame_history_.beginRecoveryBoundary();
          last_recovery_frame_stamp_ = -1.0;
          last_recovery_cycle_wall_ = -1.0e9;
        }
        RCLCPP_WARN(get_logger(),
          "[LocBackend V2] Tracking conflict -> %s (%s)",
          v2::LocalizationStateMachine::statusName(tr.current),
          tr.reason.c_str());
        recordCsvRow("tracking_conflict",
          reg,
          false,
          true,
          inn.nis,
          inn.upper_tail_probability,
          pose_filter_.mapFromOdom());
      } else if (inn.valid) {
        const auto upd = pose_filter_.update(prediction,
          reg.T_map_source,
          reg.measurement_information.sqrt_information_right,
          capture_frame.T_odom_body,
          capture_frame.stamp_sec);
        if (upd.updated) {
          updated_map_odom = upd.T_map_odom;
          const Eigen::Matrix4d latest_odom_T =
            has_odom_ ? latest_odom_.T_odom_body : capture_frame.T_odom_body;
          const double latest_t = has_odom_ ? latest_odom_.stamp_sec : capture_frame.stamp_sec;
          trusted_projector_.commitCorrection(updated_map_odom * latest_odom_T, latest_t, active_epoch_);
          latest_debug_map_body_ = upd.T_map_body;
          const auto tr = state_machine_.onTrustedCorrection(
            "tracking scan-to-map accepted", v2::TrustedCorrectionSource::RegularObservation);
          publish_state = tr.changed;
          publish_tf = true;
          updated_stamp =
            rclcpp::Time(static_cast<int64_t>(latest_t * 1.0e9), this->get_clock()->get_clock_type());
          if (updated_stamp.nanoseconds() <= 0) {
            updated_stamp = this->now();
          }
          recordCsvRow(reg.used_coarse_level ? "tracking_coarse_fine" : "tracking_fine",
            reg,
            true,
            true,
            inn.nis,
            inn.upper_tail_probability,
            updated_map_odom);
        }
      } else {
        pose_filter_.propagateOnly(prediction, capture_frame.T_odom_body, capture_frame.stamp_sec);
      }
    }
  }

  if (publish_tf) {
    publishTransformIfMonotonic(updated_map_odom, updated_stamp);
  }
  if (publish_state) {
    publishLocalizationState();
  }
}

bool GicpRosInterface::triggerFrontendReset(const std::string & reason, const bool force_lost)
{
  if (!reset_enabled_ || !frontend_reset_client_) {
    return false;
  }
  if (!frontend_reset_client_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(get_logger(),
      *get_clock(),
      2000,
      "[LocBackend V2] Frontend reset service %s is not ready yet",
      reset_service_name_.c_str());
    return false;
  }

  std::optional<v2::FrontendResetTransaction> tx;
  bool defer_send = false;
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    const double now_wall = nowSteadySeconds();
    // Automatic escalation has already declared this epoch LOST. Keep recovery
    // inhibited until dispatch even when the previous reset is still cooling down.
    if (!force_lost && state_machine_.status() != v2::LocalizationStatus::Lost) {
      return false;
    }
    tx = reset_coordinator_.begin(
      now_wall, reset_min_gap_, active_epoch_, /*queue_during_cooldown=*/!force_lost);
    if (!tx.has_value()) {
      return false;
    }
    if (force_lost && state_machine_.status() != v2::LocalizationStatus::Lost) {
      state_machine_.forceLost(reason);
    }
    if (reset_pre_brake_delay_ > 0.0 || !reset_coordinator_.tryMarkSent(now_wall)) {
      defer_send = true;
      deferred_reset_tx_ = *tx;
      deferred_reset_reason_ = reason;
      deferred_reset_ready_sec_ = nowResetClockSeconds() + reset_pre_brake_delay_;
    }
  }

  // Always publish state immediately so downstream NavExecutor brakes on reset_pending=true.
  publishLocalizationState();
  if (defer_send) {
    RCLCPP_WARN(get_logger(),
      "[LocBackend V2] Holding Point-LIO online reset for %.2fs brake settle and remaining cooldown: "
      "tx=%llu, target_epoch=%llu, "
      "reason=%s",
      reset_pre_brake_delay_,
      static_cast<unsigned long long>(tx->transaction_id),
      static_cast<unsigned long long>(tx->target_epoch),
      reason.c_str());
    return true;
  }
  sendFrontendResetTransaction(*tx, reason);
  return true;
}

void GicpRosInterface::sendFrontendResetTransaction(
  const v2::FrontendResetTransaction & tx, const std::string & reason)
{
  auto req = std::make_shared<ros_interfaces::srv::ResetLioFrontend::Request>();
  req->requester_instance_id = tx.requester_instance_id;
  req->transaction_id = tx.transaction_id;
  req->target_epoch = tx.target_epoch;
  req->reason = reason;

  RCLCPP_WARN(get_logger(),
    "[LocBackend V2] Requesting Point-LIO online reset: tx=%llu, target_epoch=%llu, reason=%s",
    static_cast<unsigned long long>(tx.transaction_id),
    static_cast<unsigned long long>(tx.target_epoch),
    reason.c_str());

  const uint64_t tx_id = tx.transaction_id;
  frontend_reset_client_->async_send_request(
    req, [this, tx_id](rclcpp::Client<ros_interfaces::srv::ResetLioFrontend>::SharedFuture future) {
      this->handleFrontendResetResponse(std::move(future), tx_id);
    });
}

void GicpRosInterface::handleFrontendResetResponse(
  rclcpp::Client<ros_interfaces::srv::ResetLioFrontend>::SharedFuture future, const uint64_t tx_id)
{
  ros_interfaces::srv::ResetLioFrontend::Response::SharedPtr resp;
  try {
    resp = future.get();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "[LocBackend V2] Frontend reset call threw: %s", e.what());
    return;
  }
  if (!resp) {
    return;
  }

  using Resp = ros_interfaces::srv::ResetLioFrontend::Response;
  bool publish_state = false;
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (resp->outcome == Resp::IN_PROGRESS) {
      return;
    }
    const bool ok = (resp->outcome == Resp::COMPLETED || resp->outcome == Resp::INDETERMINATE);
    if (!reset_coordinator_.completeTransaction(tx_id, ok)) {
      return;
    }
    if (ok) {
      frontend_instance_id_ = resp->frontend_instance_id;
      active_epoch_ = std::max(active_epoch_, resp->current_epoch);
      const double boundary_t = stampToSeconds(resp->boundary_stamp);
      if (boundary_t > 0.0) {
        epoch_boundary_stamp_ = std::max(epoch_boundary_stamp_, boundary_t);
      } else if (has_odom_) {
        epoch_boundary_stamp_ = std::max(epoch_boundary_stamp_, latest_odom_.stamp_sec);
      }
      odom_history_.clear();
      frame_history_.clear();
      pending_clouds_.clear();
      pose_filter_.reset();
      has_odom_ = false;
      init_confirm_poses_.clear();
      recent_suspect_recovery_sec_.clear();
      last_tracking_frame_stamp_ = -1.0;
      last_recovery_frame_stamp_ = -1.0;
      last_recovery_cycle_wall_ = -1.0e9;
      state_machine_.onFrontendResetCompleted();
      publish_state = true;
      RCLCPP_INFO(get_logger(),
        "[LocBackend V2] Point-LIO online reset COMPLETED: epoch=%llu, boundary=%.6f; awaiting clean "
        "frames "
        "for global relocalization",
        static_cast<unsigned long long>(active_epoch_),
        epoch_boundary_stamp_);
    } else {
      RCLCPP_WARN(get_logger(),
        "[LocBackend V2] Point-LIO reset REJECTED (tx=%llu, current_epoch=%llu): %s",
        static_cast<unsigned long long>(tx_id),
        static_cast<unsigned long long>(resp->current_epoch),
        resp->message.c_str());
    }
  }
  if (publish_state) {
    publishLocalizationState();
  }
}

void GicpRosInterface::handleRelocalizeService(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    state_machine_.forceLost("manual relocalization requested");
    manual_global_recovery_ = true;
    frame_history_.beginRecoveryBoundary();
    last_recovery_frame_stamp_ = -1.0;
    last_recovery_cycle_wall_ = -1.0e9;
    init_confirm_poses_.clear();
  }
  publishLocalizationState();
  response->success = true;
  response->message = "Global relocalization triggered";
}

void GicpRosInterface::handleCoordinatedResetService(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;
  const bool accepted = triggerFrontendReset("manual coordinated reset", /*force_lost=*/true);
  response->success = accepted;
  response->message =
    accepted ? "Coordinated Point-LIO online reset initiated" : "Reset service unavailable or cooling down";
}

void GicpRosInterface::visualizationTimerCallback()
{
  if (!visualization_en_) {
    return;
  }
  const rclcpp::Time now_stamp = this->now();
  if (pub_target_raw_ && target_cloud_viz_ && pub_target_raw_->get_subscription_count() > 0U) {
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*target_cloud_viz_, msg);
    msg.header.frame_id = map_frame_;
    msg.header.stamp = now_stamp;
    pub_target_raw_->publish(msg);
  }

  v2::Cloud::ConstPtr src;
  Eigen::Matrix4d T_map_body = Eigen::Matrix4d::Identity();
  bool has_pose = false;
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    src = latest_debug_source_local_;
    T_map_body = latest_debug_map_body_;
    has_pose = trusted_projector_.hasPose();
  }
  if (!src || src->empty()) {
    return;
  }

  if (pub_source_cropped_ && pub_source_cropped_->get_subscription_count() > 0U) {
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*src, msg);
    msg.header.frame_id = "body";
    msg.header.stamp = now_stamp;
    pub_source_cropped_->publish(msg);
  }
  if (pub_source_aligned_ && has_pose && pub_source_aligned_->get_subscription_count() > 0U) {
    const auto aligned = v2::transformCloud(*src, T_map_body);
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*aligned, msg);
    msg.header.frame_id = map_frame_;
    msg.header.stamp = now_stamp;
    pub_source_aligned_->publish(msg);
  }
}

}  // namespace icp_relocalization
