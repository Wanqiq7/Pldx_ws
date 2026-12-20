#pragma once

#include "icp_relocalization/se3_math.hpp"

#include <Eigen/Core>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace icp_relocalization::v2 {

struct ScanContextConfig
{
  bool enabled{true};
  int num_rings{30};
  int num_sectors{90};
  double max_radius{25.0};
  double downsample{0.3};
  double lidar_height{0.35};
  int min_bin_points{1};
  int augment_count{3};
  double lateral_shift{1.5};
  double search_ratio{1.0};
  int max_candidates{15};
  double distance_threshold{0.85};
  bool level_with_odom_roll_pitch{true};
};

struct MapIndexConfig
{
  double grid_step{1.5};
  double sensor_height_above_ground{0.35};
  double fixed_sensor_z{std::numeric_limits<double>::quiet_NaN()};
  double fov_down_deg{-10.0};
  double fov_up_deg{55.0};
  double min_range{0.4};
  double max_range{25.0};
  int azimuth_bins{360};
  int elevation_bins{64};
  bool occlusion{true};
  double scan_voxel{0.3};
  int min_scan_points{100};
  int max_keyframes{450};
  double sensor_clearance_radius{0.20};
  int max_clearance_points{8};
  std::vector<double> bounds;  // Optional [x_min, x_max, y_min, y_max]
  bool enable_disk_cache{true};
  std::string cache_dir{"/tmp/icp_relocalization_sc_cache"};
};

struct ScanContextDescriptor
{
  Eigen::MatrixXf image;       // num_rings x num_sectors
  Eigen::VectorXf sector_key;  // num_sectors
};

struct PlaceCandidate
{
  int keyframe_index{-1};
  Eigen::Matrix4d keyframe_pose{Eigen::Matrix4d::Identity()};
  double descriptor_distance{std::numeric_limits<double>::infinity()};
  double descriptor_score{0.0};
  double yaw_seed_rad{0.0};
};

class ScanContextIndex
{
public:
  ScanContextIndex() = default;

  void configure(const ScanContextConfig & config);
  const ScanContextConfig & config() const noexcept { return config_; }

  void clear();
  std::size_t size() const noexcept { return keyframes_.size(); }
  bool empty() const noexcept { return keyframes_.empty(); }

  void addKeyframe(const Eigen::Matrix4d & map_pose, const Cloud & leveled_local_cloud);

  // Automatically sample walkable grid positions over global_map, simulate occluded scans,
  // build Scan Context descriptors, and optionally load/save binary disk cache.
  bool buildFromGlobalCloud(const Cloud & global_map,
    const std::string & map_fingerprint,
    const ScanContextConfig & sc_cfg,
    const MapIndexConfig & idx_cfg);

  ScanContextDescriptor makeDescriptor(
    const Cloud & leveled_local_cloud, const Eigen::Vector2d & root_shift = Eigen::Vector2d::Zero()) const;

  std::pair<double, int> descriptorDistance(
    const ScanContextDescriptor & query, const ScanContextDescriptor & candidate) const;

  std::vector<PlaceCandidate> query(const Cloud & leveled_local_cloud,
    const std::optional<Eigen::Vector3d> & center = std::nullopt,
    double radius = 0.0,
    const std::vector<double> & region_bounds = {},
    int max_results = 0) const;

  std::vector<Eigen::Vector3d> keyframePositions() const;
  const Eigen::Matrix4d & keyframePose(std::size_t index) const { return keyframes_.at(index).pose; }

  static Cloud::Ptr simulateScan(
    const Cloud & global_map, const Eigen::Matrix4d & T_map_sensor, const MapIndexConfig & cfg);

private:
  struct KeyframeEntry
  {
    Eigen::Matrix4d pose{Eigen::Matrix4d::Identity()};
    std::vector<ScanContextDescriptor> variants;
  };

  ScanContextDescriptor makeSampledDescriptor(
    const Cloud & sampled, const Eigen::Vector2d & root_shift) const;
  std::vector<ScanContextDescriptor> makeDescriptorVariants(const Cloud & leveled_local_cloud) const;

  std::string computeCachePath(const std::string & map_fingerprint,
    const ScanContextConfig & sc_cfg,
    const MapIndexConfig & idx_cfg) const;
  bool tryLoadCache(const std::string & cache_path);
  bool saveCache(const std::string & cache_path) const;

  ScanContextConfig config_;
  std::vector<KeyframeEntry> keyframes_;
};

}  // namespace icp_relocalization::v2
