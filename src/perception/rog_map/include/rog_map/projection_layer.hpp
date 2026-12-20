#pragma once

#include <Eigen/Core>

#include <cstdint>
#include <functional>
#include <limits>
#include <vector>

#include <rog_map/rog_map_core/common_lib.hpp>
#include <rog_map/rog_map_core/sliding_map.h>
#include <rog_map/terrain_types.hpp>

namespace rog_map {

enum class CellType : uint8_t
{
  UNKNOWN = 0,
  FREE = 1,
  PASSABLE = 2,
  OCCUPIED = 3
};

enum class ProjectionClassReason : uint8_t
{
  INSUFFICIENT_OBSERVATION = 0,
  EMPTY_COLUMN,
  THIN_SURFACE,
  SOLID_VERTICAL_WALL,
  HOLLOW_TUNNEL,
  AMBIGUOUS_OCCUPIED,
  TERRAIN_FLAT,
  TERRAIN_SLOPE,
  TERRAIN_TUNNEL,
  TERRAIN_CLIFF_EDGE,
  TERRAIN_OBSTACLE
};

namespace col_flags {
constexpr uint8_t kObserved = 1U << 0U;
constexpr uint8_t kHasGround = 1U << 1U;
constexpr uint8_t kHasFreeOnly = 1U << 2U;
constexpr uint8_t kHasTunnelRoof = 1U << 3U;
constexpr uint8_t kHasFloatingRoof = 1U << 4U;
constexpr uint8_t kSolidObstacle = 1U << 5U;
constexpr uint8_t kSplitRoofCandidate = 1U << 6U;
}  // namespace col_flags

struct CellData
{
  CellType type{CellType::UNKNOWN};
  CellType raw_type{CellType::UNKNOWN};
  CellType base_type{CellType::UNKNOWN};
  CellType pending_type{CellType::UNKNOWN};
  TerrainType terrain{TerrainType::UNKNOWN};
  TerrainType raw_terrain{TerrainType::UNKNOWN};
  uint8_t value{255};
  uint8_t mask{1};
  uint8_t pending_count{0};
  uint8_t col_flags{0};
  float confidence{0.0f};
  float occupied_z_min_abs{std::numeric_limits<float>::quiet_NaN()};
  float occupied_z_max_abs{std::numeric_limits<float>::quiet_NaN()};
  float height_delta{0.0f};
  float vertical_occupancy_ratio{0.0f};
  float ground_z{std::numeric_limits<float>::quiet_NaN()};
  float ground_z_min{std::numeric_limits<float>::quiet_NaN()};
  float ground_z_max{std::numeric_limits<float>::quiet_NaN()};
  float min_free_z{std::numeric_limits<float>::infinity()};
  float roof_z_min{std::numeric_limits<float>::quiet_NaN()};
  float slope_deg{0.0f};
  float plane_residual{0.0f};
  float tunnel_clearance{0.0f};
  float max_step_dz{0.0f};
  ProjectionClassReason raw_reason{ProjectionClassReason::INSUFFICIENT_OBSERVATION};
  uint8_t traversable{0};
  bool hole_filled{false};
  double last_hit_time{0.0};
  double foreground_last_hit_time{std::numeric_limits<double>::quiet_NaN()};
  double last_update_time{0.0};
  double occupied_clear_deadline{0.0};
};

double foregroundGroundZ(const std::vector<CellData> & cells, int width, int x, int y, double min_height);

struct ProjectionLayerConfig
{
  bool unknown_as_occupied{false};
  int min_observed_voxels{2};
  double surface_height_delta_max{0.10};
  double wall_height_delta_min{0.20};
  double wall_occupancy_ratio_min{0.80};
  double tunnel_height_delta_min{0.24};
  double tunnel_height_delta_max{0.40};
  double tunnel_occupancy_ratio_max{0.55};
  uint8_t passable_cost{50};
  bool passable_as_free{true};
  bool hysteresis_en{true};
  int hysteresis_count{2};
  double obstacle_hold_time{0.0};
  bool mask_filter_en{true};
  int fill_occ_min{5};
  int denoise_occ_max{0};

  // V2 3D Terrain Segmentation configuration
  bool terrain_seg_enable{true};
  double surface_thickness_max{0.10};
  double flat_slope_max_deg{8.0};
  double slope_max_deg{28.0};
  double slope_residual_max{0.035};
  double cliff_height_min{0.045};
  bool cliff_shadow_check{true};
  double cliff_free_air_margin{0.05};
  int plane_fit_radius{2};
  int plane_fit_min_neighbors{4};
  double tunnel_clearance_min{0.20};
  double tunnel_clearance_max{0.65};
  int tunnel_min_free_voxels{1};
  uint8_t slope_cost{10};
  uint8_t tunnel_cost{20};
};

struct ColumnStats
{
  int observed_count{0};
  int occupied_count{0};
  int occupied_z_index_min{std::numeric_limits<int>::max()};
  int occupied_z_index_max{std::numeric_limits<int>::min()};
  double occupied_z_min_abs{std::numeric_limits<double>::infinity()};
  double occupied_z_max_abs{-std::numeric_limits<double>::infinity()};
  double last_hit_time{0.0};
  double last_update_time{0.0};
};

struct ProjectionUpdateStats
{
  double update_full_time_ms{0.0};
  double update_dirty_time_ms{0.0};
  double mask_filter_time_ms{0.0};
  double value_mask_time_ms{0.0};
  double thin_surface_count{0.0};
  double vertical_wall_count{0.0};
  double hollow_tunnel_count{0.0};
  double ambiguous_occupied_count{0.0};
  double empty_column_count{0.0};
  double insufficient_observation_count{0.0};
  double terrain_flat_count{0.0};
  double terrain_slope_count{0.0};
  double terrain_tunnel_count{0.0};
  double terrain_cliff_count{0.0};
  double terrain_obstacle_count{0.0};
};

struct ProjectionSlideResult
{
  bool window_moved{false};
  bool full_refresh_required{false};
  std::vector<int> dirty_columns;
};

class ProjectionLayer : protected SlidingMap
{
public:
  using ColumnScanner = std::function<ColumnStats(int gx, int gy)>;
  using ProfileScanner = std::function<void(int mx, int my, ColumnVerticalProfile & out)>;

  ProjectionSlideResult syncSlidingWindow(int width,
    int height,
    double resolution,
    const Eigen::Vector2i & min_id,
    const Eigen::Vector2d & origin,
    const ProjectionLayerConfig & config);

  // Legacy single-column API (preserved for backwards compatibility)
  void update(int width,
    int height,
    double resolution,
    const Eigen::Vector2d & origin,
    double now,
    const ProjectionLayerConfig & config,
    const ColumnScanner & scanner,
    ProjectionUpdateStats * stats = nullptr);

  void updateFull(int width,
    int height,
    double resolution,
    const Eigen::Vector2d & origin,
    double now,
    const ProjectionLayerConfig & config,
    const ColumnScanner & scanner,
    ProjectionUpdateStats * stats = nullptr);

  void updateDirty(int width,
    int height,
    double resolution,
    const Eigen::Vector2d & origin,
    double now,
    const ProjectionLayerConfig & config,
    const ColumnScanner & scanner,
    const std::vector<int> & dirty_columns,
    bool force_full_refresh,
    ProjectionUpdateStats * stats = nullptr);

  // V2 3D Terrain Segmentation API (multi-layer vertical profile + 3D neighborhood geometry)
  void updateFullTerrain3D(int width,
    int height,
    double resolution,
    const Eigen::Vector2d & origin,
    double now,
    const ProjectionLayerConfig & config,
    const ProfileScanner & scanner,
    ProjectionUpdateStats * stats = nullptr);

  void updateDirtyTerrain3D(int width,
    int height,
    double resolution,
    const Eigen::Vector2d & origin,
    double now,
    const ProjectionLayerConfig & config,
    const ProfileScanner & scanner,
    const std::vector<int> & dirty_columns,
    bool force_full_refresh,
    ProjectionUpdateStats * stats = nullptr);

  void refreshHitTime(int x, int y, double stamp);
  void refreshForegroundHitTime(int x, int y, double stamp);
  bool advanceObstacleClearance(double now, const ProjectionLayerConfig & config);

  bool matchesGeometry(int width, int height, double resolution, const Eigen::Vector2d & origin) const;

  int width() const { return width_; }
  int height() const { return height_; }
  double resolution() const { return resolution_; }
  const Eigen::Vector2d & origin() const { return origin_; }

  const std::vector<CellData> & cells() const { return cells_; }
  const std::vector<uint8_t> & values() const { return values_; }
  const std::vector<uint8_t> & mask() const { return mask_; }
  bool empty() const { return values_.empty(); }
  size_t storageCapacity() const { return cell_buffer_.size(); }

private:
  static void applyValueAndMask(CellData & cell, const ProjectionLayerConfig & config);
  static void collectClassificationStats(
    const std::vector<CellData> & cells, ProjectionUpdateStats * stats);
  CellType applyHysteresis(CellData & cell, CellType raw_type, const ProjectionLayerConfig & config);
  void applyTemporalPolicy(CellData & cell,
    const CellData & previous,
    CellType raw_type,
    TerrainType raw_terrain,
    double now,
    const ProjectionLayerConfig & config);
  void updateOneCell(
    int x, int y, double now, const ProjectionLayerConfig & config, const ColumnScanner & scanner);
  void extractColumnStage1(
    int x, int y, const ProjectionLayerConfig & config, const ProfileScanner & scanner);
  void classifyColumnStage2(int x, int y, double now, const ProjectionLayerConfig & config);
  void filterMask(const ProjectionLayerConfig & config,
    const std::vector<int> * base_dirty_indices,
    double * view_time_ms = nullptr);
  void fillMask(const ProjectionLayerConfig & config, const std::vector<int> & candidate_indices);
  void denoiseMask(const ProjectionLayerConfig & config, const std::vector<int> & candidate_indices);
  void updateView(int view_id, const ProjectionLayerConfig & config);
  void rebuildViews(const ProjectionLayerConfig & config);
  void rebuildRingLut();
  inline int hashIndexFromLocal(int x, int y) const noexcept
  {
    return ring_x_[static_cast<size_t>(x)] * height_ + ring_y_[static_cast<size_t>(y)];
  }
  void resetLocalMap() override;
  void resetCell(const int & hash_id) override;

  int width_{0};
  int height_{0};
  double resolution_{0.0};
  Eigen::Vector2d origin_{0.0, 0.0};
  std::vector<CellData> cells_;
  std::vector<uint8_t> values_;
  std::vector<uint8_t> mask_;
  std::vector<CellData> cell_buffer_;
  std::vector<int> ring_x_;
  std::vector<int> ring_y_;
  std::vector<int> slide_dirty_hash_ids_;
  std::vector<uint8_t> scratch_dirty_mask_;
  std::vector<int> scratch_expanded_indices_;
  std::vector<int> scratch_filter_affected_;
  ProjectionLayerConfig current_config_;
  bool initialized_{false};
  bool view_rebuild_required_{false};
};

}  // namespace rog_map
