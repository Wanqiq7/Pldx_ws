#include <rog_map/projection_layer.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#ifdef _OPENMP
#include <omp.h>
#endif

namespace rog_map {

namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

inline double elapsedMs(const std::chrono::steady_clock::time_point & start)
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

CellType classifyCellLegacy(
  const ColumnStats & stats, CellData & cell, const ProjectionLayerConfig & config, double resolution)
{
  const int min_observed = std::max(1, config.min_observed_voxels);
  cell.confidence = static_cast<float>(
    std::clamp(static_cast<double>(stats.observed_count) / static_cast<double>(min_observed), 0.0, 1.0));

  if (stats.observed_count < min_observed) {
    cell.raw_reason = ProjectionClassReason::INSUFFICIENT_OBSERVATION;
    cell.raw_terrain = TerrainType::UNKNOWN;
    cell.traversable = 0U;
    return CellType::UNKNOWN;
  }

  if (stats.occupied_count == 0) {
    cell.raw_reason = ProjectionClassReason::EMPTY_COLUMN;
    cell.raw_terrain = TerrainType::FLAT_GROUND;
    cell.traversable = 1U;
    return CellType::FREE;
  }

  const bool valid_occupied_span = stats.occupied_z_index_min <= stats.occupied_z_index_max &&
                                   std::isfinite(stats.occupied_z_min_abs) &&
                                   std::isfinite(stats.occupied_z_max_abs);
  if (!valid_occupied_span) {
    cell.raw_reason = ProjectionClassReason::AMBIGUOUS_OCCUPIED;
    cell.raw_terrain = TerrainType::OBSTACLE;
    cell.traversable = 0U;
    return CellType::OCCUPIED;
  }

  const int span_steps = stats.occupied_z_index_max - stats.occupied_z_index_min;
  const double height_delta = static_cast<double>(span_steps) * resolution;
  cell.occupied_z_min_abs = static_cast<float>(stats.occupied_z_min_abs);
  cell.occupied_z_max_abs = static_cast<float>(stats.occupied_z_max_abs);
  cell.height_delta = static_cast<float>(height_delta);

  if (height_delta <= config.surface_height_delta_max) {
    cell.vertical_occupancy_ratio = 1.0F;
    cell.raw_reason = ProjectionClassReason::THIN_SURFACE;
    cell.raw_terrain = TerrainType::FLAT_GROUND;
    cell.traversable = 1U;
    return CellType::PASSABLE;
  }

  const double vertical_occupancy_ratio =
    std::clamp((static_cast<double>(stats.occupied_count - 1) * resolution) / height_delta, 0.0, 1.0);
  cell.vertical_occupancy_ratio = static_cast<float>(vertical_occupancy_ratio);

  if (height_delta >= config.wall_height_delta_min &&
      vertical_occupancy_ratio >= config.wall_occupancy_ratio_min) {
    cell.raw_reason = ProjectionClassReason::SOLID_VERTICAL_WALL;
    cell.raw_terrain = TerrainType::OBSTACLE;
    cell.traversable = 0U;
    return CellType::OCCUPIED;
  }

  if (height_delta >= config.tunnel_height_delta_min && height_delta <= config.tunnel_height_delta_max &&
      vertical_occupancy_ratio <= config.tunnel_occupancy_ratio_max) {
    cell.raw_reason = ProjectionClassReason::HOLLOW_TUNNEL;
    cell.raw_terrain = TerrainType::TUNNEL;
    cell.traversable = 1U;
    return CellType::PASSABLE;
  }

  cell.raw_reason = ProjectionClassReason::AMBIGUOUS_OCCUPIED;
  cell.raw_terrain = TerrainType::OBSTACLE;
  cell.traversable = 0U;
  return CellType::OCCUPIED;
}

inline bool solveSymmetric3x3(double a00,
  double a01,
  double a02,
  double a11,
  double a12,
  double a22,
  double b0,
  double b1,
  double b2,
  double & x0,
  double & x1,
  double & x2) noexcept
{
  const double c00 = a11 * a22 - a12 * a12;
  const double c01 = a02 * a12 - a01 * a22;
  const double c02 = a01 * a12 - a02 * a11;
  const double det = a00 * c00 + a01 * c01 + a02 * c02;
  if (std::abs(det) <= 1.0e-11) {
    return false;
  }
  const double inv_det = 1.0 / det;
  const double c11 = a00 * a22 - a02 * a02;
  const double c12 = a02 * a01 - a00 * a12;
  const double c22 = a00 * a11 - a01 * a01;

  x0 = (c00 * b0 + c01 * b1 + c02 * b2) * inv_det;
  x1 = (c01 * b0 + c11 * b1 + c12 * b2) * inv_det;
  x2 = (c02 * b0 + c12 * b1 + c22 * b2) * inv_det;
  return std::isfinite(x0) && std::isfinite(x1) && std::isfinite(x2);
}

}  // namespace

double foregroundGroundZ(const std::vector<CellData> & cells, int width, int x, int y, double min_height)
{
  const auto & column = cells[static_cast<size_t>(y) * width + x];
  const bool vertical = column.occupied_z_max_abs - column.occupied_z_min_abs >= min_height;
  const int height = static_cast<int>(cells.size() / width);
  // A thin slice of a vertical face can be classified as traversable. Exclude
  // such neighbours when their surface is above the base of the measured face.
  for (int r = 1; r <= 5; ++r) {
    for (int j = std::max(0, y - r); j <= std::min(height - 1, y + r); ++j) {
      for (int i = std::max(0, x - r); i <= std::min(width - 1, x + r); ++i) {
        const auto & neighbor = cells[static_cast<size_t>(j) * width + i];
        if ((neighbor.terrain == TerrainType::FLAT_GROUND || neighbor.terrain == TerrainType::SLOPE ||
              neighbor.terrain == TerrainType::TUNNEL) &&
            std::isfinite(neighbor.ground_z) &&
            (!vertical || neighbor.ground_z <= column.occupied_z_min_abs + min_height)) {
          return neighbor.ground_z;
        }
      }
    }
  }
  return column.occupied_z_min_abs;
}

void ProjectionLayer::rebuildRingLut()
{
  ring_x_.resize(static_cast<size_t>(std::max(0, width_)));
  ring_y_.resize(static_cast<size_t>(std::max(0, height_)));
  for (int x = 0; x < width_; ++x) {
    ring_x_[static_cast<size_t>(x)] = wrapAxisToStorage(local_map_bound_min_i_.x() + x, 0);
  }
  for (int y = 0; y < height_; ++y) {
    ring_y_[static_cast<size_t>(y)] = wrapAxisToStorage(local_map_bound_min_i_.y() + y, 1);
  }
}

ProjectionSlideResult ProjectionLayer::syncSlidingWindow(int width,
  int height,
  double resolution,
  const Eigen::Vector2i & min_id,
  const Eigen::Vector2d & origin,
  const ProjectionLayerConfig & config)
{
  if (width <= 0 || height <= 0 || resolution <= 0.0 || width % 2 == 0 || height % 2 == 0) {
    throw std::invalid_argument(
      "ProjectionLayer sliding window requires positive odd dimensions and resolution");
  }

  ProjectionSlideResult result;
  current_config_ = config;
  const Vec3i half_size(width / 2, height / 2, 0);
  const Vec3i center_id(min_id.x() + half_size.x(), min_id.y() + half_size.y(), 0);
  Vec3f center_pos;

  if (!initialized_) {
    width_ = width;
    height_ = height;
    resolution_ = resolution;
    origin_ = origin;
    const size_t total = static_cast<size_t>(width_) * static_cast<size_t>(height_);
    cell_buffer_.assign(total, CellData{});
    cells_.assign(total, CellData{});
    values_.assign(total, 255U);
    mask_.assign(total, config.unknown_as_occupied ? 0U : 1U);
    scratch_dirty_mask_.assign(total, 0U);
    initSlidingMap(half_size, resolution, true, 0.0, Vec3f::Zero());
    globalIndexToPos(center_id, center_pos);
    updateLocalMapOriginAndBound(center_pos, center_id);
    rebuildRingLut();
    initialized_ = true;
    view_rebuild_required_ = true;
    resetLocalMap();
    result.full_refresh_required = true;
    result.dirty_columns.resize(total);
    for (size_t i = 0; i < total; ++i) {
      result.dirty_columns[i] = static_cast<int>(i);
    }
    return result;
  }

  if (width_ != width || height_ != height || std::abs(resolution_ - resolution) > 1.0e-9 ||
      (sc_.map_size_i - Vec3i(width, height, 1)).cwiseAbs().maxCoeff() != 0 ||
      cell_buffer_.size() != static_cast<size_t>(width) * static_cast<size_t>(height)) {
    throw std::invalid_argument(
      "ProjectionLayer sliding storage geometry cannot change after initialization");
  }

  const Vec3i shift = center_id - local_map_origin_i_;
  result.window_moved = shift.x() != 0 || shift.y() != 0;
  view_rebuild_required_ = result.window_moved;
  result.full_refresh_required = std::abs(shift.x()) >= width_ || std::abs(shift.y()) >= height_;
  slide_dirty_hash_ids_.clear();
  globalIndexToPos(center_id, center_pos);
  SlidingMap::mapSliding(center_pos);
  origin_ = origin;
  if (result.window_moved) {
    rebuildRingLut();
  }

  if (result.full_refresh_required) {
    result.dirty_columns.resize(cell_buffer_.size());
    for (size_t i = 0; i < result.dirty_columns.size(); ++i) {
      result.dirty_columns[i] = static_cast<int>(i);
    }
    return result;
  }

  if (!slide_dirty_hash_ids_.empty()) {
    if (scratch_dirty_mask_.size() != cell_buffer_.size()) {
      scratch_dirty_mask_.assign(cell_buffer_.size(), 0U);
    }
    result.dirty_columns.reserve(slide_dirty_hash_ids_.size());
    for (const int hash_id : slide_dirty_hash_ids_) {
      if (hash_id < 0 || hash_id >= static_cast<int>(cell_buffer_.size())) {
        continue;
      }
      Vec3i global_id;
      hashIdToGlobalIndex(hash_id, global_id);
      const int x = global_id.x() - local_map_bound_min_i_.x();
      const int y = global_id.y() - local_map_bound_min_i_.y();
      if (x < 0 || y < 0 || x >= width_ || y >= height_) {
        continue;
      }
      const int view_id = y * width_ + x;
      if (!scratch_dirty_mask_[static_cast<size_t>(view_id)]) {
        scratch_dirty_mask_[static_cast<size_t>(view_id)] = 1U;
        result.dirty_columns.push_back(view_id);
      }
    }
    for (const int view_id : result.dirty_columns) {
      scratch_dirty_mask_[static_cast<size_t>(view_id)] = 0U;
    }
  }
  // The trailing edge lost neighbors. Refit its terrain neighborhood as
  // well as the newly exposed cells on the leading edge.
  if (shift.x() != 0) {
    const int x = shift.x() > 0 ? 0 : width_ - 1;
    for (int y = 0; y < height_; ++y) {
      result.dirty_columns.push_back(y * width_ + x);
    }
  }
  if (shift.y() != 0) {
    const int y = shift.y() > 0 ? 0 : height_ - 1;
    for (int x = 0; x < width_; ++x) {
      result.dirty_columns.push_back(y * width_ + x);
    }
  }
  return result;
}

void ProjectionLayer::update(int width,
  int height,
  double resolution,
  const Eigen::Vector2d & origin,
  double now,
  const ProjectionLayerConfig & config,
  const ColumnScanner & scanner,
  ProjectionUpdateStats * stats)
{
  updateFull(width, height, resolution, origin, now, config, scanner, stats);
}

void ProjectionLayer::updateFull(int width,
  int height,
  double resolution,
  const Eigen::Vector2d & origin,
  double now,
  const ProjectionLayerConfig & config,
  const ColumnScanner & scanner,
  ProjectionUpdateStats * stats)
{
  const auto full_start = std::chrono::steady_clock::now();
  if (width <= 0 || height <= 0 || resolution <= 0.0 || !scanner) {
    width_ = 0;
    height_ = 0;
    resolution_ = 0.0;
    cells_.clear();
    values_.clear();
    mask_.clear();
    if (stats) {
      stats->update_full_time_ms = elapsedMs(full_start);
    }
    return;
  }

  if (!initialized_) {
    const Eigen::Vector2i min_id(static_cast<int>(std::llround(origin.x() / resolution)),
      static_cast<int>(std::llround(origin.y() / resolution)));
    syncSlidingWindow(width, height, resolution, min_id, origin, config);
  }
  if (!matchesGeometry(width, height, resolution, origin)) {
    throw std::invalid_argument("ProjectionLayer::updateFull called with unsynchronized geometry");
  }
  current_config_ = config;

  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      updateOneCell(x, y, now, config, scanner);
    }
  }

  const auto filter_start = std::chrono::steady_clock::now();
  double view_time_ms = 0.0;
  filterMask(config, nullptr, &view_time_ms);
  view_rebuild_required_ = false;
  if (stats) {
    stats->mask_filter_time_ms += std::max(0.0, elapsedMs(filter_start) - view_time_ms);
    stats->value_mask_time_ms += view_time_ms;
    stats->update_full_time_ms += elapsedMs(full_start);
    collectClassificationStats(cells_, stats);
  }
}

void ProjectionLayer::updateDirty(int width,
  int height,
  double resolution,
  const Eigen::Vector2d & origin,
  double now,
  const ProjectionLayerConfig & config,
  const ColumnScanner & scanner,
  const std::vector<int> & dirty_columns,
  bool force_full_refresh,
  ProjectionUpdateStats * stats)
{
  const auto dirty_start = std::chrono::steady_clock::now();
  const bool geometry_changed = !matchesGeometry(width, height, resolution, origin);
  if (force_full_refresh || geometry_changed || cells_.empty()) {
    updateFull(width, height, resolution, origin, now, config, scanner, stats);
    return;
  }

  current_config_ = config;
  if (dirty_columns.empty()) {
    if (stats) {
      stats->update_dirty_time_ms += elapsedMs(dirty_start);
      collectClassificationStats(cells_, stats);
    }
    return;
  }

  const size_t expected = static_cast<size_t>(width_) * static_cast<size_t>(height_);
  std::vector<int> base_dirty_indices;
  base_dirty_indices.reserve(dirty_columns.size());
  for (const int column_id : dirty_columns) {
    if (column_id < 0 || column_id >= static_cast<int>(expected)) {
      continue;
    }
    base_dirty_indices.push_back(column_id);
  }
  std::sort(base_dirty_indices.begin(), base_dirty_indices.end());
  base_dirty_indices.erase(
    std::unique(base_dirty_indices.begin(), base_dirty_indices.end()), base_dirty_indices.end());

  for (const int idx_int : base_dirty_indices) {
    updateOneCell(idx_int % width_, idx_int / width_, now, config, scanner);
  }

  const auto filter_start = std::chrono::steady_clock::now();
  double view_time_ms = 0.0;
  filterMask(config, view_rebuild_required_ ? nullptr : &base_dirty_indices, &view_time_ms);
  view_rebuild_required_ = false;
  if (stats) {
    stats->mask_filter_time_ms += std::max(0.0, elapsedMs(filter_start) - view_time_ms);
    stats->value_mask_time_ms += view_time_ms;
    stats->update_dirty_time_ms += elapsedMs(dirty_start);
    collectClassificationStats(cells_, stats);
  }
}

void ProjectionLayer::extractColumnStage1(
  int x, int y, const ProjectionLayerConfig & config, const ProfileScanner & scanner)
{
  ColumnVerticalProfile prof;
  scanner(x, y, prof);

  const int hash_id = hashIndexFromLocal(x, y);
  CellData & cell = cell_buffer_[static_cast<size_t>(hash_id)];

  const int min_observed = std::max(1, config.min_observed_voxels);
  cell.confidence = static_cast<float>(
    std::clamp(static_cast<double>(prof.observed_count) / static_cast<double>(min_observed), 0.0, 1.0));
  cell.last_hit_time = prof.last_hit_time;
  cell.last_update_time = prof.last_hit_time;

  cell.col_flags = 0U;
  cell.occupied_z_min_abs = std::numeric_limits<float>::quiet_NaN();
  cell.occupied_z_max_abs = std::numeric_limits<float>::quiet_NaN();
  cell.height_delta = 0.0f;
  cell.vertical_occupancy_ratio = 0.0f;
  cell.ground_z = std::numeric_limits<float>::quiet_NaN();
  cell.ground_z_min = std::numeric_limits<float>::quiet_NaN();
  cell.ground_z_max = std::numeric_limits<float>::quiet_NaN();
  cell.min_free_z = prof.min_free_z;
  cell.roof_z_min = std::numeric_limits<float>::quiet_NaN();
  cell.slope_deg = 0.0f;
  cell.plane_residual = 0.0f;
  cell.tunnel_clearance = 0.0f;
  cell.max_step_dz = 0.0f;

  // Direct LiDAR hit (occupied_count >= 1) is always a valid physical observation,
  // even at shallow grazing angles where miss rays land in neighboring columns.
  if (prof.occupied_count == 0 && prof.observed_count < min_observed) {
    return;
  }
  cell.col_flags |= col_flags::kObserved;

  if (prof.occupied_count == 0 || prof.num_runs == 0) {
    cell.col_flags |= col_flags::kHasFreeOnly;
    return;
  }

  cell.occupied_z_min_abs = prof.occupied_z_min_abs;
  cell.occupied_z_max_abs = prof.occupied_z_max_abs;
  cell.height_delta = std::max(0.0f, prof.occupied_z_max_abs - prof.occupied_z_min_abs);
  if (cell.height_delta > 1.0e-5f) {
    cell.vertical_occupancy_ratio = static_cast<float>(
      std::clamp((static_cast<double>(std::max(0, prof.occupied_count - 1)) * resolution_) /
                   static_cast<double>(cell.height_delta),
        0.0,
        1.0));
  } else {
    cell.vertical_occupancy_ratio = 1.0f;
  }

  const float max_surf_thick = static_cast<float>(config.surface_thickness_max);
  const float tun_min = static_cast<float>(config.tunnel_clearance_min);
  const float tun_max = static_cast<float>(config.tunnel_clearance_max);
  const float res_f = static_cast<float>(resolution_);

  if (prof.num_runs == 1) {
    const auto & r0 = prof.runs[0];
    const float span0 = std::max(0.0f, r0.z_max_exact - r0.z_min_exact);

    // Check if this single occupied run is a floating overhead roof with free air below it.
    if (prof.free_below_first_occ >= std::max(2, config.tunnel_min_free_voxels) &&
        std::isfinite(prof.min_free_z)) {
      const float est_clear = r0.z_min_exact - (prof.min_free_z - 0.5f * res_f);
      if (span0 > max_surf_thick && est_clear < tun_min) {
        cell.col_flags |= col_flags::kSolidObstacle;
        return;
      }
      // Defer clearance vs neighboring floor to Stage 2 so stray grazing rays carved beneath a
      // thin ground surface (e.g. viewing an elevated terrace from a ramp) are not misclassified
      // as isolated obstacle speckles when r0 sits flush with surrounding ground_z.
      cell.col_flags |= col_flags::kHasFloatingRoof;
      cell.roof_z_min = r0.z_min_exact;
      cell.ground_z_min = r0.z_min_exact;
      cell.ground_z_max = r0.z_max_exact;
      cell.ground_z = 0.5f * (r0.z_min_exact + r0.z_max_exact);
      return;
    }

    if (span0 <= max_surf_thick) {
      cell.col_flags |= col_flags::kHasGround;
      cell.ground_z_min = r0.z_min_exact;
      cell.ground_z_max = r0.z_max_exact;
      cell.ground_z = 0.5f * (r0.z_min_exact + r0.z_max_exact);
    } else {
      cell.col_flags |= col_flags::kSolidObstacle;
      cell.ground_z_min = r0.z_min_exact;
      cell.ground_z_max = r0.z_max_exact;
    }
    return;
  }

  // Multi-run column: check lowest ground run + vertical clearance gap to next run above.
  const auto & r0 = prof.runs[0];
  const auto & r1 = prof.runs[1];
  const float span0 = std::max(0.0f, r0.z_max_exact - r0.z_min_exact);
  if (span0 > max_surf_thick) {
    cell.col_flags |= col_flags::kSolidObstacle;
    return;
  }

  const float gap = r1.z_min_exact - r0.z_max_exact;
  if (gap < tun_min) {
    // A grazing scan may return both faces of a roof and miss the floor.
    // Require a continuous measured air column before considering that case.
    if (prof.num_runs == 2 &&
        prof.contiguous_free_below_first_occ >= std::max(2, config.tunnel_min_free_voxels) &&
        prof.contiguous_free_below_first_occ * res_f >= tun_min) {
      cell.col_flags |= col_flags::kSplitRoofCandidate;
      cell.roof_z_min = r0.z_min_exact;
      return;
    }
    cell.col_flags |= col_flags::kSolidObstacle;
    return;
  }

  if (gap <= tun_max) {
    const int empty_voxels = r1.z_idx_bot - r0.z_idx_top - 1;
    const bool hollow_ok = (prof.free_count > 0)
                             ? (r0.free_above_to_next >= config.tunnel_min_free_voxels && empty_voxels >= 2)
                             : (empty_voxels >= 3);
    if (hollow_ok) {
      cell.col_flags |= (col_flags::kHasGround | col_flags::kHasTunnelRoof);
      cell.ground_z_min = r0.z_min_exact;
      cell.ground_z_max = r0.z_max_exact;
      cell.ground_z = 0.5f * (r0.z_min_exact + r0.z_max_exact);
      cell.roof_z_min = r1.z_min_exact;
      cell.tunnel_clearance = gap;
    } else {
      cell.col_flags |= col_flags::kSolidObstacle;
    }
    return;
  }

  // Overhead structure is higher than tunnel_clearance_max -> open navigable ground beneath.
  cell.col_flags |= col_flags::kHasGround;
  cell.ground_z_min = r0.z_min_exact;
  cell.ground_z_max = r0.z_max_exact;
  cell.ground_z = 0.5f * (r0.z_min_exact + r0.z_max_exact);
}

void ProjectionLayer::classifyColumnStage2(int x, int y, double now, const ProjectionLayerConfig & config)
{
  const int hash_id = hashIndexFromLocal(x, y);
  CellData & cell = cell_buffer_[static_cast<size_t>(hash_id)];
  const CellData previous = cell;
  cell.max_step_dz = 0.0f;
  cell.slope_deg = 0.0f;
  cell.plane_residual = 0.0f;

  CellType raw_type = CellType::UNKNOWN;
  TerrainType raw_terrain = TerrainType::UNKNOWN;
  ProjectionClassReason reason = ProjectionClassReason::INSUFFICIENT_OBSERVATION;

  const uint8_t flags = cell.col_flags;
  if (!(flags & col_flags::kObserved)) {
    raw_type = CellType::UNKNOWN;
    raw_terrain = TerrainType::UNKNOWN;
    reason = ProjectionClassReason::INSUFFICIENT_OBSERVATION;
  } else if (flags & col_flags::kSolidObstacle) {
    raw_type = CellType::OCCUPIED;
    raw_terrain = TerrainType::OBSTACLE;
    reason = ProjectionClassReason::TERRAIN_OBSTACLE;
  } else if (flags & col_flags::kSplitRoofCandidate) {
    // Require a continuous floor on all four sides and a matching, directly
    // observed tunnel. Only read Stage 1 data, never propagate inferences.
    float highest = -std::numeric_limits<float>::infinity();
    float lowest = std::numeric_limits<float>::infinity();
    bool supported = x > 0 && x + 1 < width_ && y > 0 && y + 1 < height_;
    bool adjacent_tunnel = false;
    if (supported) {
      constexpr int offsets[][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
      for (const auto & d : offsets) {
        const auto & neighbor = cell_buffer_[hashIndexFromLocal(x + d[0], y + d[1])];
        if (!(neighbor.col_flags & col_flags::kHasGround)) {
          supported = false;
          break;
        }
        highest = std::max(highest, neighbor.ground_z_max);
        lowest = std::min(lowest, neighbor.ground_z_min);
        if ((neighbor.col_flags & col_flags::kHasTunnelRoof) &&
            std::abs(neighbor.roof_z_min - cell.roof_z_min) < config.cliff_height_min) {
          adjacent_tunnel = true;
        }
      }
    }
    cell.tunnel_clearance = supported ? cell.roof_z_min - highest : 0.f;
    if (supported && adjacent_tunnel && highest - lowest < config.cliff_height_min &&
        cell.tunnel_clearance >= config.tunnel_clearance_min &&
        cell.tunnel_clearance <= config.tunnel_clearance_max) {
      raw_type = CellType::PASSABLE;
      raw_terrain = TerrainType::TUNNEL;
      reason = ProjectionClassReason::TERRAIN_TUNNEL;
    } else {
      raw_type = CellType::OCCUPIED;
      raw_terrain = TerrainType::OBSTACLE;
      reason = ProjectionClassReason::TERRAIN_OBSTACLE;
    }
  } else if (flags & col_flags::kHasFloatingRoof) {
    double z_sum = 0.0;
    int z_cnt = 0;
    const int r = std::clamp(config.plane_fit_radius, 1, 3);
    for (int dy = -r; dy <= r; ++dy) {
      const int ny = y + dy;
      if (ny < 0 || ny >= height_) {
        continue;
      }
      for (int dx = -r; dx <= r; ++dx) {
        const int nx = x + dx;
        if (nx < 0 || nx >= width_) {
          continue;
        }
        const CellData & nbr = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(nx, ny))];
        if (nbr.col_flags & col_flags::kHasGround) {
          z_sum += static_cast<double>(nbr.ground_z);
          ++z_cnt;
        }
      }
    }
    const float nbr_z = (z_cnt > 0) ? static_cast<float>(z_sum / static_cast<double>(z_cnt))
                                    : std::numeric_limits<float>::quiet_NaN();
    // Stage 2 can run again for an unchanged column after its neighbors disappear.
    // Reconstruct the measured lower bound, never feed back the previous fit.
    const float floor_z = z_cnt > 0 ? nbr_z : cell.min_free_z - 0.5f * static_cast<float>(resolution_);
    const float clearance = cell.roof_z_min - floor_z;
    cell.tunnel_clearance = clearance;
    if (z_cnt >= 1 && std::isfinite(cell.ground_z) &&
        std::abs(cell.ground_z - nbr_z) < static_cast<float>(config.cliff_height_min)) {
      // Thin surface sits flush with neighboring floor -> ground with stray free voxels below.
      raw_type = CellType::FREE;
      raw_terrain = TerrainType::FLAT_GROUND;
      reason = ProjectionClassReason::TERRAIN_FLAT;
    } else if (clearance < static_cast<float>(config.tunnel_clearance_min)) {
      raw_type = CellType::OCCUPIED;
      raw_terrain = TerrainType::OBSTACLE;
      reason = ProjectionClassReason::TERRAIN_OBSTACLE;
    } else if (clearance <= static_cast<float>(config.tunnel_clearance_max)) {
      raw_type = CellType::PASSABLE;
      raw_terrain = TerrainType::TUNNEL;
      reason = ProjectionClassReason::TERRAIN_TUNNEL;
    } else {
      raw_type = CellType::FREE;
      raw_terrain = TerrainType::FLAT_GROUND;
      reason = ProjectionClassReason::TERRAIN_FLAT;
    }
  } else if (flags & col_flags::kHasFreeOnly) {
    // Free-air columns remain navigable FREE; any cliff drop-off above them is marked
    // crisply on the elevated kHasGround rim cell itself (avoids 5 cm outward corridor shrinkage).
    raw_type = CellType::FREE;
    raw_terrain = TerrainType::FLAT_GROUND;
    reason = ProjectionClassReason::EMPTY_COLUMN;
  } else if (flags & col_flags::kHasGround) {
    const float zc = cell.ground_z;
    const float z_span = std::max(0.0f, cell.ground_z_max - cell.ground_z_min);
    const float res_f = static_cast<float>(resolution_);
    const float diag_f = res_f * 1.41421356f;
    const float cliff_min = static_cast<float>(config.cliff_height_min);
    const float slope_max_tan = static_cast<float>(std::tan(config.slope_max_deg * kDegToRad));
    const float drop_thresh = static_cast<float>(config.cliff_height_min + config.cliff_free_air_margin);

    bool is_cliff = false;
    float max_step_dz = 0.0f;
    int ground_nbr_8 = 0;

    // (A) Direct 8-neighbor 5 cm cliff/step & negative drop-off check.
    // Use signed drop (zc - nbr.ground_z) so only the elevated rim/lip cell is marked
    // CLIFF_EDGE (1-cell exact boundary, preventing outward shrinkage of narrow corridors
    // and wall-foot halos onto adjacent flat floor).
    for (int dy = -1; dy <= 1; ++dy) {
      const int ny = y + dy;
      if (ny < 0 || ny >= height_) {
        continue;
      }
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const int nx = x + dx;
        if (nx < 0 || nx >= width_) {
          continue;
        }
        const CellData & nbr = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(nx, ny))];
        if (nbr.col_flags & col_flags::kHasGround) {
          ++ground_nbr_8;
          const float dz_drop = zc - nbr.ground_z;
          const float dz_abs = std::abs(dz_drop);
          if (dz_abs > max_step_dz) {
            max_step_dz = dz_abs;
          }
          const float d_xy = (dx == 0 || dy == 0) ? res_f : diag_f;
          if (dz_drop >= cliff_min && dz_drop > d_xy * slope_max_tan) {
            is_cliff = true;
          }
        } else if (config.cliff_shadow_check && (dx == 0 || dy == 0) &&
                   (nbr.col_flags & col_flags::kHasFreeOnly) && std::isfinite(nbr.min_free_z)) {
          if (zc - nbr.min_free_z >= drop_thresh) {
            is_cliff = true;
            max_step_dz = std::max(max_step_dz, zc - nbr.min_free_z);
          }
        }
      }
    }

    // (B) 1-cell shadow-bridge 5 cm cliff check along cardinal axes (elevated rim -> lower floor)
    if (config.cliff_shadow_check && !is_cliff) {
      static constexpr int kCard[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
      const float d2 = 2.0f * res_f;
      for (const auto & dir : kCard) {
        const int mx1 = x + dir[0];
        const int my1 = y + dir[1];
        const int mx2 = x + 2 * dir[0];
        const int my2 = y + 2 * dir[1];
        if (mx2 < 0 || my2 < 0 || mx2 >= width_ || my2 >= height_) {
          continue;
        }
        const CellData & mid = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(mx1, my1))];
        if (mid.col_flags & col_flags::kHasGround) {
          continue;
        }
        const CellData & far = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(mx2, my2))];
        if (!(far.col_flags & col_flags::kHasGround)) {
          continue;
        }
        const float dz2_drop = zc - far.ground_z;
        if (dz2_drop >= cliff_min) {
          if (dz2_drop > d2 * slope_max_tan) {
            is_cliff = true;
            max_step_dz = std::max(max_step_dz, dz2_drop);
            break;
          }
          const int ox = x - dir[0];
          const int oy = y - dir[1];
          if (ox >= 0 && oy >= 0 && ox < width_ && oy < height_) {
            const CellData & opp = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(ox, oy))];
            if ((opp.col_flags & col_flags::kHasGround) && std::abs(zc - opp.ground_z) < 0.012f) {
              is_cliff = true;
              max_step_dz = std::max(max_step_dz, dz2_drop);
              break;
            }
          }
        }
      }
    }

    cell.max_step_dz = max_step_dz;

    // Fast path for provably flat interior ground cells (skips 5x5 plane fit & atan).
    const float flat_fast_dz =
      static_cast<float>(res_f * std::tan(config.flat_slope_max_deg * kDegToRad) * 0.6);
    if (!is_cliff && ground_nbr_8 >= 3 && max_step_dz <= flat_fast_dz && z_span < 0.025f) {
      cell.slope_deg = 0.0f;
      cell.plane_residual = 0.0f;
      if (flags & col_flags::kHasTunnelRoof) {
        raw_type = CellType::PASSABLE;
        raw_terrain = TerrainType::TUNNEL;
        reason = ProjectionClassReason::TERRAIN_TUNNEL;
      } else {
        raw_type = CellType::FREE;
        raw_terrain = TerrainType::FLAT_GROUND;
        reason = ProjectionClassReason::TERRAIN_FLAT;
      }
      cell.raw_reason = reason;
      applyTemporalPolicy(cell, previous, raw_type, raw_terrain, now, config);
      return;
    }

    // (C) Local cliff-aware closed-form plane fit (z - zc = a*u + b*v + c0)
    const int rad = std::clamp(config.plane_fit_radius, 1, 3);
    float pts_u[49];
    float pts_v[49];
    float pts_w[49];
    int n_pts = 0;

    double s_uu = 0.0, s_uv = 0.0, s_vv = 0.0;
    double s_u = 0.0, s_v = 0.0;
    double s_uw = 0.0, s_vw = 0.0, s_w = 0.0;

    for (int dy = -rad; dy <= rad; ++dy) {
      const int ny = y + dy;
      if (ny < 0 || ny >= height_) {
        continue;
      }
      for (int dx = -rad; dx <= rad; ++dx) {
        const int nx = x + dx;
        if (nx < 0 || nx >= width_) {
          continue;
        }
        const CellData & nbr = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(nx, ny))];
        if (!(nbr.col_flags & col_flags::kHasGround)) {
          continue;
        }
        const float w = nbr.ground_z - zc;
        if (std::abs(w) > 0.25f) {
          continue;
        }
        // Prevent plane fit from bleeding across a cliff/curb/wall-foot step at any radius.
        if (dx != 0 || dy != 0) {
          if (std::abs(dx) <= 1 && std::abs(dy) <= 1) {
            const float d_xy = (dx == 0 || dy == 0) ? res_f : diag_f;
            if (std::abs(w) >= cliff_min && std::abs(w) > d_xy * slope_max_tan) {
              continue;
            }
          } else {
            const int step_x = (dx > 0) ? 1 : (dx < 0 ? -1 : 0);
            const int step_y = (dy > 0) ? 1 : (dy < 0 ? -1 : 0);
            const CellData & mid =
              cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x + step_x, y + step_y))];
            if (!(mid.col_flags & col_flags::kHasGround)) {
              continue;
            }
            if (std::abs(mid.ground_z - zc) >= cliff_min ||
                std::abs(nbr.ground_z - mid.ground_z) >= cliff_min) {
              continue;
            }
          }
        }
        const float u = static_cast<float>(dx) * res_f;
        const float v = static_cast<float>(dy) * res_f;
        pts_u[n_pts] = u;
        pts_v[n_pts] = v;
        pts_w[n_pts] = w;
        ++n_pts;

        const double ud = static_cast<double>(u);
        const double vd = static_cast<double>(v);
        const double wd = static_cast<double>(w);
        s_uu += ud * ud;
        s_uv += ud * vd;
        s_vv += vd * vd;
        s_u += ud;
        s_v += vd;
        s_uw += ud * wd;
        s_vw += vd * wd;
        s_w += wd;
      }
    }

    bool plane_valid = false;
    float slope_tan = 0.0f;
    float slope_deg = 0.0f;
    float rmse = 0.0f;

    if (n_pts >= config.plane_fit_min_neighbors) {
      double a = 0.0, b = 0.0, c0 = 0.0;
      if (solveSymmetric3x3(
            s_uu, s_uv, s_u, s_vv, s_v, static_cast<double>(n_pts), s_uw, s_vw, s_w, a, b, c0)) {
        slope_tan = static_cast<float>(std::hypot(a, b));
        slope_deg = static_cast<float>(std::atan(static_cast<double>(slope_tan)) * kRadToDeg);
        double sq_err = 0.0;
        for (int i = 0; i < n_pts; ++i) {
          const double pred = a * static_cast<double>(pts_u[i]) + b * static_cast<double>(pts_v[i]) + c0;
          const double err = pred - static_cast<double>(pts_w[i]);
          sq_err += err * err;
        }
        rmse = static_cast<float>(std::sqrt(sq_err / static_cast<double>(n_pts)));
        plane_valid = true;
      }
    }

    cell.slope_deg = slope_deg;
    cell.plane_residual = rmse;

    // (D) Intra-column 5 cm vertical step / curb check
    const float intra_thresh = std::max(cliff_min, res_f * slope_tan + 0.025f);
    if (!is_cliff && z_span >= intra_thresh) {
      is_cliff = true;
      cell.max_step_dz = std::max(cell.max_step_dz, z_span);
    }

    // (E) Final terrain classification
    if (is_cliff) {
      raw_type = CellType::OCCUPIED;
      raw_terrain = TerrainType::CLIFF_EDGE;
      reason = ProjectionClassReason::TERRAIN_CLIFF_EDGE;
    } else if (plane_valid && slope_deg > static_cast<float>(config.slope_max_deg)) {
      raw_type = CellType::OCCUPIED;
      raw_terrain = TerrainType::OBSTACLE;
      reason = ProjectionClassReason::TERRAIN_OBSTACLE;
    } else if (plane_valid && rmse > static_cast<float>(config.slope_residual_max)) {
      raw_type = CellType::OCCUPIED;
      raw_terrain = TerrainType::OBSTACLE;
      reason = ProjectionClassReason::TERRAIN_OBSTACLE;
    } else if (flags & col_flags::kHasTunnelRoof) {
      raw_type = CellType::PASSABLE;
      raw_terrain = TerrainType::TUNNEL;
      reason = ProjectionClassReason::TERRAIN_TUNNEL;
    } else if (plane_valid && slope_deg > static_cast<float>(config.flat_slope_max_deg)) {
      raw_type = CellType::PASSABLE;
      raw_terrain = TerrainType::SLOPE;
      reason = ProjectionClassReason::TERRAIN_SLOPE;
    } else {
      raw_type = CellType::FREE;
      raw_terrain = TerrainType::FLAT_GROUND;
      reason = ProjectionClassReason::TERRAIN_FLAT;
    }
  } else {
    raw_type = CellType::OCCUPIED;
    raw_terrain = TerrainType::OBSTACLE;
    reason = ProjectionClassReason::AMBIGUOUS_OCCUPIED;
  }

  cell.raw_reason = reason;
  applyTemporalPolicy(cell, previous, raw_type, raw_terrain, now, config);
}

void ProjectionLayer::updateFullTerrain3D(int width,
  int height,
  double resolution,
  const Eigen::Vector2d & origin,
  double now,
  const ProjectionLayerConfig & config,
  const ProfileScanner & scanner,
  ProjectionUpdateStats * stats)
{
  const auto full_start = std::chrono::steady_clock::now();
  if (width <= 0 || height <= 0 || resolution <= 0.0 || !scanner) {
    width_ = 0;
    height_ = 0;
    resolution_ = 0.0;
    cells_.clear();
    values_.clear();
    mask_.clear();
    if (stats) {
      stats->update_full_time_ms = elapsedMs(full_start);
    }
    return;
  }

  if (!initialized_) {
    const Eigen::Vector2i min_id(static_cast<int>(std::llround(origin.x() / resolution)),
      static_cast<int>(std::llround(origin.y() / resolution)));
    syncSlidingWindow(width, height, resolution, min_id, origin, config);
  }
  if (!matchesGeometry(width, height, resolution, origin)) {
    throw std::invalid_argument("ProjectionLayer::updateFullTerrain3D called with unsynchronized geometry");
  }
  current_config_ = config;

  // Stage 1: Per-column contiguous 3D vertical run extraction (bounded to 4 threads)
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(4) if (height_ * width_ >= 16384)
#endif
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      extractColumnStage1(x, y, config, scanner);
    }
  }

  // Stage 2: 3D neighborhood plane fit, slope, tunnel, and 5 cm cliff segmentation
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(4) if (height_ * width_ >= 16384)
#endif
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      classifyColumnStage2(x, y, now, config);
    }
  }

  const auto filter_start = std::chrono::steady_clock::now();
  double view_time_ms = 0.0;
  filterMask(config, nullptr, &view_time_ms);
  view_rebuild_required_ = false;
  if (stats) {
    stats->mask_filter_time_ms += std::max(0.0, elapsedMs(filter_start) - view_time_ms);
    stats->value_mask_time_ms += view_time_ms;
    stats->update_full_time_ms += elapsedMs(full_start);
    collectClassificationStats(cells_, stats);
  }
}

void ProjectionLayer::updateDirtyTerrain3D(int width,
  int height,
  double resolution,
  const Eigen::Vector2d & origin,
  double now,
  const ProjectionLayerConfig & config,
  const ProfileScanner & scanner,
  const std::vector<int> & dirty_columns,
  bool force_full_refresh,
  ProjectionUpdateStats * stats)
{
  const auto dirty_start = std::chrono::steady_clock::now();
  const bool geometry_changed = !matchesGeometry(width, height, resolution, origin);
  if (force_full_refresh || geometry_changed || cells_.empty()) {
    updateFullTerrain3D(width, height, resolution, origin, now, config, scanner, stats);
    return;
  }

  current_config_ = config;
  if (dirty_columns.empty()) {
    if (stats) {
      stats->update_dirty_time_ms += elapsedMs(dirty_start);
      collectClassificationStats(cells_, stats);
    }
    return;
  }

  const size_t expected = static_cast<size_t>(width_) * static_cast<size_t>(height_);
  if (scratch_dirty_mask_.size() != expected) {
    scratch_dirty_mask_.assign(expected, 0U);
  }

  // Stage 1: Rescan only dirty columns
  scratch_expanded_indices_.clear();
  std::vector<int> unique_stage1;
  unique_stage1.reserve(dirty_columns.size());
  for (const int col_id : dirty_columns) {
    if (col_id < 0 || col_id >= static_cast<int>(expected)) {
      continue;
    }
    if (!scratch_dirty_mask_[static_cast<size_t>(col_id)]) {
      scratch_dirty_mask_[static_cast<size_t>(col_id)] = 1U;
      unique_stage1.push_back(col_id);
    }
  }
  for (const int col_id : unique_stage1) {
    scratch_dirty_mask_[static_cast<size_t>(col_id)] = 0U;
    extractColumnStage1(col_id % width_, col_id / width_, config, scanner);
  }

  // Expand by Stage-2 neighborhood radius so incremental updates match full refresh identically.
  const int stage2_rad = std::max(2, std::clamp(config.plane_fit_radius, 1, 3));
  for (const int col_id : unique_stage1) {
    const int cx = col_id % width_;
    const int cy = col_id / width_;
    const int y0 = std::max(0, cy - stage2_rad);
    const int y1 = std::min(height_ - 1, cy + stage2_rad);
    const int x0 = std::max(0, cx - stage2_rad);
    const int x1 = std::min(width_ - 1, cx + stage2_rad);
    for (int ny = y0; ny <= y1; ++ny) {
      const int row = ny * width_;
      for (int nx = x0; nx <= x1; ++nx) {
        const int nidx = row + nx;
        if (!scratch_dirty_mask_[static_cast<size_t>(nidx)]) {
          scratch_dirty_mask_[static_cast<size_t>(nidx)] = 1U;
          scratch_expanded_indices_.push_back(nidx);
        }
      }
    }
  }
  for (const int idx : scratch_expanded_indices_) {
    scratch_dirty_mask_[static_cast<size_t>(idx)] = 0U;
    classifyColumnStage2(idx % width_, idx / width_, now, config);
  }

  const auto filter_start = std::chrono::steady_clock::now();
  double view_time_ms = 0.0;
  filterMask(config, view_rebuild_required_ ? nullptr : &scratch_expanded_indices_, &view_time_ms);
  view_rebuild_required_ = false;
  if (stats) {
    stats->mask_filter_time_ms += std::max(0.0, elapsedMs(filter_start) - view_time_ms);
    stats->value_mask_time_ms += view_time_ms;
    stats->update_dirty_time_ms += elapsedMs(dirty_start);
    collectClassificationStats(cells_, stats);
  }
}

bool ProjectionLayer::matchesGeometry(
  int width, int height, double resolution, const Eigen::Vector2d & origin) const
{
  return width_ == width && height_ == height &&
         cells_.size() == static_cast<size_t>(width) * static_cast<size_t>(height) &&
         std::abs(resolution_ - resolution) <= 1.0e-9 && (origin_ - origin).norm() <= 1.0e-9;
}

void ProjectionLayer::applyValueAndMask(CellData & cell, const ProjectionLayerConfig & config)
{
  // value is a cost/debug layer; mask is the 2D ESDF source, where 0 is obstacle and 1 is free.
  switch (cell.type) {
  case CellType::UNKNOWN:
    cell.value = config.unknown_as_occupied ? 254U : 255U;
    cell.mask = config.unknown_as_occupied ? 0U : 1U;
    cell.traversable = config.unknown_as_occupied ? 0U : 1U;
    break;
  case CellType::FREE:
    cell.value = 0U;
    cell.mask = 1U;
    cell.traversable = 1U;
    break;
  case CellType::PASSABLE:
    if (config.passable_as_free) {
      cell.value = 0U;
    } else if (config.terrain_seg_enable) {
      if (cell.terrain == TerrainType::SLOPE) {
        cell.value = config.slope_cost;
      } else if (cell.terrain == TerrainType::TUNNEL) {
        cell.value = config.tunnel_cost;
      } else {
        cell.value = config.passable_cost;
      }
    } else {
      cell.value = config.passable_cost;
    }
    cell.mask = 1U;
    cell.traversable = 1U;
    break;
  case CellType::OCCUPIED:
    cell.value = 254U;
    cell.mask = 0U;
    cell.traversable = 0U;
    break;
  }
}

void ProjectionLayer::collectClassificationStats(
  const std::vector<CellData> & cells, ProjectionUpdateStats * stats)
{
  if (!stats) {
    return;
  }
  stats->thin_surface_count = 0.0;
  stats->vertical_wall_count = 0.0;
  stats->hollow_tunnel_count = 0.0;
  stats->ambiguous_occupied_count = 0.0;
  stats->empty_column_count = 0.0;
  stats->insufficient_observation_count = 0.0;
  stats->terrain_flat_count = 0.0;
  stats->terrain_slope_count = 0.0;
  stats->terrain_tunnel_count = 0.0;
  stats->terrain_cliff_count = 0.0;
  stats->terrain_obstacle_count = 0.0;

  for (const auto & cell : cells) {
    switch (cell.raw_reason) {
    case ProjectionClassReason::INSUFFICIENT_OBSERVATION:
      stats->insufficient_observation_count += 1.0;
      break;
    case ProjectionClassReason::EMPTY_COLUMN:
      stats->empty_column_count += 1.0;
      break;
    case ProjectionClassReason::THIN_SURFACE:
      stats->thin_surface_count += 1.0;
      break;
    case ProjectionClassReason::SOLID_VERTICAL_WALL:
      stats->vertical_wall_count += 1.0;
      break;
    case ProjectionClassReason::HOLLOW_TUNNEL:
      stats->hollow_tunnel_count += 1.0;
      break;
    case ProjectionClassReason::AMBIGUOUS_OCCUPIED:
      stats->ambiguous_occupied_count += 1.0;
      break;
    case ProjectionClassReason::TERRAIN_FLAT:
      stats->thin_surface_count += 1.0;
      stats->terrain_flat_count += 1.0;
      break;
    case ProjectionClassReason::TERRAIN_SLOPE:
      stats->thin_surface_count += 1.0;
      stats->terrain_slope_count += 1.0;
      break;
    case ProjectionClassReason::TERRAIN_TUNNEL:
      stats->hollow_tunnel_count += 1.0;
      stats->terrain_tunnel_count += 1.0;
      break;
    case ProjectionClassReason::TERRAIN_CLIFF_EDGE:
      stats->vertical_wall_count += 1.0;
      stats->terrain_cliff_count += 1.0;
      break;
    case ProjectionClassReason::TERRAIN_OBSTACLE:
      stats->vertical_wall_count += 1.0;
      stats->terrain_obstacle_count += 1.0;
      break;
    }
  }
}

void ProjectionLayer::applyTemporalPolicy(CellData & cell,
  const CellData & previous,
  CellType raw_type,
  TerrainType raw_terrain,
  double now,
  const ProjectionLayerConfig & config)
{
  cell.raw_type = raw_type;
  cell.raw_terrain = raw_terrain;
  cell.base_type = previous.base_type;
  cell.pending_type = previous.pending_type;
  cell.pending_count = previous.pending_count;
  cell.occupied_clear_deadline = previous.occupied_clear_deadline;

  const bool hold_active = previous.occupied_clear_deadline > 0.0;
  if (raw_type == CellType::OCCUPIED) {
    cell.base_type = CellType::OCCUPIED;
    cell.occupied_clear_deadline = 0.0;
    cell.pending_type = CellType::OCCUPIED;
    cell.pending_count = 0U;
    cell.terrain = raw_terrain;
  } else if (config.obstacle_hold_time > 0.0 && (previous.raw_type == CellType::OCCUPIED || hold_active)) {
    if (!hold_active) {
      cell.occupied_clear_deadline = now + config.obstacle_hold_time;
    }
    if (now < cell.occupied_clear_deadline) {
      cell.base_type = CellType::OCCUPIED;
      cell.pending_type = raw_type;
      cell.pending_count = 0U;
      cell.terrain = previous.terrain;
    } else {
      cell.base_type = raw_type;
      cell.occupied_clear_deadline = 0.0;
      cell.pending_type = raw_type;
      cell.pending_count = 0U;
      cell.terrain = raw_terrain;
    }
  } else {
    cell.occupied_clear_deadline = 0.0;
    cell.base_type = applyHysteresis(cell, raw_type, config);
    cell.terrain = (cell.base_type == raw_type) ? raw_terrain : previous.terrain;
  }
  cell.type = cell.base_type;
  cell.hole_filled = false;
}

void ProjectionLayer::updateOneCell(
  int x, int y, double now, const ProjectionLayerConfig & config, const ColumnScanner & scanner)
{
  const ColumnStats stats = scanner(x, y);
  const int hash_id = hashIndexFromLocal(x, y);
  const CellData previous = cell_buffer_[static_cast<size_t>(hash_id)];

  CellData cell;
  cell.last_hit_time = stats.last_hit_time;
  cell.foreground_last_hit_time = previous.foreground_last_hit_time;
  cell.last_update_time = stats.last_update_time;
  const CellType raw_type = classifyCellLegacy(stats, cell, config, resolution_);
  applyTemporalPolicy(cell, previous, raw_type, cell.raw_terrain, now, config);
  cell_buffer_[static_cast<size_t>(hash_id)] = cell;
}

void ProjectionLayer::refreshHitTime(int x, int y, double stamp)
{
  if (x < 0 || y < 0 || x >= width_ || y >= height_) {
    return;
  }
  auto & stored = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x, y))];
  auto & view = cells_[static_cast<size_t>(y) * width_ + x];
  stored.last_hit_time = stored.last_update_time = stamp;
  view.last_hit_time = view.last_update_time = stamp;
}

void ProjectionLayer::refreshForegroundHitTime(int x, int y, double stamp)
{
  cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x, y))].foreground_last_hit_time = stamp;
  cells_[static_cast<size_t>(y) * width_ + x].foreground_last_hit_time = stamp;
}

bool ProjectionLayer::advanceObstacleClearance(double now, const ProjectionLayerConfig & config)
{
  if (config.obstacle_hold_time <= 0.0) {
    return false;
  }
  std::vector<int> changed_indices;
  for (size_t hash_id = 0; hash_id < cell_buffer_.size(); ++hash_id) {
    auto & cell = cell_buffer_[hash_id];
    if (cell.occupied_clear_deadline <= 0.0 || now < cell.occupied_clear_deadline) {
      continue;
    }
    cell.occupied_clear_deadline = 0.0;
    if (cell.raw_type == CellType::OCCUPIED || cell.base_type != CellType::OCCUPIED) {
      continue;
    }
    cell.base_type = cell.raw_type;
    cell.terrain = cell.raw_terrain;
    cell.pending_type = cell.raw_type;
    cell.pending_count = 0U;
    Vec3i global_id;
    hashIdToGlobalIndex(static_cast<int>(hash_id), global_id);
    const int x = global_id.x() - local_map_bound_min_i_.x();
    const int y = global_id.y() - local_map_bound_min_i_.y();
    if (x >= 0 && y >= 0 && x < width_ && y < height_) {
      changed_indices.push_back(y * width_ + x);
    }
  }
  if (!changed_indices.empty()) {
    filterMask(config, &changed_indices);
  }
  return !changed_indices.empty();
}

CellType ProjectionLayer::applyHysteresis(
  CellData & cell, CellType raw_type, const ProjectionLayerConfig & config)
{
  if (!config.hysteresis_en || config.hysteresis_count <= 0 || cell.base_type == CellType::UNKNOWN ||
      raw_type == CellType::OCCUPIED) {
    cell.base_type = raw_type;
    cell.pending_type = raw_type;
    cell.pending_count = 0U;
    return cell.base_type;
  }

  if (raw_type == cell.base_type) {
    cell.pending_type = raw_type;
    cell.pending_count = 0U;
    return cell.base_type;
  }

  if (cell.base_type == CellType::OCCUPIED && raw_type != CellType::OCCUPIED) {
    if (cell.pending_type != raw_type) {
      cell.pending_type = raw_type;
      cell.pending_count = 1U;
    } else {
      cell.pending_count = static_cast<uint8_t>(std::min<int>(255, cell.pending_count + 1));
    }
    if (cell.pending_count >= static_cast<uint8_t>(config.hysteresis_count)) {
      cell.base_type = raw_type;
      cell.pending_count = 0U;
    }
    return cell.base_type;
  }

  cell.base_type = raw_type;
  cell.pending_type = raw_type;
  cell.pending_count = 0U;
  return cell.base_type;
}

void ProjectionLayer::filterMask(
  const ProjectionLayerConfig & config, const std::vector<int> * base_dirty_indices, double * view_time_ms)
{
  if (width_ <= 0 || height_ <= 0 || cell_buffer_.empty()) {
    return;
  }

  const size_t expected = static_cast<size_t>(width_) * static_cast<size_t>(height_);
  scratch_filter_affected_.clear();

  if (base_dirty_indices) {
    constexpr int kFilterInfluenceRadius = 2;
    if (scratch_dirty_mask_.size() != expected) {
      scratch_dirty_mask_.assign(expected, 0U);
    }
    scratch_filter_affected_.reserve(std::min(expected, base_dirty_indices->size() * 25U));
    for (const int view_id : *base_dirty_indices) {
      if (view_id < 0 || view_id >= static_cast<int>(expected)) {
        continue;
      }
      const int cx = view_id % width_;
      const int cy = view_id / width_;
      const int y0 = std::max(0, cy - kFilterInfluenceRadius);
      const int y1 = std::min(height_ - 1, cy + kFilterInfluenceRadius);
      const int x0 = std::max(0, cx - kFilterInfluenceRadius);
      const int x1 = std::min(width_ - 1, cx + kFilterInfluenceRadius);
      for (int ny = y0; ny <= y1; ++ny) {
        const int row = ny * width_;
        for (int nx = x0; nx <= x1; ++nx) {
          const int nidx = row + nx;
          if (scratch_dirty_mask_[static_cast<size_t>(nidx)] == 0U) {
            scratch_dirty_mask_[static_cast<size_t>(nidx)] = 1U;
            scratch_filter_affected_.push_back(nidx);
          }
        }
      }
    }
    for (const int idx : scratch_filter_affected_) {
      scratch_dirty_mask_[static_cast<size_t>(idx)] = 0U;
    }
  } else {
    scratch_filter_affected_.resize(expected);
    for (size_t i = 0; i < expected; ++i) {
      scratch_filter_affected_[i] = static_cast<int>(i);
    }
  }

  if (config.mask_filter_en) {
    fillMask(config, scratch_filter_affected_);
    denoiseMask(config, scratch_filter_affected_);
  } else {
    for (const int view_id : scratch_filter_affected_) {
      const int x = view_id % width_;
      const int y = view_id / width_;
      CellData & cell = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x, y))];
      cell.hole_filled = false;
      cell.type = cell.base_type;
    }
  }

  const auto view_start = std::chrono::steady_clock::now();
  if (base_dirty_indices) {
    for (const int view_id : scratch_filter_affected_) {
      updateView(view_id, config);
    }
  } else {
    rebuildViews(config);
  }
  if (view_time_ms) {
    *view_time_ms += elapsedMs(view_start);
  }
}

void ProjectionLayer::fillMask(
  const ProjectionLayerConfig & config, const std::vector<int> & candidate_indices)
{
  for (const int view_id : candidate_indices) {
    const int x = view_id % width_;
    const int y = view_id / width_;
    CellData & cell = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x, y))];
    cell.hole_filled = false;
    if (x <= 0 || y <= 0 || x >= width_ - 1 || y >= height_ - 1 ||
        (cell.base_type != CellType::UNKNOWN && cell.base_type != CellType::FREE)) {
      continue;
    }

    int occupied_neighbors = 0;
    for (int dy = -1; dy <= 1; ++dy) {
      const int ry = ring_y_[static_cast<size_t>(y + dy)];
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const int h = ring_x_[static_cast<size_t>(x + dx)] * height_ + ry;
        if (cell_buffer_[static_cast<size_t>(h)].base_type == CellType::OCCUPIED) {
          ++occupied_neighbors;
        }
      }
    }
    cell.hole_filled = occupied_neighbors >= config.fill_occ_min;
  }
}

void ProjectionLayer::denoiseMask(
  const ProjectionLayerConfig & config, const std::vector<int> & candidate_indices)
{
  for (const int view_id : candidate_indices) {
    const int x = view_id % width_;
    const int y = view_id / width_;
    CellData & cell = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x, y))];
    const CellType filled_type = cell.hole_filled ? CellType::OCCUPIED : cell.base_type;
    cell.type = filled_type;
    if (filled_type != CellType::OCCUPIED || x <= 0 || y <= 0 || x >= width_ - 1 || y >= height_ - 1) {
      continue;
    }

    int occupied_neighbors = 0;
    for (int dy = -1; dy <= 1; ++dy) {
      const int ry = ring_y_[static_cast<size_t>(y + dy)];
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const int h = ring_x_[static_cast<size_t>(x + dx)] * height_ + ry;
        const CellData & neighbor = cell_buffer_[static_cast<size_t>(h)];
        if (neighbor.base_type == CellType::OCCUPIED || neighbor.hole_filled) {
          ++occupied_neighbors;
        }
      }
    }
    if (occupied_neighbors <= config.denoise_occ_max) {
      cell.type = CellType::UNKNOWN;
    }
  }
}

void ProjectionLayer::updateView(int view_id, const ProjectionLayerConfig & config)
{
  const int x = view_id % width_;
  const int y = view_id / width_;
  const size_t view_index = static_cast<size_t>(view_id);
  CellData & stored = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x, y))];
  applyValueAndMask(stored, config);
  cells_[view_index] = stored;
  values_[view_index] = stored.value;
  mask_[view_index] = stored.mask;
}

void ProjectionLayer::rebuildViews(const ProjectionLayerConfig & config)
{
  const size_t expected =
    static_cast<size_t>(std::max(0, width_)) * static_cast<size_t>(std::max(0, height_));
  cells_.resize(expected);
  values_.resize(expected);
  mask_.resize(expected);
  for (int y = 0; y < height_; ++y) {
    const int ry = ring_y_[static_cast<size_t>(y)];
    const size_t row = static_cast<size_t>(y) * static_cast<size_t>(width_);
    for (int x = 0; x < width_; ++x) {
      const size_t view_idx = row + static_cast<size_t>(x);
      CellData & stored = cell_buffer_[static_cast<size_t>(ring_x_[static_cast<size_t>(x)] * height_ + ry)];
      applyValueAndMask(stored, config);
      cells_[view_idx] = stored;
      values_[view_idx] = stored.value;
      mask_[view_idx] = stored.mask;
    }
  }
}

void ProjectionLayer::resetLocalMap()
{
  slide_dirty_hash_ids_.clear();
  for (size_t i = 0; i < cell_buffer_.size(); ++i) {
    CellData cell;
    applyValueAndMask(cell, current_config_);
    cell_buffer_[i] = cell;
    slide_dirty_hash_ids_.push_back(static_cast<int>(i));
  }
}

void ProjectionLayer::resetCell(const int & hash_id)
{
  if (hash_id < 0 || hash_id >= static_cast<int>(cell_buffer_.size())) {
    return;
  }
  CellData cell;
  applyValueAndMask(cell, current_config_);
  cell_buffer_[static_cast<size_t>(hash_id)] = cell;
  slide_dirty_hash_ids_.push_back(hash_id);
}

}  // namespace rog_map
