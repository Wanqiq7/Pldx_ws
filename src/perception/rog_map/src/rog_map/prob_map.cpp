/**
 * This file is part of ROG-Map
 *
 * Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong, <mars.hku.hk>
 * Developed by Yunfan REN <renyf at connect dot hku dot hk>
 * for more information see <https://github.com/hku-mars/ROG-Map>.
 * If you use this code, please cite the respective publications as
 * listed on the above website.
 *
 * ROG-Map is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * ROG-Map is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with ROG-Map. If not, see <http://www.gnu.org/licenses/>.
 */

#include <rog_map/prob_map.h>
#include <rog_map/rog_map_core/point_index.hpp>

#include <algorithm>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#ifdef _OPENMP
#include <omp.h>
#endif

using namespace rog_map;
using namespace super_utils;

namespace {

inline double elapsedMs(const std::chrono::steady_clock::time_point & start)
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

inline int posAxisToGlobalIndex(double pos, double res_inv) noexcept
{
#ifdef ORIGIN_AT_CENTER
  return static_cast<int>(res_inv * pos + ((pos > 0.0) ? 0.5 : (pos < 0.0 ? -0.5 : 0.0)));
#else
  return static_cast<int>(std::floor(pos * res_inv));
#endif
}

inline float nextVoxelBoundaryF(int idx, int step, float res) noexcept
{
#ifdef ORIGIN_AT_CENTER
  return (static_cast<float>(idx) + 0.5f * static_cast<float>(step)) * res;
#else
  return static_cast<float>(step > 0 ? idx + 1 : idx) * res;
#endif
}

inline double nextVoxelBoundary(int idx, int step, double res) noexcept
{
#ifdef ORIGIN_AT_CENTER
  return (static_cast<double>(idx) + 0.5 * static_cast<double>(step)) * res;
#else
  return static_cast<double>(step > 0 ? idx + 1 : idx) * res;
#endif
}

inline bool clipSegmentToBox(const Vec3f & origin,
  const Vec3f & target,
  const Vec3f & box_min,
  const Vec3f & box_max,
  Vec3f & clipped_out) noexcept
{
  const double dx = target.x() - origin.x();
  const double dy = target.y() - origin.y();
  const double dz = target.z() - origin.z();
  double t_max = 1.0;

  auto clipAxis = [&](double o, double d, double bmin, double bmax) {
    if (std::abs(d) <= 1.0e-12) {
      return;
    }
    if (d > 0.0) {
      const double t = (bmax - o) / d;
      if (t >= 0.0 && t < t_max) {
        t_max = t;
      }
    } else {
      const double t = (bmin - o) / d;
      if (t >= 0.0 && t < t_max) {
        t_max = t;
      }
    }
  };

  clipAxis(origin.x(), dx, box_min.x(), box_max.x());
  clipAxis(origin.y(), dy, box_min.y(), box_max.y());
  clipAxis(origin.z(), dz, box_min.z(), box_max.z());

  if (t_max < 1.0) {
    const double t_safe = std::max(0.0, t_max - 1.0e-4);
    clipped_out.x() = origin.x() + t_safe * dx;
    clipped_out.y() = origin.y() + t_safe * dy;
    clipped_out.z() = origin.z() + t_safe * dz;
    return true;
  }
  return false;
}

}  // namespace

void ProbMap::initProbMap()
{
  initSlidingMap(cfg_.half_map_size_i,
    cfg_.resolution,
    cfg_.map_sliding_en,
    cfg_.map_sliding_thresh,
    cfg_.fix_map_origin);

  if (cfg_.inflation_enable && cfg_.inflation_step > 0) {
    inf_map_ = std::make_shared<InfMap>(cfg_);
  } else {
    inf_map_.reset();
  }

  if (cfg_.frontier_extraction_en) {
    fcnt_map_ = std::make_shared<FreeCntMap>(cfg_.half_map_size_i + Vec3i::Constant(2),
      cfg_.resolution,
      cfg_.map_sliding_en,
      cfg_.map_sliding_thresh,
      cfg_.fix_map_origin);
  }

  if (cfg_.esdf_en) {
    esdf_map_ = std::make_shared<ESDFMap>();
    esdf_map_->initESDFMap(cfg_.half_map_size_i,
      cfg_.resolution,
      cfg_.esdf_resolution,
      cfg_.esdf_local_update_box,
      cfg_.map_sliding_en,
      cfg_.map_sliding_thresh,
      cfg_.fix_map_origin,
      cfg_.unk_thresh);
  }

  posToGlobalIndex(cfg_.virtual_ceil_height, sc_.virtual_ceil_height_id_g);
  posToGlobalIndex(cfg_.virtual_ground_height, sc_.virtual_ground_height_id_g);

  cfg_.virtual_ceil_height = sc_.virtual_ceil_height_id_g * cfg_.resolution;
  cfg_.virtual_ground_height = sc_.virtual_ground_height_id_g * cfg_.resolution;

  cout << "[ProbMap] virtual_ceil_height: " << cfg_.virtual_ceil_height << endl;
  cout << "[ProbMap] virtual_ground_height: " << cfg_.virtual_ground_height << endl;

  l_hit_q_ = static_cast<int32_t>(std::lround(static_cast<double>(cfg_.l_hit) * kLogOddsScale));
  l_miss_q_ = static_cast<int32_t>(std::lround(static_cast<double>(cfg_.l_miss) * kLogOddsScale));
  l_min_q_ = static_cast<int16_t>(
    std::clamp<long>(std::lround(static_cast<double>(cfg_.l_min) * kLogOddsScale), -30000L, 30000L));
  l_max_q_ = static_cast<int16_t>(
    std::clamp<long>(std::lround(static_cast<double>(cfg_.l_max) * kLogOddsScale), -30000L, 30000L));
  l_occ_q_ = static_cast<int16_t>(
    std::clamp<long>(std::lround(static_cast<double>(cfg_.l_occ) * kLogOddsScale), -30000L, 30000L));
  l_free_q_ = static_cast<int16_t>(
    std::clamp<long>(std::lround(static_cast<double>(cfg_.l_free) * kLogOddsScale), -30000L, 30000L));
  if (l_free_q_ < 0 && l_occ_q_ > 0) {
    l_unk_q_ = 0;
  } else {
    l_unk_q_ = static_cast<int16_t>((static_cast<int32_t>(l_free_q_) + static_cast<int32_t>(l_occ_q_)) / 2);
  }
  if (l_unk_q_ >= l_free_q_ && l_miss_q_ < 0) {
    const int32_t delta = static_cast<int32_t>(l_unk_q_) - static_cast<int32_t>(l_free_q_) + 1;
    const int32_t step = -l_miss_q_;
    const int32_t needed = (delta + step - 1) / step;
    min_free_misses_ = static_cast<uint8_t>(std::clamp<int32_t>(needed, 1, 32));
  } else {
    min_free_misses_ = 1U;
  }

  const int map_size = sc_.map_size_i.prod();
  occupancy_buffer_.resize(static_cast<size_t>(map_size), l_unk_q_);
  last_hit_time_rel_.resize(static_cast<size_t>(map_size), 0.0f);
  sub_z_minmax_.resize(static_cast<size_t>(map_size), kSubZUnset);
  if (cfg_.decay_en && cfg_.decay_active_list_en) {
    active_flags_.resize(static_cast<size_t>(map_size), 0U);
  } else {
    active_flags_.clear();
    active_flags_.shrink_to_fit();
  }
  active_ids_.clear();

  dirty_column_flags_.resize(
    static_cast<size_t>(sc_.map_size_i.x()) * static_cast<size_t>(sc_.map_size_i.y()), 0U);
  dirty_column_ids_.clear();
  dirty_column_ids_.reserve(dirty_column_flags_.size() / 4 + 64);
  full_layer_refresh_required_ = true;

  raycast_data_.hit_cnt.resize(static_cast<size_t>(map_size), 0U);
  raycast_data_.miss_cnt.resize(static_cast<size_t>(map_size), 0U);
  raycast_data_.touched_hashes.reserve(std::min<size_t>(static_cast<size_t>(map_size), 131072U));
  raycast_data_.unique_endpoints.reserve(32768U);

  if (!cfg_.map_sliding_en) {
    std::cout << YELLOW << " -- [ProbMap] Map sliding disabled, set origin to ["
              << cfg_.fix_map_origin.transpose() << "] -- " << RESET << std::endl;
    slideAllMap(cfg_.fix_map_origin);
  }

  resetLocalMap();
  refreshRingMinCache();
  first_frame_cleared_ = false;

  std::cout << GREEN << " -- [ProbMap] Init successfully -- ." << RESET << std::endl;
  printMapInformation();
}

void ProbMap::refreshRingMinCache()
{
  min_wx_ = wrapAxisToStorage(local_map_bound_min_i_.x(), 0);
  min_wy_ = wrapAxisToStorage(local_map_bound_min_i_.y(), 1);
  min_wz_ = wrapAxisToStorage(local_map_bound_min_i_.z(), 2);
}

void ProbMap::setUpdateTime(double now)
{
  current_update_time_ = now;
  if (!time_epoch_set_ && now > 0.0) {
    time_epoch_ = now;
    time_epoch_set_ = true;
  }
  if (time_epoch_set_) {
    current_update_time_rel_ = static_cast<float>(now - time_epoch_);
  } else {
    current_update_time_rel_ = 0.0f;
  }
}

Vec3f ProbMap::getLocalMapOrigin() const
{
  return local_map_origin_d_;
}

Vec3f ProbMap::getLocalMapSize() const
{
  return cfg_.map_size_d;
}

// Query====================================================
bool ProbMap::isOccupied(const Vec3f & pos) const
{
  if (!insideLocalMap(pos)) {
    return false;
  }
  if (pos.z() > cfg_.virtual_ceil_height || pos.z() < cfg_.virtual_ground_height) {
    return true;
  }
  return isOccupiedQ(occupancy_buffer_[getHashIndexFromPos(pos)]);
}

bool ProbMap::isUnknown(const Vec3f & pos) const
{
  if (!insideLocalMap(pos)) {
    return true;
  }
  if (pos.z() > cfg_.virtual_ceil_height || pos.z() < cfg_.virtual_ground_height) {
    return false;
  }
  return isUnknownQ(occupancy_buffer_[getHashIndexFromPos(pos)]);
}

bool ProbMap::isKnownFree(const Vec3f & pos) const
{
  if (!insideLocalMap(pos)) {
    return false;
  }
  if (pos.z() > cfg_.virtual_ceil_height || pos.z() < cfg_.virtual_ground_height) {
    return false;
  }
  return isKnownFreeQ(occupancy_buffer_[getHashIndexFromPos(pos)]);
}

bool ProbMap::isFrontier(const Vec3f & pos) const
{
  if (!cfg_.frontier_extraction_en || !fcnt_map_) {
    return false;
  }
  if (!insideLocalMap(pos)) {
    return false;
  }
  if (pos.z() > cfg_.virtual_ceil_height || pos.z() < cfg_.virtual_ground_height) {
    return false;
  }
  if (isUnknownQ(occupancy_buffer_[getHashIndexFromPos(pos)])) {
    if (fcnt_map_->getFreeCnt(pos)) {
      return true;
    }
  }
  return false;
}

bool ProbMap::isOccupied(const Vec3i & id_g) const
{
  if (!insideLocalMap(id_g)) {
    return false;
  }
  if (id_g.z() > sc_.virtual_ceil_height_id_g ||
      id_g.z() < sc_.virtual_ground_height_id_g + sc_.safe_margin_i) {
    return true;
  }
  return isOccupiedQ(occupancy_buffer_[fastHashFromGlobalIndex(id_g.x(), id_g.y(), id_g.z())]);
}

bool ProbMap::isUnknown(const Vec3i & id_g) const
{
  if (!insideLocalMap(id_g)) {
    return true;
  }
  if (id_g.z() > sc_.virtual_ceil_height_id_g ||
      id_g.z() < sc_.virtual_ground_height_id_g + sc_.safe_margin_i) {
    return false;
  }
  return isUnknownQ(occupancy_buffer_[fastHashFromGlobalIndex(id_g.x(), id_g.y(), id_g.z())]);
}

bool ProbMap::isKnownFree(const Vec3i & id_g) const
{
  if (!insideLocalMap(id_g)) {
    return false;
  }
  if (id_g.z() > sc_.virtual_ceil_height_id_g ||
      id_g.z() < sc_.virtual_ground_height_id_g + sc_.safe_margin_i) {
    return true;
  }
  return isKnownFreeQ(occupancy_buffer_[fastHashFromGlobalIndex(id_g.x(), id_g.y(), id_g.z())]);
}

double ProbMap::cellLastHitTime(const Vec3i & id_g) const
{
  if (!insideLocalMap(id_g)) {
    return 0.0;
  }
  const float rel = last_hit_time_rel_[fastHashFromGlobalIndex(id_g.x(), id_g.y(), id_g.z())];
  if (rel <= 0.0f) {
    return 0.0;
  }
  return time_epoch_ + static_cast<double>(rel - 1.0f);
}

double ProbMap::cellLastUpdateTime(const Vec3i & id_g) const
{
  return cellLastHitTime(id_g);
}

bool ProbMap::isFrontier(const Vec3i & id_g) const
{
  if (!cfg_.frontier_extraction_en || !fcnt_map_) {
    return false;
  }
  if (!insideLocalMap(id_g)) {
    return false;
  }
  if (id_g.z() > sc_.virtual_ceil_height_id_g ||
      id_g.z() < sc_.virtual_ground_height_id_g + sc_.safe_margin_i) {
    return false;
  }
  if (isUnknownQ(occupancy_buffer_[fastHashFromGlobalIndex(id_g.x(), id_g.y(), id_g.z())])) {
    if (fcnt_map_->getFreeCnt(id_g) > 0) {
      return true;
    }
  }
  return false;
}

bool ProbMap::isKnownFreeInflate(const Vec3f & pos) const
{
  return inf_map_ ? inf_map_->isKnownFreeInflate(pos) : isKnownFree(pos);
}

bool ProbMap::isOccupiedInflate(const Vec3f & pos) const
{
  return inf_map_ ? inf_map_->isOccupiedInflate(pos) : isOccupied(pos);
}

bool ProbMap::isUnknownInflate(const Vec3f & pos) const
{
  return inf_map_ ? inf_map_->isUnknownInflate(pos) : isUnknown(pos);
}

void ProbMap::updateSubZOnHit(int hash_id, double z, int gz, bool first_hit_in_batch)
{
  const uint8_t q = encodeSubZQuant(z, gz);
  const uint16_t old_packed = sub_z_minmax_[hash_id];
  uint8_t new_min = q;
  uint8_t new_max = q;

  if (old_packed != kSubZUnset) {
    const uint8_t old_min = static_cast<uint8_t>(old_packed & 0xFFU);
    const uint8_t old_max = static_cast<uint8_t>((old_packed >> 8U) & 0xFFU);
    if (first_hit_in_batch) {
      // Gently contract historic spread toward current scan observations so transient
      // outliers heal within ~4-8 scans while real persistent 5 cm edges stay crisp.
      const uint8_t decayed_min = static_cast<uint8_t>((3U * old_min + q + 2U) >> 2U);
      const uint8_t decayed_max = static_cast<uint8_t>((3U * old_max + q + 2U) >> 2U);
      new_min = std::min(decayed_min, q);
      new_max = std::max(decayed_max, q);
    } else {
      new_min = std::min(old_min, q);
      new_max = std::max(old_max, q);
    }
  }

  const uint16_t new_packed = static_cast<uint16_t>(new_min) | (static_cast<uint16_t>(new_max) << 8U);
  sub_z_minmax_[hash_id] = new_packed;
  // Even a small difference can cross the cliff threshold over several scans.
  if (new_packed != old_packed && isOccupiedQ(occupancy_buffer_[hash_id])) {
    markDirtyColumnFromHash(hash_id);
  }
}

void ProbMap::updateOccPointCloud(const PointCloud & input_cloud)
{
  const int occ_hit_num = std::max(1, static_cast<int>(std::ceil(cfg_.l_occ / cfg_.l_hit)));
  Vec3f localmap_min = local_map_bound_min_d_;
  Vec3f localmap_max = local_map_bound_max_d_;
  const double res_inv = sc_.resolution_inv;
  const int min_x = local_map_bound_min_i_.x();
  const int max_x = local_map_bound_max_i_.x();
  const int min_y = local_map_bound_min_i_.y();
  const int max_y = local_map_bound_max_i_.y();
  const int min_z = local_map_bound_min_i_.z();
  const int max_z = local_map_bound_max_i_.z();

  for (const auto & pcl_p : input_cloud) {
    if (cfg_.intensity_thresh > 0 && pcl_p.intensity < cfg_.intensity_thresh) {
      continue;
    }
    if (!std::isfinite(pcl_p.x) || !std::isfinite(pcl_p.y) || !std::isfinite(pcl_p.z)) {
      continue;
    }
    const double px = static_cast<double>(pcl_p.x);
    const double py = static_cast<double>(pcl_p.y);
    const double pz = static_cast<double>(pcl_p.z);
    if (pz > cfg_.virtual_ceil_height || pz < cfg_.virtual_ground_height) {
      continue;
    }
    const int gx = posAxisToGlobalIndex(px, res_inv);
    const int gy = posAxisToGlobalIndex(py, res_inv);
    const int gz = posAxisToGlobalIndex(pz, res_inv);
    if (gx < min_x || gx > max_x || gy < min_y || gy > max_y || gz < min_z || gz > max_z) {
      continue;
    }
    const int hash = fastHashFromGlobalIndex(gx, gy, gz);
    const uint8_t cur_hit = static_cast<uint8_t>(raycast_data_.hit_cnt[hash] & kHitCountMask);
    const bool first_hit = (cur_hit == 0U);
    if (first_hit && raycast_data_.miss_cnt[hash] == 0U) {
      raycast_data_.touched_hashes.push_back(hash);
    }
    const uint8_t next_hit = static_cast<uint8_t>(
      std::min<int>(static_cast<int>(kHitCountMask), static_cast<int>(cur_hit) + occ_hit_num));
    raycast_data_.hit_cnt[hash] =
      static_cast<uint8_t>((raycast_data_.hit_cnt[hash] & kEndpointQueuedFlag) | next_hit);
    updateSubZOnHit(hash, pz, gz, first_hit);
    Vec3f p(px, py, pz);
    localmap_max = localmap_max.cwiseMax(p);
    localmap_min = localmap_min.cwiseMin(p);
  }
  if (cfg_.map_sliding_en) {
    local_map_bound_max_d_ = localmap_max;
    local_map_bound_min_d_ = localmap_min;
  }
  probabilisticMapFromCache();
  map_empty_ = false;
}

void ProbMap::slideAllMap(const rog_map::Vec3f & pos)
{
  const int old_z = local_map_origin_i_.z();
  mapSliding(pos);
  refreshRingMinCache();
  if (inf_map_) {
    inf_map_->mapSliding(pos);
  }
  if (cfg_.frontier_extraction_en && fcnt_map_) {
    fcnt_map_->mapSliding(pos);
  }
  if (cfg_.esdf_en && esdf_map_) {
    esdf_map_->mapSliding(pos);
  }
  // For ordinary XY slides the projection ring handles both borders. Keep
  // tracking new hits in the overlap using the updated ring coordinates.
  // Pending IDs still refer to the old window and cannot be reused.
  if (old_z != local_map_origin_i_.z() || !dirty_column_ids_.empty()) {
    markAllDirtyColumns();
  }
}

void ProbMap::updateProbMap(
  const PointCloud & cloud, const Pose & sensor_pose, const Vec3f & map_center_pos)
{
  const auto total_start = std::chrono::steady_clock::now();
  runtime_stats_ = RuntimeStats{};
  repeated_hit_hashes_.clear();
  const Vec3f & sensor_pos = sensor_pose.first;
  runtime_stats_.input_point_count = static_cast<double>(cloud.size());

  if (cfg_.map_sliding_en && !insideLocalMap(map_center_pos) && raycast_data_.batch_update_counter == 0) {
    std::cout << YELLOW << " -- [ROGMapCore] cur_pose out of map range, reset the map." << RESET
              << std::endl;
    std::cout << YELLOW << " -- [ROGMapCore] Sliding to map center at: " << map_center_pos.transpose()
              << RESET << std::endl;
    slideAllMap(map_center_pos);
    return;
  }

  // Always keep the sliding window centered on the robot even if Z drifts outside the
  // nominal virtual floor/ceil bounds; returning before slideAllMap freezes the map.
  if (raycast_data_.batch_update_counter == 0 && cfg_.map_sliding_en &&
      (map_empty_ || (map_center_pos - local_map_origin_d_).norm() > cfg_.map_sliding_thresh)) {
    slideAllMap(map_center_pos);
  }

  if (sensor_pos.z() > cfg_.virtual_ceil_height) {
    std::cout << YELLOW << " -- [ROGMapCore] Odom above virtual ceil, please check map parameter -- ."
              << RESET << std::endl;
    return;
  } else if (sensor_pos.z() < cfg_.virtual_ground_height) {
    std::cout << YELLOW << " -- [ROGMapCore] Odom below virtual ground, please check map parameter -- ."
              << RESET << std::endl;
    return;
  }

  updateLocalBox(map_center_pos);
  const auto t_raycast = std::chrono::steady_clock::now();
  raycastProcess(cloud, sensor_pos);
  runtime_stats_.raycast_time = elapsedMs(t_raycast);

  raycast_data_.batch_update_counter++;
  if (raycast_data_.batch_update_counter >= cfg_.batch_update_size) {
    raycast_data_.batch_update_counter = 0;
    runtime_stats_.cache_count = static_cast<double>(raycast_data_.touched_hashes.size());
    const auto t_update = std::chrono::steady_clock::now();
    probabilisticMapFromCache();
    runtime_stats_.prob_update_time = elapsedMs(t_update);
    map_empty_ = false;
  }

  runtime_stats_.dirty_column_count_from_probmap = static_cast<double>(dirtyColumnIds().size());
  runtime_stats_.active_cell_count = static_cast<double>(active_ids_.size());
  if (inf_map_) {
    inf_map_->getInflationNumAndTime(runtime_stats_.inflation_count, runtime_stats_.inflation_time);
  }
  runtime_stats_.total_update_time = elapsedMs(total_start);

  if (cfg_.esdf_en && esdf_map_) {
    esdf_map_->updateESDF3D(map_center_pos);
  }

  if (!first_frame_cleared_) {
    first_frame_cleared_ = true;
    const double r_min = cfg_.raycast_range_min;
    const double r_min_sq = r_min * r_min;
    for (double dx = -r_min; dx <= r_min; dx += cfg_.resolution) {
      for (double dy = -r_min; dy <= r_min; dy += cfg_.resolution) {
        for (double dz = -r_min; dz <= r_min; dz += cfg_.resolution) {
          if (dx * dx + dy * dy + dz * dz <= r_min_sq) {
            const Vec3f pp = sensor_pos + Vec3f(dx, dy, dz);
            if (insideLocalMap(pp)) {
              const int hash_id = getHashIndexFromPos(pp);
              missPointUpdateHash(hash_id, 255);
            }
          }
        }
      }
    }
  }
}

GridType ProbMap::getGridType(Vec3i & id_g) const
{
  if (id_g.z() <= sc_.virtual_ground_height_id_g ||
      id_g.z() >= sc_.virtual_ceil_height_id_g - sc_.safe_margin_i) {
    return super_utils::OCCUPIED;
  }
  if (!insideLocalMap(id_g)) {
    return super_utils::OUT_OF_MAP;
  }
  const int hash_id = fastHashFromGlobalIndex(id_g.x(), id_g.y(), id_g.z());
  return classifyProbQ(occupancy_buffer_[hash_id]);
}

GridType ProbMap::getGridType(const Vec3f & pos) const
{
  if (pos.z() <= cfg_.virtual_ground_height || pos.z() >= cfg_.virtual_ceil_height) {
    return OCCUPIED;
  }
  if (!insideLocalMap(pos)) {
    return OUT_OF_MAP;
  }
  Vec3i id_g;
  posToGlobalIndex(pos, id_g);
  return getGridType(id_g);
}

GridType ProbMap::getInfGridType(const Vec3f & pos) const
{
  if (!insideLocalMap(pos)) {
    return OUT_OF_MAP;
  }
  return inf_map_ ? inf_map_->getGridType(pos) : getGridType(pos);
}

double ProbMap::getMapValue(const Vec3f & pos) const
{
  if (!insideLocalMap(pos)) {
    return 0.0;
  }
  return static_cast<double>(occupancy_buffer_[getHashIndexFromPos(pos)]) * kInvLogOddsScale;
}

void ProbMap::scanColumnVertical(int mx, int my, int z_min, int z_max, ColumnVerticalProfile & out) const
{
  out.observed_count = 0;
  out.occupied_count = 0;
  out.free_count = 0;
  out.occupied_z_index_min = std::numeric_limits<int>::max();
  out.occupied_z_index_max = std::numeric_limits<int>::min();
  out.occupied_z_min_abs = std::numeric_limits<float>::infinity();
  out.occupied_z_max_abs = -std::numeric_limits<float>::infinity();
  out.min_free_z = std::numeric_limits<float>::infinity();
  out.max_free_z = -std::numeric_limits<float>::infinity();
  out.free_below_first_occ = 0;
  out.contiguous_free_below_first_occ = 0;
  out.last_hit_time = 0.0;
  out.num_runs = 0;

  const int sx = sc_.map_size_i.x();
  const int sy = sc_.map_size_i.y();
  const int sz = sc_.map_size_i.z();
  if (mx < 0 || my < 0 || mx >= sx || my >= sy || z_min > z_max) {
    return;
  }

  int wx = min_wx_ + mx;
  if (wx >= sx) {
    wx -= sx;
  }
  int wy = min_wy_ + my;
  if (wy >= sy) {
    wy -= sy;
  }

  const int col_base = wx * sc_.stride_x + wy * sc_.stride_y;
  int wz = wrapAxisToStorage(z_min, 2);

  const int16_t * occ_ptr = occupancy_buffer_.data() + col_base;
  const uint16_t * subz_ptr = sub_z_minmax_.data() + col_base;
  const float * hit_ptr = last_hit_time_rel_.data() + col_base;
  const double res = sc_.resolution;

  bool in_run = false;
  int cur_run = -1;
  float max_hit_rel = 0.0f;

  for (int gz = z_min; gz <= z_max; ++gz) {
    const int16_t q = occ_ptr[wz];
    if (q >= l_occ_q_) {
      ++out.observed_count;
      ++out.occupied_count;
      if (gz < out.occupied_z_index_min) {
        out.occupied_z_index_min = gz;
      }
      if (gz > out.occupied_z_index_max) {
        out.occupied_z_index_max = gz;
      }

      float z_lo = 0.0f;
      float z_hi = 0.0f;
      decodeSubZ(subz_ptr[wz], gz, z_lo, z_hi);
      if (z_lo < out.occupied_z_min_abs) {
        out.occupied_z_min_abs = z_lo;
      }
      if (z_hi > out.occupied_z_max_abs) {
        out.occupied_z_max_abs = z_hi;
      }
      if (hit_ptr[wz] > max_hit_rel) {
        max_hit_rel = hit_ptr[wz];
      }

      if (!in_run) {
        if (out.num_runs < ColumnVerticalProfile::kMaxRuns) {
          cur_run = out.num_runs++;
          auto & r = out.runs[cur_run];
          r.z_idx_bot = gz;
          r.z_idx_top = gz;
          r.z_min_exact = z_lo;
          r.z_max_exact = z_hi;
          r.occ_voxels = 1;
          r.free_above_to_next = 0;
        } else {
          cur_run = ColumnVerticalProfile::kMaxRuns - 1;
          auto & r = out.runs[cur_run];
          r.z_idx_top = gz;
          r.z_max_exact = std::max(r.z_max_exact, z_hi);
          ++r.occ_voxels;
        }
        in_run = true;
      } else {
        auto & r = out.runs[cur_run];
        r.z_idx_top = gz;
        r.z_max_exact = std::max(r.z_max_exact, z_hi);
        ++r.occ_voxels;
      }
    } else {
      in_run = false;
      if (q < l_free_q_) {
        ++out.observed_count;
        ++out.free_count;
#ifdef ORIGIN_AT_CENTER
        const float z_center = static_cast<float>(static_cast<double>(gz) * res);
#else
        const float z_center = static_cast<float>((static_cast<double>(gz) + 0.5) * res);
#endif
        if (z_center < out.min_free_z) {
          out.min_free_z = z_center;
        }
        if (z_center > out.max_free_z) {
          out.max_free_z = z_center;
        }
        if (out.num_runs == 0) {
          ++out.free_below_first_occ;
          ++out.contiguous_free_below_first_occ;
        } else if (cur_run >= 0) {
          ++out.runs[cur_run].free_above_to_next;
        }
      } else if (out.num_runs == 0) {
        out.contiguous_free_below_first_occ = 0;
      }
    }

    if (++wz == sz) {
      wz = 0;
    }
  }

  if (max_hit_rel > 0.0f) {
    out.last_hit_time = time_epoch_ + static_cast<double>(max_hit_rel - 1.0f);
  }
}

void ProbMap::boxSearch(
  const Vec3f & _box_min, const Vec3f & _box_max, const GridType & gt, vec_E<Vec3f> & out_points) const
{
  out_points.clear();
  if (map_empty_) {
    return;
  }
  if ((_box_max - _box_min).minCoeff() <= 0) {
    return;
  }
  Vec3f box_min_d = _box_min, box_max_d = _box_max;
  boundBoxByLocalMap(box_min_d, box_max_d);
  if ((box_max_d - box_min_d).minCoeff() <= 0) {
    return;
  }
  Vec3i box_min_id_g, box_max_id_g;
  posToGlobalIndex(box_min_d, box_min_id_g);
  posToGlobalIndex(box_max_d, box_max_id_g);
  const int x0 = std::max(box_min_id_g.x() + 1, local_map_bound_min_i_.x());
  const int x1 = std::min(box_max_id_g.x() - 1, local_map_bound_max_i_.x());
  const int y0 = std::max(box_min_id_g.y() + 1, local_map_bound_min_i_.y());
  const int y1 = std::min(box_max_id_g.y() - 1, local_map_bound_max_i_.y());
  const int z0 = std::max(box_min_id_g.z() + 1, local_map_bound_min_i_.z());
  const int z1 = std::min(box_max_id_g.z() - 1, local_map_bound_max_i_.z());
  if (x0 > x1 || y0 > y1 || z0 > z1) {
    return;
  }

  const int sz = sc_.map_size_i.z();
  const int sx = sc_.map_size_i.x();
  const int sy = sc_.map_size_i.y();
  const int wz0 = wrapAxisToStorage(z0, 2);
  const double res = sc_.resolution;
#ifdef ORIGIN_AT_CORNER
  const double half_cell = 0.5;
#else
  const double half_cell = 0.0;
#endif

  if (gt == UNKNOWN || gt == OCCUPIED) {
    const size_t est = static_cast<size_t>(x1 - x0 + 1) * static_cast<size_t>(y1 - y0 + 1) *
                       static_cast<size_t>(z1 - z0 + 1) / (gt == OCCUPIED ? 4U : 1U);
    out_points.reserve(est);
    int wx = wrapAxisToStorage(x0, 0);
    for (int i = x0; i <= x1; ++i) {
      const double px = (static_cast<double>(i) + half_cell) * res;
      int wy = wrapAxisToStorage(y0, 1);
      for (int j = y0; j <= y1; ++j) {
        const double py = (static_cast<double>(j) + half_cell) * res;
        const int16_t * col_ptr = occupancy_buffer_.data() + wx * sc_.stride_x + wy * sc_.stride_y;
        int wz = wz0;
        for (int k = z0; k <= z1; ++k) {
          const bool match =
            (gt == OCCUPIED)
              ? (k > sc_.virtual_ceil_height_id_g ||
                  k < sc_.virtual_ground_height_id_g + sc_.safe_margin_i || isOccupiedQ(col_ptr[wz]))
              : (!(k > sc_.virtual_ceil_height_id_g ||
                   k < sc_.virtual_ground_height_id_g + sc_.safe_margin_i) &&
                  isUnknownQ(col_ptr[wz]));
          if (match) {
            out_points.emplace_back(px, py, (static_cast<double>(k) + half_cell) * res);
          }
          if (++wz == sz) {
            wz = 0;
          }
        }
        if (++wy == sy) {
          wy = 0;
        }
      }
      if (++wx == sx) {
        wx = 0;
      }
    }
  } else if (gt == FRONTIER) {
    for (int i = x0; i <= x1; ++i) {
      for (int j = y0; j <= y1; ++j) {
        for (int k = z0; k <= z1; ++k) {
          Vec3i id_g(i, j, k);
          if (isFrontier(id_g)) {
            Vec3f pos;
            globalIndexToPos(id_g, pos);
            out_points.push_back(pos);
          }
        }
      }
    }
  } else {
    throw std::runtime_error(" -- [ROG-Map] Box search does not support KNOWN_FREE.");
  }
}

void ProbMap::rawOccupiedBoxSearch(
  const Vec3f & _box_min, const Vec3f & _box_max, vec_E<Vec3f> & out_points) const
{
  out_points.clear();
  if (map_empty_ || (_box_max - _box_min).minCoeff() <= 0) {
    return;
  }

  Vec3f box_min_d = _box_min, box_max_d = _box_max;
  boundBoxByLocalMap(box_min_d, box_max_d);
  if ((box_max_d - box_min_d).minCoeff() <= 0) {
    return;
  }

  Vec3i box_min_id_g, box_max_id_g;
  posToGlobalIndex(box_min_d, box_min_id_g);
  posToGlobalIndex(box_max_d, box_max_id_g);
  const int x0 = std::max(box_min_id_g.x() + 1, local_map_bound_min_i_.x());
  const int x1 = std::min(box_max_id_g.x() - 1, local_map_bound_max_i_.x());
  const int y0 = std::max(box_min_id_g.y() + 1, local_map_bound_min_i_.y());
  const int y1 = std::min(box_max_id_g.y() - 1, local_map_bound_max_i_.y());
  const int z0 = std::max(box_min_id_g.z() + 1, local_map_bound_min_i_.z());
  const int z1 = std::min(box_max_id_g.z() - 1, local_map_bound_max_i_.z());
  if (x0 > x1 || y0 > y1 || z0 > z1) {
    return;
  }

  const int sx = sc_.map_size_i.x();
  const int sy = sc_.map_size_i.y();
  const int sz = sc_.map_size_i.z();
  const int wz0 = wrapAxisToStorage(z0, 2);
  const double res = sc_.resolution;
#ifdef ORIGIN_AT_CORNER
  const double half_cell = 0.5;
#else
  const double half_cell = 0.0;
#endif

  int wx = wrapAxisToStorage(x0, 0);
  for (int i = x0; i <= x1; ++i) {
    const double px = (static_cast<double>(i) + half_cell) * res;
    int wy = wrapAxisToStorage(y0, 1);
    for (int j = y0; j <= y1; ++j) {
      const double py = (static_cast<double>(j) + half_cell) * res;
      const int16_t * col_ptr = occupancy_buffer_.data() + wx * sc_.stride_x + wy * sc_.stride_y;
      int wz = wz0;
      for (int k = z0; k <= z1; ++k) {
        if (isOccupiedQ(col_ptr[wz])) {
          out_points.emplace_back(px, py, (static_cast<double>(k) + half_cell) * res);
        }
        if (++wz == sz) {
          wz = 0;
        }
      }
      if (++wy == sy) {
        wy = 0;
      }
    }
    if (++wx == sx) {
      wx = 0;
    }
  }
}

void ProbMap::boxSearchInflate(
  const Vec3f & box_min, const Vec3f & box_max, const GridType & gt, vec_E<Vec3f> & out_points) const
{
  if (inf_map_) {
    inf_map_->boxSearch(box_min, box_max, gt, out_points);
  } else {
    boxSearch(box_min, box_max, gt, out_points);
  }
}

void ProbMap::boundBoxByLocalMap(Vec3f & box_min, Vec3f & box_max) const
{
  if ((box_max - box_min).minCoeff() <= 0) {
    box_min = box_max;
    return;
  }
  box_min = box_min.cwiseMax(local_map_bound_min_d_);
  box_max = box_max.cwiseMin(local_map_bound_max_d_);
  box_max.z() = std::min(box_max.z(), cfg_.virtual_ceil_height);
  box_min.z() = std::max(box_min.z(), cfg_.virtual_ground_height);
}

void ProbMap::resetCell(const int & hash_id)
{
  int16_t & ret = occupancy_buffer_[hash_id];
  const GridType cur_type = classifyProbQ(ret);
  if (cur_type != GridType::UNKNOWN) {
    if (inf_map_ || cfg_.esdf_en || cfg_.frontier_extraction_en) {
      Vec3f pos;
      hashIdToPos(hash_id, pos);
      if (inf_map_) {
        inf_map_->updateGridCounter(pos, cur_type, UNKNOWN);
      }
      if (cfg_.esdf_en && esdf_map_) {
        esdf_map_->updateGridCounter(pos, cur_type, UNKNOWN);
      }
      if (cur_type == GridType::KNOWN_FREE && cfg_.frontier_extraction_en && fcnt_map_) {
        Vec3i id_g;
        posToGlobalIndex(pos, id_g);
        fcnt_map_->updateFrontierCounter(id_g, false);
      }
    }
  }
  ret = l_unk_q_;
  last_hit_time_rel_[hash_id] = 0.0f;
  sub_z_minmax_[hash_id] = kSubZUnset;
  if (!active_flags_.empty()) {
    active_flags_[hash_id] = 0U;
  }
}

void ProbMap::updateCellStateFromHash(int hash_id, const GridType & from_type, const GridType & to_type)
{
  if (from_type == to_type) {
    return;
  }
  if (from_type == GridType::OCCUPIED && to_type != GridType::OCCUPIED) {
    sub_z_minmax_[hash_id] = kSubZUnset;
  }
  if (inf_map_ || cfg_.esdf_en || cfg_.frontier_extraction_en) {
    Vec3f center_pos;
    hashIdToPos(hash_id, center_pos);
    if (inf_map_) {
      inf_map_->updateGridCounter(center_pos, from_type, to_type);
    }
    if (cfg_.esdf_en && esdf_map_) {
      esdf_map_->updateGridCounter(center_pos, from_type, to_type);
    }
    if (cfg_.frontier_extraction_en && fcnt_map_) {
      Vec3i id_g;
      posToGlobalIndex(center_pos, id_g);
      if (from_type == KNOWN_FREE) {
        fcnt_map_->updateFrontierCounter(id_g, false);
      }
      if (to_type == KNOWN_FREE) {
        fcnt_map_->updateFrontierCounter(id_g, true);
      }
    }
  }
  markDirtyColumnFromHash(hash_id);
}

void ProbMap::probabilisticMapFromCache()
{
  auto & touched = raycast_data_.touched_hashes;
  uint8_t * hit_ptr = raycast_data_.hit_cnt.data();
  uint8_t * miss_ptr = raycast_data_.miss_cnt.data();

  for (const int hash_id : touched) {
    const uint8_t hit_num = static_cast<uint8_t>(hit_ptr[hash_id] & kHitCountMask);
    const uint8_t miss_num = miss_ptr[hash_id];
    hit_ptr[hash_id] = 0U;
    miss_ptr[hash_id] = 0U;

    if (hit_num > 0U) {
      hitPointUpdateHash(hash_id, static_cast<int>(hit_num));
    } else if (miss_num > 0U) {
      missPointUpdateHash(hash_id, static_cast<int>(miss_num));
    }
  }
  touched.clear();
  if (!raycast_data_.miss_cnt.empty()) {
    std::memset(miss_ptr, 0, raycast_data_.miss_cnt.size());
  }
}

void ProbMap::hitPointUpdateHash(int hash_id, int hit_num)
{
  int16_t & ret = occupancy_buffer_[hash_id];
  const GridType from_type = classifyProbQ(ret);

  int32_t updated = static_cast<int32_t>(ret) + l_hit_q_ * hit_num;
  if (updated > static_cast<int32_t>(l_max_q_)) {
    updated = static_cast<int32_t>(l_max_q_);
  }
  ret = static_cast<int16_t>(updated);

  const GridType to_type = classifyProbQ(ret);
  if (from_type != to_type) {
    updateCellStateFromHash(hash_id, from_type, to_type);
  } else if (to_type == GridType::OCCUPIED && !full_layer_refresh_required_ && cfg_.dirty_column_en) {
    // Keep age metadata fresh without re-fitting every unchanged ground column.
    repeated_hit_hashes_.push_back(hash_id);
  }

  last_hit_time_rel_[hash_id] = current_update_time_rel_ + 1.0f;
  if (to_type == GridType::OCCUPIED && !active_flags_.empty() && !active_flags_[hash_id]) {
    active_flags_[hash_id] = 1U;
    active_ids_.push_back(hash_id);
  }
}

void ProbMap::missPointUpdateHash(int hash_id, int miss_num)
{
  int16_t & ret = occupancy_buffer_[hash_id];
  const GridType from_type = classifyProbQ(ret);

  int32_t updated = static_cast<int32_t>(ret) + l_miss_q_ * miss_num;
  if (updated < static_cast<int32_t>(l_min_q_)) {
    updated = static_cast<int32_t>(l_min_q_);
  }
  ret = static_cast<int16_t>(updated);

  const GridType to_type = classifyProbQ(ret);
  if (from_type != to_type) {
    updateCellStateFromHash(hash_id, from_type, to_type);
  }
}

bool ProbMap::applyDecay(double now)
{
  runtime_stats_.decayed_count = 0.0;
  if (!cfg_.decay_en) {
    return false;
  }

  if (!time_epoch_set_ && now > 0.0) {
    time_epoch_ = now;
    time_epoch_set_ = true;
  }
  const float now_rel_plus1 = (time_epoch_set_ ? static_cast<float>(now - time_epoch_) : 0.0f) + 1.0f;

  const double keep_time = std::max(0.0, cfg_.keep_time);
  const double clear_time = cfg_.decay_clear_time;
  const double inv_decay_span = 1.0 / (clear_time - keep_time);
  const double l_start = static_cast<double>(l_max_q_);
  const int16_t l_end_q = static_cast<int16_t>(
    std::max<int32_t>(static_cast<int32_t>(l_min_q_), static_cast<int32_t>(l_free_q_) - 1));
  const double l_end = static_cast<double>(l_end_q);

  bool changed = false;
  int decayed_count = 0;

  auto clearActive = [&](const int hash_id) {
    if (!active_flags_.empty()) {
      active_flags_[hash_id] = 0U;
    }
  };

  auto decayOne = [&](const int hash_id, std::vector<int> * next_active) {
    int16_t & prob = occupancy_buffer_[hash_id];
    const GridType from_type = classifyProbQ(prob);
    if (from_type != GridType::OCCUPIED) {
      clearActive(hash_id);
      return;
    }

    const float last_hit = last_hit_time_rel_[hash_id];
    if (!(last_hit > 0.0f) || now_rel_plus1 <= last_hit) {
      if (next_active) {
        next_active->push_back(hash_id);
      }
      return;
    }

    const double age = static_cast<double>(now_rel_plus1 - last_hit);
    if (age <= keep_time) {
      if (next_active) {
        next_active->push_back(hash_id);
      }
      return;
    }

    int16_t new_q = prob;
    if (age >= clear_time) {
      new_q = l_end_q;
    } else {
      const double ratio = std::clamp((age - keep_time) * inv_decay_span, 0.0, 1.0);
      const double target_q = (1.0 - ratio) * l_start + ratio * l_end;
      new_q = std::min(prob, static_cast<int16_t>(std::lround(target_q)));
    }
    new_q = std::clamp(new_q, l_min_q_, l_max_q_);

    if (new_q < prob) {
      prob = new_q;
      const GridType to_type = classifyProbQ(prob);
      if (from_type != to_type) {
        updateCellStateFromHash(hash_id, from_type, to_type);
      }
      changed = true;
      ++decayed_count;

      if (to_type == GridType::OCCUPIED) {
        if (next_active) {
          next_active->push_back(hash_id);
        }
      } else {
        clearActive(hash_id);
      }
      return;
    }

    if (next_active) {
      next_active->push_back(hash_id);
    }
  };

  if (cfg_.decay_active_list_en && !active_flags_.empty()) {
    std::vector<int> next_active;
    next_active.reserve(active_ids_.size());
    for (const int hash_id : active_ids_) {
      if (hash_id < 0 || hash_id >= static_cast<int>(active_flags_.size()) || !active_flags_[hash_id]) {
        continue;
      }
      decayOne(hash_id, &next_active);
    }
    active_ids_.swap(next_active);
  } else {
    const int n = static_cast<int>(occupancy_buffer_.size());
    for (int hash_id = 0; hash_id < n; ++hash_id) {
      if (occupancy_buffer_[hash_id] >= l_occ_q_) {
        decayOne(hash_id, nullptr);
      }
    }
  }

  runtime_stats_.decayed_count = static_cast<double>(decayed_count);
  return changed;
}

void ProbMap::raycastProcess(const PointCloud & input_cloud, const Vec3f & cur_odom)
{
  runtime_stats_.raycast_input_point_count = static_cast<double>(input_cloud.size());
  raycast_data_.cache_box_min = cur_odom;
  raycast_data_.cache_box_max = cur_odom;

  Vec3f raycast_box_min, raycast_box_max;
  {
    std::lock_guard<std::mutex> lck{raycast_data_.raycast_range_mtx};
    raycast_box_max = raycast_data_.local_update_box_max;
    raycast_box_min = raycast_data_.local_update_box_min;
  }

  auto & endpoints = raycast_data_.unique_endpoints;
  endpoints.clear();
  if (endpoints.capacity() < input_cloud.size() / 2) {
    endpoints.reserve(std::min<size_t>(input_cloud.size(), 65536U));
  }

  const float res_inv_f = static_cast<float>(sc_.resolution_inv);
  const int sx = sc_.map_size_i.x();
  const int sy = sc_.map_size_i.y();
  const int sz = sc_.map_size_i.z();
  const int stride_x = sc_.stride_x;
  const int stride_y = sc_.stride_y;
  const int min_x = local_map_bound_min_i_.x();
  const int max_x = local_map_bound_max_i_.x();
  const int min_y = local_map_bound_min_i_.y();
  const int max_y = local_map_bound_max_i_.y();
  const int min_z = local_map_bound_min_i_.z();
  const int max_z = local_map_bound_max_i_.z();
  const int min_wx = min_wx_;
  const int min_wy = min_wy_;
  const int min_wz = min_wz_;

  const float ox = static_cast<float>(cur_odom.x());
  const float oy = static_cast<float>(cur_odom.y());
  const float oz = static_cast<float>(cur_odom.z());
  const float bmin_x = static_cast<float>(raycast_box_min.x());
  const float bmin_y = static_cast<float>(raycast_box_min.y());
  const float bmin_z = static_cast<float>(raycast_box_min.z());
  const float bmax_x = static_cast<float>(raycast_box_max.x());
  const float bmax_y = static_cast<float>(raycast_box_max.y());
  const float bmax_z = static_cast<float>(raycast_box_max.z());

  const float vceil = static_cast<float>(cfg_.virtual_ceil_height);
  const float vground = static_cast<float>(cfg_.virtual_ground_height);
  const float sqr_rmin = static_cast<float>(cfg_.sqr_raycast_range_min);
  const float sqr_rmax = static_cast<float>(cfg_.sqr_raycast_range_max);
  const float rmax = static_cast<float>(cfg_.raycast_range_max);
  const bool raycast_en = cfg_.raycasting_en;
  const bool dedup_en = cfg_.raycast_deduplicate_endpoints;
  const int filt_num = cfg_.point_filt_num;
  const int intensity_thresh = cfg_.intensity_thresh;

  uint8_t * hit_ptr = raycast_data_.hit_cnt.data();
  auto & touched = raycast_data_.touched_hashes;

  double used_cnt = 0.0;
  double skip_near = 0.0;
  double skip_far = 0.0;
  double skip_outside = 0.0;
  double hit_cnt_total = 0.0;

  float cmin_x = ox, cmin_y = oy, cmin_z = oz;
  float cmax_x = ox, cmax_y = oy, cmax_z = oz;

  int temporal_cnt = 0;
  for (const auto & pcl_p : input_cloud) {
    if (intensity_thresh > 0 && pcl_p.intensity < intensity_thresh) {
      continue;
    }
    if (filt_num > 1 && (temporal_cnt++ % filt_num != 0)) {
      continue;
    }
    float px = pcl_p.x;
    float py = pcl_p.y;
    float pz = pcl_p.z;
    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
      continue;
    }

    const float dx0 = px - ox;
    const float dy0 = py - oy;
    const float dz0 = pz - oz;
    const float sqr_dis0 = dx0 * dx0 + dy0 * dy0 + dz0 * dz0;

    if (sqr_dis0 < sqr_rmin) {
      skip_near += 1.0;
      continue;
    }

    if (!raycast_en) {
      const int gx = posAxisToGlobalIndexF(px, res_inv_f);
      const int gy = posAxisToGlobalIndexF(py, res_inv_f);
      const int gz = posAxisToGlobalIndexF(pz, res_inv_f);
      if (gx >= min_x && gx <= max_x && gy >= min_y && gy <= max_y && gz >= min_z && gz <= max_z) {
        int wx = (gx - min_x) + min_wx;
        if (wx >= sx)
          wx -= sx;
        int wy = (gy - min_y) + min_wy;
        if (wy >= sy)
          wy -= sy;
        int wz = (gz - min_z) + min_wz;
        if (wz >= sz)
          wz -= sz;
        const int hash = wx * stride_x + wy * stride_y + wz;
        const uint8_t cur_h = static_cast<uint8_t>(hit_ptr[hash] & kHitCountMask);
        const bool first_hit = (cur_h == 0U);
        if (first_hit) {
          touched.push_back(hash);
        }
        if (cur_h < kHitCountMask) {
          hit_ptr[hash] = static_cast<uint8_t>((hit_ptr[hash] & kEndpointQueuedFlag) | (cur_h + 1U));
        }
        updateSubZOnHit(hash, static_cast<double>(pz), gz, first_hit);
        hit_cnt_total += 1.0;
        used_cnt += 1.0;
        if (px < cmin_x)
          cmin_x = px;
        if (py < cmin_y)
          cmin_y = py;
        if (pz < cmin_z)
          cmin_z = pz;
        if (px > cmax_x)
          cmax_x = px;
        if (py > cmax_y)
          cmax_y = py;
        if (pz > cmax_z)
          cmax_z = pz;
      }
      continue;
    }

    bool update_hit = true;
    float sqr_dis = sqr_dis0;
    // Correct parametric plane intersection with virtual ceil/ground
    if (pz > vceil) {
      update_hit = false;
      if (std::abs(dz0) > 1.0e-7f) {
        const float t = (vceil - oz) / dz0;
        px = ox + t * dx0;
        py = oy + t * dy0;
        pz = vceil;
        sqr_dis = (px - ox) * (px - ox) + (py - oy) * (py - oy) + (pz - oz) * (pz - oz);
      }
    } else if (pz < vground) {
      update_hit = false;
      if (std::abs(dz0) > 1.0e-7f) {
        const float t = (vground - oz) / dz0;
        px = ox + t * dx0;
        py = oy + t * dy0;
        pz = vground;
        sqr_dis = (px - ox) * (px - ox) + (py - oy) * (py - oy) + (pz - oz) * (pz - oz);
      }
    }

    if (sqr_dis > sqr_rmax) {
      const float k = rmax / std::sqrt(sqr_dis);
      px = ox + k * (px - ox);
      py = oy + k * (py - oy);
      pz = oz + k * (pz - oz);
      update_hit = false;
      skip_far += 1.0;
    } else if (sqr_dis < sqr_rmin) {
      skip_near += 1.0;
      continue;
    }

    if (px < bmin_x || px > bmax_x || py < bmin_y || py > bmax_y || pz < bmin_z || pz > bmax_z) {
      Vec3f p_clip(static_cast<double>(px), static_cast<double>(py), static_cast<double>(pz));
      if (clipSegmentToBox(cur_odom, p_clip, raycast_box_min, raycast_box_max, p_clip)) {
        px = static_cast<float>(p_clip.x());
        py = static_cast<float>(p_clip.y());
        pz = static_cast<float>(p_clip.z());
        update_hit = false;
        skip_outside += 1.0;
      }
    }

    const int gx = posAxisToGlobalIndexF(px, res_inv_f);
    const int gy = posAxisToGlobalIndexF(py, res_inv_f);
    const int gz = posAxisToGlobalIndexF(pz, res_inv_f);
    if (gx < min_x || gx > max_x || gy < min_y || gy > max_y || gz < min_z || gz > max_z) {
      skip_outside += 1.0;
      continue;
    }

    if (px < cmin_x)
      cmin_x = px;
    if (py < cmin_y)
      cmin_y = py;
    if (pz < cmin_z)
      cmin_z = pz;
    if (px > cmax_x)
      cmax_x = px;
    if (py > cmax_y)
      cmax_y = py;
    if (pz > cmax_z)
      cmax_z = pz;
    used_cnt += 1.0;

    int wx = (gx - min_x) + min_wx;
    if (wx >= sx)
      wx -= sx;
    int wy = (gy - min_y) + min_wy;
    if (wy >= sy)
      wy -= sy;
    int wz = (gz - min_z) + min_wz;
    if (wz >= sz)
      wz -= sz;
    const int hash = wx * stride_x + wy * stride_y + wz;
    uint8_t cell_byte = hit_ptr[hash];

    if (update_hit) {
      const uint8_t cur_h = static_cast<uint8_t>(cell_byte & kHitCountMask);
      const bool first_hit = (cur_h == 0U);
      if (first_hit) {
        touched.push_back(hash);
      }
      const uint8_t next_h = (cur_h < kHitCountMask) ? static_cast<uint8_t>(cur_h + 1U) : cur_h;
      cell_byte = static_cast<uint8_t>((cell_byte & kEndpointQueuedFlag) | next_h);
      hit_ptr[hash] = cell_byte;
      updateSubZOnHit(hash, static_cast<double>(pz), gz, first_hit);
      hit_cnt_total += 1.0;
    }

    if (!dedup_en || (cell_byte & kEndpointQueuedFlag) == 0U) {
      hit_ptr[hash] = static_cast<uint8_t>(cell_byte | kEndpointQueuedFlag);
      endpoints.push_back(RayEndpoint{px, py, pz, gx, gy, gz, hash});
    }
  }

  raycast_data_.cache_box_min = Vec3f(cmin_x, cmin_y, cmin_z);
  raycast_data_.cache_box_max = Vec3f(cmax_x, cmax_y, cmax_z);
  runtime_stats_.raycast_used_point_count = used_cnt;
  runtime_stats_.raycast_skipped_near_count = skip_near;
  runtime_stats_.raycast_skipped_far_count = skip_far;
  runtime_stats_.raycast_skipped_outside_count = skip_outside;
  runtime_stats_.hit_count += hit_cnt_total;

  if (!raycast_en || endpoints.empty()) {
    for (const auto & ep : endpoints) {
      hit_ptr[ep.hash] &= kHitCountMask;
    }
    return;
  }

  const int max_miss = std::clamp(cfg_.raycast_max_miss_per_frame, 1, 255);
#ifdef _OPENMP
  if (cfg_.parallel_raycast_en && cfg_.raycast_num_threads > 1 &&
      endpoints.size() >= static_cast<size_t>(cfg_.raycast_num_threads * 128)) {
    castRaysParallel(cur_odom, max_miss, cfg_.raycast_num_threads);
  } else {
    castRaysSerial(cur_odom, max_miss);
  }
#else
  castRaysSerial(cur_odom, max_miss);
#endif

  for (const auto & ep : endpoints) {
    hit_ptr[ep.hash] &= kHitCountMask;
  }
}

void ProbMap::castRaysSerial(const Vec3f & cur_odom, int max_miss_per_frame)
{
  const float res_f = static_cast<float>(sc_.resolution);
  const float res_inv_f = static_cast<float>(sc_.resolution_inv);
  const float rmin_f = static_cast<float>(cfg_.raycast_range_min);
  const float rmin_sq_f = rmin_f * rmin_f + 1.0e-10f;
  const float ox = static_cast<float>(cur_odom.x());
  const float oy = static_cast<float>(cur_odom.y());
  const float oz = static_cast<float>(cur_odom.z());
  const int ox_i = posAxisToGlobalIndexF(ox, res_inv_f);
  const int oy_i = posAxisToGlobalIndexF(oy, res_inv_f);
  const int oz_i = posAxisToGlobalIndexF(oz, res_inv_f);

  const int sx = sc_.map_size_i.x();
  const int sy = sc_.map_size_i.y();
  const int sz = sc_.map_size_i.z();
  const int stride_x = sc_.stride_x;
  const int stride_y = sc_.stride_y;
  const int wrap_x_jump = (sx - 1) * stride_x;
  const int wrap_y_jump = (sy - 1) * stride_y;
  const int wrap_z_jump = sz - 1;

  const int min_x = local_map_bound_min_i_.x();
  const int max_x = local_map_bound_max_i_.x();
  const int min_y = local_map_bound_min_i_.y();
  const int max_y = local_map_bound_max_i_.y();
  const int min_z = local_map_bound_min_i_.z();
  const int max_z = local_map_bound_max_i_.z();
  const int min_wx = min_wx_;
  const int min_wy = min_wy_;
  const int min_wz = min_wz_;

  const int16_t * occ_ptr = occupancy_buffer_.data();
  const int16_t l_free_q = l_free_q_;
  const int16_t l_occ_q = l_occ_q_;
  const int16_t l_min_q = l_min_q_;
  const uint8_t min_free_m = min_free_misses_;

  const uint8_t * hit_ptr = raycast_data_.hit_cnt.data();
  uint8_t * miss_ptr = raycast_data_.miss_cnt.data();
  auto & touched = raycast_data_.touched_hashes;
  const uint8_t max_miss_u8 = static_cast<uint8_t>(max_miss_per_frame);
  double miss_total = 0.0;

  for (const auto & ep : raycast_data_.unique_endpoints) {
    const float epx = ep.px;
    const float epy = ep.py;
    const float epz = ep.pz;
    const float dx = epx - ox;
    const float dy = epy - oy;
    const float dz = epz - oz;
    const float dist_sq = dx * dx + dy * dy + dz * dz;
    if (dist_sq <= rmin_sq_f) {
      continue;
    }

    float sx_d = ox;
    float sy_d = oy;
    float sz_d = oz;
    int sx_i = ox_i;
    int sy_i = oy_i;
    int sz_i = oz_i;
    if (rmin_f > 0.0f) {
      const float scale = rmin_f / std::sqrt(dist_sq);
      sx_d += dx * scale;
      sy_d += dy * scale;
      sz_d += dz * scale;
      sx_i = posAxisToGlobalIndexF(sx_d, res_inv_f);
      sy_i = posAxisToGlobalIndexF(sy_d, res_inv_f);
      sz_i = posAxisToGlobalIndexF(sz_d, res_inv_f);
    }
    if (sx_i < min_x || sx_i > max_x || sy_i < min_y || sy_i > max_y || sz_i < min_z || sz_i > max_z) {
      continue;
    }

    // Occupancy-aware reverse 3D DDA: march from endpoint back toward sensor origin.
    // Saturation applies to a voxel, not the rest of a ray. Overlapping
    // rays can diverge again and have independent miss evidence for nearer
    // occupied voxels. The DDA step bound and same-frame hit priority remain.
    int gx = ep.gx;
    int gy = ep.gy;
    int gz = ep.gz;
    int remaining = std::abs(sx_i - gx) + std::abs(sy_i - gy) + std::abs(sz_i - gz);
    if (remaining <= 0) {
      continue;
    }

    const int step_x = (sx_i > gx) ? 1 : ((sx_i < gx) ? -1 : 0);
    const int step_y = (sy_i > gy) ? 1 : ((sy_i < gy) ? -1 : 0);
    const int step_z = (sz_i > gz) ? 1 : ((sz_i < gz) ? -1 : 0);

    const float adx = std::abs(sx_d - epx);
    const float ady = std::abs(sy_d - epy);
    const float adz = std::abs(sz_d - epz);

    float t_delta_x = FLT_MAX;
    float t_max_x = FLT_MAX;
    if (step_x != 0 && adx > 1.0e-7f) {
      const float inv = 1.0f / adx;
      t_delta_x = res_f * inv;
      t_max_x = std::abs(nextVoxelBoundaryF(gx, step_x, res_f) - epx) * inv;
    }

    float t_delta_y = FLT_MAX;
    float t_max_y = FLT_MAX;
    if (step_y != 0 && ady > 1.0e-7f) {
      const float inv = 1.0f / ady;
      t_delta_y = res_f * inv;
      t_max_y = std::abs(nextVoxelBoundaryF(gy, step_y, res_f) - epy) * inv;
    }

    float t_delta_z = FLT_MAX;
    float t_max_z = FLT_MAX;
    if (step_z != 0 && adz > 1.0e-7f) {
      const float inv = 1.0f / adz;
      t_delta_z = res_f * inv;
      t_max_z = std::abs(nextVoxelBoundaryF(gz, step_z, res_f) - epz) * inv;
    }

    int wx = (gx - min_x) + min_wx;
    if (wx >= sx)
      wx -= sx;
    int wy = (gy - min_y) + min_wy;
    if (wy >= sy)
      wy -= sy;
    int wz = (gz - min_z) + min_wz;
    if (wz >= sz)
      wz -= sz;
    int hash = ep.hash;
    const int hash_step_x = step_x * stride_x;
    const int hash_step_y = step_y * stride_y;

    while (remaining-- > 0) {
      if (t_max_x < t_max_y) {
        if (t_max_x < t_max_z) {
          gx += step_x;
          t_max_x = (gx == sx_i) ? FLT_MAX : (t_max_x + t_delta_x);
          wx += step_x;
          if (wx == sx) {
            wx = 0;
            hash -= wrap_x_jump;
          } else if (wx < 0) {
            wx = sx - 1;
            hash += wrap_x_jump;
          } else {
            hash += hash_step_x;
          }
        } else {
          gz += step_z;
          t_max_z = (gz == sz_i) ? FLT_MAX : (t_max_z + t_delta_z);
          wz += step_z;
          if (wz == sz) {
            wz = 0;
            hash -= wrap_z_jump;
          } else if (wz < 0) {
            wz = sz - 1;
            hash += wrap_z_jump;
          } else {
            hash += step_z;
          }
        }
      } else {
        if (t_max_y < t_max_z) {
          gy += step_y;
          t_max_y = (gy == sy_i) ? FLT_MAX : (t_max_y + t_delta_y);
          wy += step_y;
          if (wy == sy) {
            wy = 0;
            hash -= wrap_y_jump;
          } else if (wy < 0) {
            wy = sy - 1;
            hash += wrap_y_jump;
          } else {
            hash += hash_step_y;
          }
        } else {
          gz += step_z;
          t_max_z = (gz == sz_i) ? FLT_MAX : (t_max_z + t_delta_z);
          wz += step_z;
          if (wz == sz) {
            wz = 0;
            hash -= wrap_z_jump;
          } else if (wz < 0) {
            wz = sz - 1;
            hash += wrap_z_jump;
          } else {
            hash += step_z;
          }
        }
      }

      if ((hit_ptr[hash] & kHitCountMask) == 0U) {
        const int16_t occ_q = occ_ptr[hash];
        const uint8_t cur_m = miss_ptr[hash];
        if (occ_q < l_free_q) {
          if (cur_m != 0U) {
            continue;
          }
          miss_ptr[hash] = 1U;
          if (occ_q > l_min_q) {
            touched.push_back(hash);
          }
          miss_total += 1.0;
        } else if (occ_q < l_occ_q) {
          if (cur_m >= min_free_m) {
            continue;
          }
          if (cur_m == 0U) {
            touched.push_back(hash);
          }
          miss_ptr[hash] = static_cast<uint8_t>(cur_m + 1U);
          miss_total += 1.0;
        } else {
          if (cur_m >= max_miss_u8) {
            continue;
          }
          if (cur_m == 0U) {
            touched.push_back(hash);
          }
          miss_ptr[hash] = static_cast<uint8_t>(cur_m + 1U);
          miss_total += 1.0;
        }
      }
    }
  }
  runtime_stats_.miss_count += miss_total;
}

void ProbMap::castRaysParallel(const Vec3f & cur_odom, int max_miss_per_frame, int num_threads)
{
  const auto parallel_start = std::chrono::steady_clock::now();
  const double res = sc_.resolution;
  const double res_inv = sc_.resolution_inv;
  const double rmin = cfg_.raycast_range_min;
  const double ox = cur_odom.x();
  const double oy = cur_odom.y();
  const double oz = cur_odom.z();

  const int sx = sc_.map_size_i.x();
  const int sy = sc_.map_size_i.y();
  const int sz = sc_.map_size_i.z();
  const int stride_x = sc_.stride_x;
  const int stride_y = sc_.stride_y;
  const int wrap_x_jump = (sx - 1) * stride_x;
  const int wrap_y_jump = (sy - 1) * stride_y;
  const int wrap_z_jump = sz - 1;

  const int min_x = local_map_bound_min_i_.x();
  const int max_x = local_map_bound_max_i_.x();
  const int min_y = local_map_bound_min_i_.y();
  const int max_y = local_map_bound_max_i_.y();
  const int min_z = local_map_bound_min_i_.z();
  const int max_z = local_map_bound_max_i_.z();
  const int min_wx = min_wx_;
  const int min_wy = min_wy_;
  const int min_wz = min_wz_;

  const int16_t * occ_ptr = occupancy_buffer_.data();
  const int16_t l_free_q = l_free_q_;
  const int16_t l_occ_q = l_occ_q_;
  const int16_t l_min_q = l_min_q_;
  const uint8_t min_free_m = min_free_misses_;

  const uint8_t * hit_ptr = raycast_data_.hit_cnt.data();
  uint8_t * miss_ptr = raycast_data_.miss_cnt.data();
  const uint8_t max_miss_u8 = static_cast<uint8_t>(max_miss_per_frame);
  const auto & endpoints = raycast_data_.unique_endpoints;

  const int threads = std::max(1, num_threads);
  if (static_cast<int>(raycast_data_.thread_touched.size()) < threads) {
    raycast_data_.thread_touched.resize(static_cast<size_t>(threads));
  }
  for (int t = 0; t < threads; ++t) {
    raycast_data_.thread_touched[static_cast<size_t>(t)].clear();
  }

  double total_miss = 0.0;

#ifdef _OPENMP
#pragma omp parallel num_threads(threads) reduction(+ : total_miss)
  {
    const int tid = omp_get_thread_num();
    auto & local_touched = raycast_data_.thread_touched[static_cast<size_t>(tid)];

#pragma omp for schedule(static)
    for (int i = 0; i < static_cast<int>(endpoints.size()); ++i) {
      const auto & ep = endpoints[static_cast<size_t>(i)];
      const double epx = static_cast<double>(ep.px);
      const double epy = static_cast<double>(ep.py);
      const double epz = static_cast<double>(ep.pz);
      const double dx = epx - ox;
      const double dy = epy - oy;
      const double dz = epz - oz;
      const double dist_sq = dx * dx + dy * dy + dz * dz;
      if (dist_sq <= rmin * rmin + 1.0e-12) {
        continue;
      }

      double sx_d = ox;
      double sy_d = oy;
      double sz_d = oz;
      if (rmin > 0.0) {
        const double scale = rmin / std::sqrt(dist_sq);
        sx_d += dx * scale;
        sy_d += dy * scale;
        sz_d += dz * scale;
      }

      const int sx_i = posAxisToGlobalIndex(sx_d, res_inv);
      const int sy_i = posAxisToGlobalIndex(sy_d, res_inv);
      const int sz_i = posAxisToGlobalIndex(sz_d, res_inv);
      if (sx_i < min_x || sx_i > max_x || sy_i < min_y || sy_i > max_y || sz_i < min_z || sz_i > max_z) {
        continue;
      }

      int gx = ep.gx;
      int gy = ep.gy;
      int gz = ep.gz;
      int remaining = std::abs(sx_i - gx) + std::abs(sy_i - gy) + std::abs(sz_i - gz);
      if (remaining <= 0) {
        continue;
      }

      const int step_x = (sx_i > gx) ? 1 : ((sx_i < gx) ? -1 : 0);
      const int step_y = (sy_i > gy) ? 1 : ((sy_i < gy) ? -1 : 0);
      const int step_z = (sz_i > gz) ? 1 : ((sz_i < gz) ? -1 : 0);

      const double adx = std::abs(sx_d - epx);
      const double ady = std::abs(sy_d - epy);
      const double adz = std::abs(sz_d - epz);

      float t_delta_x = FLT_MAX;
      float t_max_x = FLT_MAX;
      if (step_x != 0 && adx > 1.0e-12) {
        const double inv = 1.0 / adx;
        t_delta_x = static_cast<float>(res * inv);
        t_max_x = static_cast<float>(std::abs(nextVoxelBoundary(gx, step_x, res) - epx) * inv);
      }

      float t_delta_y = FLT_MAX;
      float t_max_y = FLT_MAX;
      if (step_y != 0 && ady > 1.0e-12) {
        const double inv = 1.0 / ady;
        t_delta_y = static_cast<float>(res * inv);
        t_max_y = static_cast<float>(std::abs(nextVoxelBoundary(gy, step_y, res) - epy) * inv);
      }

      float t_delta_z = FLT_MAX;
      float t_max_z = FLT_MAX;
      if (step_z != 0 && adz > 1.0e-12) {
        const double inv = 1.0 / adz;
        t_delta_z = static_cast<float>(res * inv);
        t_max_z = static_cast<float>(std::abs(nextVoxelBoundary(gz, step_z, res) - epz) * inv);
      }

      int wx = (gx - min_x) + min_wx;
      if (wx >= sx)
        wx -= sx;
      int wy = (gy - min_y) + min_wy;
      if (wy >= sy)
        wy -= sy;
      int wz = (gz - min_z) + min_wz;
      if (wz >= sz)
        wz -= sz;
      int hash = ep.hash;
      const int hash_step_x = step_x * stride_x;
      const int hash_step_y = step_y * stride_y;

      while (remaining-- > 0) {
        if (t_max_x < t_max_y) {
          if (t_max_x < t_max_z) {
            gx += step_x;
            t_max_x = (gx == sx_i) ? FLT_MAX : (t_max_x + t_delta_x);
            wx += step_x;
            if (wx == sx) {
              wx = 0;
              hash -= wrap_x_jump;
            } else if (wx < 0) {
              wx = sx - 1;
              hash += wrap_x_jump;
            } else {
              hash += hash_step_x;
            }
          } else {
            gz += step_z;
            t_max_z = (gz == sz_i) ? FLT_MAX : (t_max_z + t_delta_z);
            wz += step_z;
            if (wz == sz) {
              wz = 0;
              hash -= wrap_z_jump;
            } else if (wz < 0) {
              wz = sz - 1;
              hash += wrap_z_jump;
            } else {
              hash += step_z;
            }
          }
        } else {
          if (t_max_y < t_max_z) {
            gy += step_y;
            t_max_y = (gy == sy_i) ? FLT_MAX : (t_max_y + t_delta_y);
            wy += step_y;
            if (wy == sy) {
              wy = 0;
              hash -= wrap_y_jump;
            } else if (wy < 0) {
              wy = sy - 1;
              hash += wrap_y_jump;
            } else {
              hash += hash_step_y;
            }
          } else {
            gz += step_z;
            t_max_z = (gz == sz_i) ? FLT_MAX : (t_max_z + t_delta_z);
            wz += step_z;
            if (wz == sz) {
              wz = 0;
              hash -= wrap_z_jump;
            } else if (wz < 0) {
              wz = sz - 1;
              hash += wrap_z_jump;
            } else {
              hash += step_z;
            }
          }
        }

        if ((hit_ptr[hash] & kHitCountMask) == 0U) {
          const int16_t occ_q = occ_ptr[hash];
          // Reserve one observation without exceeding the same per-voxel
          // cap as the serial traversal, including at the uint8_t limit.
          const uint8_t cap = occ_q < l_free_q ? 1U : occ_q < l_occ_q ? min_free_m : max_miss_u8;
          uint8_t count = __atomic_load_n(&miss_ptr[hash], __ATOMIC_RELAXED);
          while (count < cap) {
            if (__atomic_compare_exchange_n(&miss_ptr[hash],
                  &count,
                  static_cast<uint8_t>(count + 1U),
                  true,
                  __ATOMIC_RELAXED,
                  __ATOMIC_RELAXED)) {
              if (count == 0U && occ_q > l_min_q)
                local_touched.push_back(hash);
              total_miss += 1.0;
              break;
            }
          }
        }
      }
    }
  }
#endif
  runtime_stats_.raycast_parallel_time = elapsedMs(parallel_start);

  const auto merge_start = std::chrono::steady_clock::now();
  size_t add_count = 0;
  for (int t = 0; t < threads; ++t) {
    add_count += raycast_data_.thread_touched[static_cast<size_t>(t)].size();
  }
  auto & touched = raycast_data_.touched_hashes;
  if (touched.capacity() < touched.size() + add_count) {
    touched.reserve(touched.size() + add_count);
  }
  for (int t = 0; t < threads; ++t) {
    const auto & lt = raycast_data_.thread_touched[static_cast<size_t>(t)];
    touched.insert(touched.end(), lt.begin(), lt.end());
  }
  runtime_stats_.raycast_merge_time = elapsedMs(merge_start);
  runtime_stats_.miss_count += total_miss;
}

void ProbMap::markDirtyColumnFromHash(int hash_id)
{
  if (full_layer_refresh_required_ || dirty_column_flags_.empty()) {
    return;
  }
  const int sx = sc_.map_size_i.x();
  const int sy = sc_.map_size_i.y();
  const int sz = sc_.map_size_i.z();
  const int col = hash_id / sz;
  const int wx = col / sy;
  const int wy = col - wx * sy;
  int mx = wx - min_wx_;
  if (mx < 0) {
    mx += sx;
  }
  int my = wy - min_wy_;
  if (my < 0) {
    my += sy;
  }
  const int column_id = my * sx + mx;
  if (!dirty_column_flags_[column_id]) {
    dirty_column_flags_[column_id] = 1U;
    dirty_column_ids_.push_back(column_id);
  }
}

void ProbMap::markDirtyColumn(const Vec3i & id_g)
{
  if (full_layer_refresh_required_ || dirty_column_flags_.empty()) {
    return;
  }
  const int lx = id_g.x() - local_map_bound_min_i_.x();
  const int ly = id_g.y() - local_map_bound_min_i_.y();
  if (lx < 0 || ly < 0 || lx >= sc_.map_size_i.x() || ly >= sc_.map_size_i.y()) {
    full_layer_refresh_required_ = true;
    return;
  }
  const int column_id = ly * sc_.map_size_i.x() + lx;
  if (!dirty_column_flags_[column_id]) {
    dirty_column_flags_[column_id] = 1U;
    dirty_column_ids_.push_back(column_id);
  }
}

void ProbMap::clearDirtyColumns()
{
  for (const int column_id : dirty_column_ids_) {
    if (column_id >= 0 && column_id < static_cast<int>(dirty_column_flags_.size())) {
      dirty_column_flags_[column_id] = 0U;
    }
  }
  dirty_column_ids_.clear();
  full_layer_refresh_required_ = false;
}

void ProbMap::markAllDirtyColumns()
{
  full_layer_refresh_required_ = true;
  for (const int column_id : dirty_column_ids_) {
    if (column_id >= 0 && column_id < static_cast<int>(dirty_column_flags_.size())) {
      dirty_column_flags_[column_id] = 0U;
    }
  }
  dirty_column_ids_.clear();
}

void ProbMap::updateLocalBox(const Vec3f & cur_odom)
{
  std::lock_guard<std::mutex> lck(raycast_data_.raycast_range_mtx);

  Vec3i cur_odom_i;
  posToGlobalIndex(cur_odom, cur_odom_i);
  Vec3i local_updatebox_min_i = cur_odom_i - cfg_.half_local_update_box_i;
  Vec3i local_updatebox_max_i = cur_odom_i + cfg_.half_local_update_box_i;

  globalIndexToPos(local_updatebox_min_i, raycast_data_.local_update_box_min);
  globalIndexToPos(local_updatebox_max_i, raycast_data_.local_update_box_max);

  raycast_data_.local_update_box_max = raycast_data_.local_update_box_max.cwiseMin(local_map_bound_max_d_);
  raycast_data_.local_update_box_min = raycast_data_.local_update_box_min.cwiseMax(local_map_bound_min_d_);
}

void ProbMap::resetLocalMap()
{
  std::cout << YELLOW << " -- [Prob-Map] Clear all local map." << RESET << std::endl;
  std::fill(occupancy_buffer_.begin(), occupancy_buffer_.end(), l_unk_q_);
  std::fill(last_hit_time_rel_.begin(), last_hit_time_rel_.end(), 0.0f);
  std::fill(sub_z_minmax_.begin(), sub_z_minmax_.end(), kSubZUnset);
  if (!active_flags_.empty()) {
    std::fill(active_flags_.begin(), active_flags_.end(), 0U);
  }
  active_ids_.clear();
  repeated_hit_hashes_.clear();
  markAllDirtyColumns();
  raycast_data_.touched_hashes.clear();
  raycast_data_.unique_endpoints.clear();
  raycast_data_.batch_update_counter = 0;
  std::fill(raycast_data_.hit_cnt.begin(), raycast_data_.hit_cnt.end(), 0U);
  std::fill(raycast_data_.miss_cnt.begin(), raycast_data_.miss_cnt.end(), 0U);
}
