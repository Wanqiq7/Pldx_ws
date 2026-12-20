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

#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

#include <rog_map/esdf_map.h>
#include <rog_map/free_cnt_map.h>
#include <rog_map/inf_map.h>
#include <rog_map/performance_monitor.hpp>
#include <rog_map/rog_map_core/raycaster.h>
#include <rog_map/terrain_types.hpp>

namespace rog_map {
using super_utils::Pose;

class ProbMap : public SlidingMap
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  typedef std::shared_ptr<ProbMap> Ptr;

  ProbMap() = default;

  ~ProbMap() override = default;

  void initProbMap();

  bool isOccupied(const Vec3f & pos) const;

  bool isUnknown(const Vec3f & pos) const;

  bool isKnownFree(const Vec3f & pos) const;

  bool isOccupiedInflate(const Vec3f & pos) const;

  bool isUnknownInflate(const Vec3f & pos) const;

  bool isKnownFreeInflate(const Vec3f & pos) const;

  bool isFrontier(const Vec3f & pos) const;

  bool isFrontier(const Vec3i & id_g) const;

  // Query result
  GridType getGridType(Vec3i & id_g) const;

  GridType getGridType(const Vec3f & pos) const;

  GridType getInfGridType(const Vec3f & pos) const;

  double getMapValue(const Vec3f & pos) const;

  void boxSearch(
    const Vec3f & _box_min, const Vec3f & _box_max, const GridType & gt, vec_E<Vec3f> & out_points) const;

  void rawOccupiedBoxSearch(
    const Vec3f & _box_min, const Vec3f & _box_max, vec_E<Vec3f> & out_points) const;

  void boxSearchInflate(
    const Vec3f & box_min, const Vec3f & box_max, const GridType & gt, vec_E<Vec3f> & out_points) const;

  void boundBoxByLocalMap(Vec3f & box_min, Vec3f & box_max) const;

  Vec3f getLocalMapOrigin() const;

  Vec3f getLocalMapSize() const;

  double getResolution() const { return sc_.resolution; }

  double getInfResolution() const { return inf_map_ ? inf_map_->getResolution() : sc_.resolution; }

  void updateOccPointCloud(const PointCloud & input_cloud);

  void updateProbMap(const PointCloud & cloud, const Pose & sensor_pose, const Vec3f & map_center_pos);

  void setUpdateTime(double now);

  int mapWidth() const { return sc_.map_size_i.x(); }
  int mapHeight() const { return sc_.map_size_i.y(); }
  int mapDepth() const { return sc_.map_size_i.z(); }
  Vec3i localMapMinIndex() const { return local_map_bound_min_i_; }
  Vec3i localMapMaxIndex() const { return local_map_bound_max_i_; }
  Vec3f localMapMinPosition() const { return local_map_bound_min_d_; }
  Vec3f localMapMaxPosition() const { return local_map_bound_max_d_; }
  double cellLastHitTime(const Vec3i & id_g) const;
  double cellLastUpdateTime(const Vec3i & id_g) const;

  bool applyDecay(double now);

  void scanColumnVertical(int mx, int my, int z_min, int z_max, ColumnVerticalProfile & out) const;

  RuntimeStats runtimeStats() const { return runtime_stats_; }

protected:
  static constexpr float kLogOddsScale = 1000.0f;
  static constexpr double kInvLogOddsScale = 1.0 / 1000.0;
  static constexpr uint16_t kSubZUnset = 0x00FFU;
  static constexpr uint8_t kHitCountMask = 0x7FU;
  static constexpr uint8_t kEndpointQueuedFlag = 0x80U;

  rog_map::Config cfg_;
  InfMap::Ptr inf_map_;
  FreeCntMap::Ptr fcnt_map_;
  ESDFMap::Ptr esdf_map_;

  // Compact per-voxel storage (11 B/voxel vs 25+ B/voxel in V1):
  //   occupancy_buffer_: fixed-point log-odds (2 B)
  //   last_hit_time_rel_: relative seconds + 1.0f, 0.0f means never hit (4 B)
  //   sub_z_minmax_: packed uint8 min_q | (uint8 max_q << 8) within voxel [0, res] (2 B)
  //   active_flags_: decay active-list membership (1 B, only when active_list enabled)
  //   ray_hit_cnt_ / ray_miss_cnt_: per-batch raycast accumulators (2 B)
  std::vector<int16_t> occupancy_buffer_;
  std::vector<float> last_hit_time_rel_;
  std::vector<uint16_t> sub_z_minmax_;
  std::vector<int> active_ids_;
  std::vector<uint8_t> active_flags_;
  std::vector<int> repeated_hit_hashes_;
  std::vector<int> dirty_column_ids_;
  std::vector<uint8_t> dirty_column_flags_;
  bool full_layer_refresh_required_{true};

  int32_t l_hit_q_{0};
  int32_t l_miss_q_{0};
  int16_t l_min_q_{0};
  int16_t l_max_q_{0};
  int16_t l_occ_q_{0};
  int16_t l_free_q_{0};
  int16_t l_unk_q_{0};
  uint8_t min_free_misses_{1U};

  int min_wx_{0};
  int min_wy_{0};
  int min_wz_{0};

  double current_update_time_{0.0};
  double time_epoch_{0.0};
  bool time_epoch_set_{false};
  float current_update_time_rel_{0.0f};
  bool first_frame_cleared_{false};

  bool map_empty_{true};

  struct RayEndpoint
  {
    float px;
    float py;
    float pz;
    int gx;
    int gy;
    int gz;
    int hash;
  };

  struct RaycastData
  {
    std::vector<int> touched_hashes;
    std::vector<uint8_t> hit_cnt;   // bit 7: endpoint queued; bits 0..6: saturating hit count
    std::vector<uint8_t> miss_cnt;  // saturating miss count
    std::vector<RayEndpoint> unique_endpoints;
    std::vector<std::vector<int>> thread_touched;
    Vec3f cache_box_max, cache_box_min, local_update_box_max, local_update_box_min;
    int batch_update_counter{0};
    std::mutex raycast_range_mtx;
  } raycast_data_;

  RuntimeStats runtime_stats_;

  inline bool isKnownFreeQ(int16_t q) const noexcept { return q < l_free_q_; }
  inline bool isOccupiedQ(int16_t q) const noexcept { return q >= l_occ_q_; }
  inline bool isUnknownQ(int16_t q) const noexcept { return q >= l_free_q_ && q < l_occ_q_; }

  bool isKnownFree(const double & prob) const { return prob < cfg_.l_free; }
  bool isOccupied(const double & prob) const { return prob >= cfg_.l_occ; }
  bool isUnknown(const double & prob) const { return prob >= cfg_.l_free && prob < cfg_.l_occ; }

  void slideAllMap(const Vec3f & pos);
  void refreshRingMinCache();

  bool isOccupied(const Vec3i & id_g) const;
  bool isUnknown(const Vec3i & id_g) const;
  bool isKnownFree(const Vec3i & id_g) const;

  void resetCell(const int & hash_id) override;

  void probabilisticMapFromCache();

  inline GridType classifyProbQ(int16_t q) const noexcept
  {
    if (q >= l_occ_q_) {
      return GridType::OCCUPIED;
    }
    if (q < l_free_q_) {
      return GridType::KNOWN_FREE;
    }
    return GridType::UNKNOWN;
  }

  void updateCellStateFromHash(int hash_id, const GridType & from_type, const GridType & to_type);

  void hitPointUpdateHash(int hash_id, int hit_num);
  void missPointUpdateHash(int hash_id, int miss_num);

  void raycastProcess(const PointCloud & input_cloud, const Vec3f & cur_odom);
  void castRaysSerial(const Vec3f & cur_odom, int max_miss_per_frame);
  void castRaysParallel(const Vec3f & cur_odom, int max_miss_per_frame, int num_threads);

  inline uint8_t encodeSubZQuant(double z, int gz) const noexcept
  {
#ifdef ORIGIN_AT_CENTER
    const double z_bot = (static_cast<double>(gz) - 0.5) * sc_.resolution;
#else
    const double z_bot = static_cast<double>(gz) * sc_.resolution;
#endif
    const double frac = (z - z_bot) * sc_.resolution_inv;
    if (frac <= 0.0) {
      return 0U;
    }
    if (frac >= 1.0) {
      return 255U;
    }
    return static_cast<uint8_t>(frac * 255.0 + 0.5);
  }

  inline void decodeSubZ(uint16_t packed, int gz, float & z_min, float & z_max) const noexcept
  {
#ifdef ORIGIN_AT_CENTER
    const double z_bot = (static_cast<double>(gz) - 0.5) * sc_.resolution;
    const double z_center = static_cast<double>(gz) * sc_.resolution;
#else
    const double z_bot = static_cast<double>(gz) * sc_.resolution;
    const double z_center = (static_cast<double>(gz) + 0.5) * sc_.resolution;
#endif
    if (packed == kSubZUnset) {
      z_min = static_cast<float>(z_center);
      z_max = static_cast<float>(z_center);
      return;
    }
    constexpr double kInv255 = 1.0 / 255.0;
    const double q_min = static_cast<double>(packed & 0xFFU) * kInv255;
    const double q_max = static_cast<double>((packed >> 8U) & 0xFFU) * kInv255;
    z_min = static_cast<float>(z_bot + q_min * sc_.resolution);
    z_max = static_cast<float>(z_bot + q_max * sc_.resolution);
  }

  void updateSubZOnHit(int hash_id, double z, int gz, bool first_hit_in_batch);

  void markDirtyColumnFromHash(int hash_id);
  void markDirtyColumn(const Vec3i & id_g);
  void clearDirtyColumns();
  void markAllDirtyColumns();
  const std::vector<int> & dirtyColumnIds() const { return dirty_column_ids_; }
  bool fullLayerRefreshRequired() const { return full_layer_refresh_required_; }

  void updateLocalBox(const Vec3f & cur_odom);

  void resetLocalMap() override;
};

}  // namespace rog_map
