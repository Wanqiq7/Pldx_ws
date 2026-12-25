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

#include "rog_map/rog_map.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

#include <rog_map/map_registry.hpp>
#include <rog_map/rog_map_core/point_index.hpp>

using namespace rog_map;
using namespace super_utils;

namespace {

inline double elapsedMs(const std::chrono::steady_clock::time_point & start)
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

InterpolationMode parseInterpolationMode(const std::string & mode)
{
  if (mode == "quadratic" || mode == "QUADRATIC") {
    return InterpolationMode::QUADRATIC;
  }
  return InterpolationMode::BILINEAR;
}

std::vector<uint8_t> dilatePriorMask(const std::vector<uint8_t> & source, int width, int height, int radius)
{
  if (radius == 0) {
    return source;
  }
  std::vector<uint8_t> mask(source.size(), 1U);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      if (source[static_cast<size_t>(y) * width + x] != 0U) {
        continue;
      }
      const int x0 = std::max(0, x - radius);
      const int x1 = std::min(width - 1, x + radius);
      for (int ny = std::max(0, y - radius); ny <= std::min(height - 1, y + radius); ++ny) {
        const size_t row = static_cast<size_t>(ny) * width;
        std::fill_n(mask.begin() + row + x0, x1 - x0 + 1, 0U);
      }
    }
  }
  return mask;
}

}  // namespace

void ROGMap::init()
{
  initProbMap();

  layer_ = std::make_shared<ProjectionLayer>();
  field_ = std::make_shared<DynamicLayer>();
  query_ = std::make_shared<QueryAdapter>();
  performance_monitor_ = std::make_unique<PerformanceMonitor>();
  PerformanceConfig perf_cfg;
  perf_cfg.enable = cfg_.performance_enable;
  perf_cfg.detailed_csv_enable = cfg_.performance_detailed_csv_enable;
  perf_cfg.detailed_csv_path = cfg_.performance_detailed_csv_path;
  perf_cfg.summary_csv_enable = cfg_.performance_summary_csv_enable;
  perf_cfg.summary_csv_path = cfg_.performance_summary_csv_path;
  perf_cfg.run_id = cfg_.performance_run_id;
  perf_cfg.scenario = cfg_.performance_scenario;
  perf_cfg.variant = cfg_.performance_variant;
  perf_cfg.csv_flush_every_n = cfg_.performance_csv_flush_every_n;
  perf_cfg.print_enable = cfg_.performance_print_enable;
  perf_cfg.summary_rate = cfg_.performance_summary_rate;
  performance_monitor_->configure(perf_cfg);
  MapRegistry::set(query_);

  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    robot_state_.p = cfg_.fix_map_origin;
  }
  last_sensor_z_ = cfg_.fix_map_origin.z();
  last_scan_z_min_ = std::numeric_limits<int>::min();
  last_scan_z_max_ = std::numeric_limits<int>::max();

  if (cfg_.map_sliding_en) {
    slideAllMap(Vec3f(0, 0, 0));
  } else {
    local_map_bound_min_d_ = -cfg_.half_map_size_d + cfg_.fix_map_origin;
    local_map_bound_max_d_ = cfg_.half_map_size_d + cfg_.fix_map_origin;
    slideAllMap(cfg_.fix_map_origin);
  }

  if (cfg_.load_pcd_en) {
    string pcd_path = cfg_.pcd_name;
    PointCloud::Ptr pcd_map(new PointCloud);
    if (pcl::io::loadPCDFile(pcd_path, *pcd_map) == -1) {
      cout << YELLOW << "Load pcd file at: [" << cfg_.pcd_name << "] failed!" << RESET << endl;
      exit(-1);
    }
    updateOccPointCloud(*pcd_map);
    if (cfg_.esdf_en && esdf_map_) {
      esdf_map_->updateESDF3D(cfg_.fix_map_origin);
    }
    refreshLayers();
    refreshQuery();
    cout << BLUE << " -- [ROGMap]Load pcd file success with " << pcd_map->size() << " pts." << RESET
         << endl;
    map_empty_ = false;
  }
}

bool ROGMap::findNearestCellThat(const bool & is,
  const GridType & target_type,
  const Vec3f & start_pos,
  Vec3f & nearest_pt,
  const double & max_dis) const
{
  Vec3i start_id;
  posToGlobalIndex(start_pos, start_id);
  nearest_pt.setConstant(NAN);

  const int max_r = std::max(0, static_cast<int>(std::ceil(max_dis / cfg_.resolution)));
  const double max_dis_sq = max_dis * max_dis;
  double best_sq = max_dis_sq + 1.0;
  bool found = false;

  for (int r = 0; r <= max_r; ++r) {
    if (found && static_cast<double>(r) * cfg_.resolution > std::sqrt(best_sq) + cfg_.resolution) {
      break;
    }
    for (int dx = -r; dx <= r; ++dx) {
      for (int dy = -r; dy <= r; ++dy) {
        for (int dz = -r; dz <= r; ++dz) {
          if (std::max({std::abs(dx), std::abs(dy), std::abs(dz)}) != r) {
            continue;
          }
          const Vec3i q_id = start_id + Vec3i(dx, dy, dz);
          Vec3f q_pos;
          globalIndexToPos(q_id, q_pos);
          const double d_sq = (q_pos - start_pos).squaredNorm();
          if (d_sq > max_dis_sq || d_sq >= best_sq) {
            continue;
          }
          if ((getGridType(q_pos) == target_type) == is) {
            best_sq = d_sq;
            nearest_pt = q_pos;
            found = true;
          }
        }
      }
    }
  }
  return found;
}

bool ROGMap::findNearestInfCellThat(const bool & is,
  const GridType & target_type,
  const Vec3f & start_pos,
  Vec3f & nearest_pt,
  const double & max_dis) const
{
  Vec3i start_id;
  posToGlobalIndex(start_pos, start_id);
  nearest_pt.setConstant(NAN);

  const int max_r = std::max(0, static_cast<int>(std::ceil(max_dis / cfg_.resolution)));
  const double max_dis_sq = max_dis * max_dis;
  double best_sq = max_dis_sq + 1.0;
  bool found = false;

  for (int r = 0; r <= max_r; ++r) {
    if (found && static_cast<double>(r) * cfg_.resolution > std::sqrt(best_sq) + cfg_.resolution) {
      break;
    }
    for (int dx = -r; dx <= r; ++dx) {
      for (int dy = -r; dy <= r; ++dy) {
        for (int dz = -r; dz <= r; ++dz) {
          if (std::max({std::abs(dx), std::abs(dy), std::abs(dz)}) != r) {
            continue;
          }
          const Vec3i q_id = start_id + Vec3i(dx, dy, dz);
          Vec3f q_pos;
          globalIndexToPos(q_id, q_pos);
          const double d_sq = (q_pos - start_pos).squaredNorm();
          if (d_sq > max_dis_sq || d_sq >= best_sq) {
            continue;
          }
          if ((getInfGridType(q_pos) == target_type) == is) {
            best_sq = d_sq;
            nearest_pt = q_pos;
            found = true;
          }
        }
      }
    }
  }
  return found;
}

bool ROGMap::isLineFree(const rog_map::Vec3f & start_pt,
  const rog_map::Vec3f & end_pt,
  const bool & use_inf_map,
  const bool & use_unk_as_occ) const
{
  if (start_pt.array().isNaN().any() || end_pt.array().isNaN().any()) {
    return false;
  }
  raycaster::RayCaster raycaster;
  raycaster.setResolution((use_inf_map && inf_map_) ? cfg_.inflation_resolution : cfg_.resolution);
  Vec3f ray_pt;
  raycaster.setInput(start_pt, end_pt);
  while (raycaster.step(ray_pt)) {
    if (!use_unk_as_occ) {
      if (use_inf_map) {
        if (isOccupiedInflate(ray_pt)) {
          return false;
        }
      } else {
        if (isOccupied(ray_pt)) {
          return false;
        }
      }
    } else {
      if (use_inf_map) {
        if (isUnknownInflate(ray_pt) || isOccupiedInflate(ray_pt)) {
          return false;
        }
      } else {
        if (!isKnownFree(ray_pt)) {
          return false;
        }
      }
    }
  }
  return true;
}

bool ROGMap::isLineFree(const Vec3f & start_pt,
  const Vec3f & end_pt,
  const double & max_dis,
  const vec_Vec3i & neighbor_list) const
{
  raycaster::RayCaster raycaster;
  raycaster.setResolution(cfg_.resolution);
  Vec3f ray_pt;
  raycaster.setInput(start_pt, end_pt);
  while (raycaster.step(ray_pt)) {
    if (max_dis > 0 && (ray_pt - start_pt).norm() > max_dis) {
      return false;
    }

    if (neighbor_list.empty()) {
      if (isOccupied(ray_pt)) {
        return false;
      }
    } else {
      Vec3i ray_pt_id_g;
      posToGlobalIndex(ray_pt, ray_pt_id_g);
      for (const auto & nei : neighbor_list) {
        Vec3i shift_tmp = ray_pt_id_g + nei;
        if (isOccupied(shift_tmp)) {
          return false;
        }
      }
    }
  }
  return true;
}

bool ROGMap::isLineFree(const Vec3f & start_pt,
  const Vec3f & end_pt,
  Vec3f & free_local_goal,
  const double & max_dis,
  const vec_Vec3i & neighbor_list) const
{
  raycaster::RayCaster raycaster;
  raycaster.setResolution(cfg_.resolution);
  Vec3f ray_pt;
  raycaster.setInput(start_pt, end_pt);
  free_local_goal = start_pt;
  while (raycaster.step(ray_pt)) {
    free_local_goal = ray_pt;
    if (max_dis > 0 && (ray_pt - start_pt).norm() > max_dis) {
      return false;
    }

    if (neighbor_list.empty()) {
      if (isOccupied(ray_pt)) {
        return false;
      }
    } else {
      Vec3i ray_pt_id_g;
      posToGlobalIndex(ray_pt, ray_pt_id_g);
      for (const auto & nei : neighbor_list) {
        Vec3i shift_tmp = ray_pt_id_g + nei;
        if (isOccupied(shift_tmp)) {
          return false;
        }
      }
    }
  }
  free_local_goal = end_pt;
  return true;
}

void ROGMap::updateMap(const PointCloud & cloud, const Pose & pose)
{
  if (cfg_.ros_callback_en) {
    std::cout << YELLOW << "ROS callback is enabled, can not insert map from updateMap API." << RESET
              << std::endl;
    return;
  }

  if (cloud.empty()) {
    static int local_cnt = 0;
    if (local_cnt++ > 100) {
      cout << YELLOW << "No cloud input, please check the input topic." << RESET << endl;
      local_cnt = 0;
    }
    return;
  }

  updateRobotState(pose);
  updateMapInternal(cloud, pose);
}

void ROGMap::resetForFrontendEpoch(const Vec3f & origin)
{
  // Existing consumers retain the adapter across epochs. Withdraw the old field first.
  query_->update(nullptr, nullptr);
  resetLocalMap();
  if (cfg_.map_sliding_en) {
    slideAllMap(origin);
  } else {
    slideAllMap(cfg_.fix_map_origin);
  }
  first_frame_cleared_ = false;
  map_empty_ = true;
  last_sensor_z_ = origin.z();
  last_scan_z_min_ = std::numeric_limits<int>::min();
  last_scan_z_max_ = std::numeric_limits<int>::max();
  layer_ = std::make_shared<ProjectionLayer>();
  field_ = std::make_shared<DynamicLayer>();
  field_stale_ = true;
  invalidatePriorMapTransform(prior_map_);
  fused_projection_mask_.clear();
  fused_projection_values_.clear();
  prior_projection_mask_.clear();
  prior_dilated_mask_.clear();
  trail_prior_mask_.clear();
  dynamic_foreground_mask_.clear();
  {
    std::lock_guard<std::mutex> lock(robot_state_mutex_);
    robot_state_.p = origin;
    robot_state_.q = Quatf::Identity();
    robot_state_.yaw = 0.0;
    robot_state_.rcv = false;
  }
}

void ROGMap::updateMapInternal(const PointCloud & cloud, const Pose & pose)
{
  const Pose & sensor_pose = pose;
  last_sensor_z_ = sensor_pose.first.z();
  Vec3f map_center_pos = sensor_pose.first;
  if (cfg_.map_center_offset_enable) {
    const Quatf q_norm = sensor_pose.second.normalized();
    const Vec3f offset_world = q_norm * cfg_.map_center_offset;
    map_center_pos += offset_world;
  }
  const auto total_start = std::chrono::steady_clock::now();
  const double update_stamp = getSystemWalltimeNow();
  static uint64_t update_sequence = 0;
  const uint64_t this_update_sequence = ++update_sequence;
  const uint64_t projection_sequence_before = projection_sequence_;
  const uint64_t mask_sequence_before = mask_sequence_;
  const uint64_t field_sequence_before = field_sequence_;
  const double now = update_stamp;
  setUpdateTime(now);
  updateProbMap(cloud, sensor_pose, map_center_pos);
  runtime_stats_.stamp = update_stamp;
  runtime_stats_.update_seq = static_cast<double>(this_update_sequence);
  runtime_stats_.update_robot_state_time = 0.0;
  if (performance_monitor_) {
    performance_monitor_->fillInputStats(runtime_stats_);
  }

  bool decay_changed = false;
  if (cfg_.decay_en) {
    const auto decay_start = std::chrono::steady_clock::now();
    decay_changed = applyDecay(now);
    runtime_stats_.decay_time = elapsedMs(decay_start);
  }
  if (decay_changed && cfg_.esdf_en && esdf_map_) {
    esdf_map_->updateESDF3D(map_center_pos);
  }

  const auto layers_start = std::chrono::steady_clock::now();
  refreshLayers(&cloud);
  runtime_stats_.refresh_layers_time = elapsedMs(layers_start);
  const auto query_start = std::chrono::steady_clock::now();
  refreshQuery();
  runtime_stats_.query_refresh_time = elapsedMs(query_start);
  runtime_stats_.projection_sequence_delta =
    static_cast<double>(projection_sequence_ - projection_sequence_before);
  runtime_stats_.mask_sequence_delta = static_cast<double>(mask_sequence_ - mask_sequence_before);
  runtime_stats_.field_sequence_delta = static_cast<double>(field_sequence_ - field_sequence_before);
  runtime_stats_.total_update_time = elapsedMs(total_start);
  runtime_stats_.cpu_thread_hint = static_cast<double>(std::max(1U, std::thread::hardware_concurrency()));
  if (performance_monitor_) {
    performance_monitor_->stats() = runtime_stats_;
    performance_monitor_->observeUpdate(runtime_stats_);
  }
}

void ROGMap::refreshLayers(const PointCloud * cloud)
{
  const auto config_start = std::chrono::steady_clock::now();
  const auto withdrawProjection = [this](const char * reason) {
    fused_projection_mask_.clear();
    fused_projection_values_.clear();
    prior_projection_mask_.clear();
    prior_dilated_mask_.clear();
    trail_prior_mask_.clear();
    dynamic_foreground_mask_.clear();
    field_stale_ = true;
    runtime_stats_.dynamic_foreground_count = 0.0;
    runtime_stats_.projection_refresh_reason = reason;
  };
  if (!cfg_.layer_en || !layer_) {
    withdrawProjection("layer_disabled");
    return;
  }

  ProjectionLayerConfig layer_cfg;
  layer_cfg.unknown_as_occupied = cfg_.unknown_as_occupied;
  layer_cfg.min_observed_voxels = cfg_.min_observed_voxels;
  layer_cfg.surface_height_delta_max = cfg_.surface_height_delta_max;
  layer_cfg.wall_height_delta_min = cfg_.wall_height_delta_min;
  layer_cfg.wall_occupancy_ratio_min = cfg_.wall_occupancy_ratio_min;
  layer_cfg.tunnel_height_delta_min = cfg_.tunnel_height_delta_min;
  layer_cfg.tunnel_height_delta_max = cfg_.tunnel_height_delta_max;
  layer_cfg.tunnel_occupancy_ratio_max = cfg_.tunnel_occupancy_ratio_max;
  layer_cfg.passable_cost = static_cast<uint8_t>(std::clamp(cfg_.passable_cost, 0, 252));
  layer_cfg.passable_as_free = cfg_.passable_as_free;
  layer_cfg.hysteresis_en = cfg_.layer_hysteresis_en;
  layer_cfg.hysteresis_count = cfg_.layer_hysteresis_count;
  layer_cfg.obstacle_hold_time = cfg_.layer_obstacle_hold_time;
  layer_cfg.mask_filter_en = cfg_.layer_mask_filter_en;
  layer_cfg.fill_occ_min = cfg_.layer_fill_occ_min;
  layer_cfg.denoise_occ_max = cfg_.layer_denoise_occ_max;

  layer_cfg.terrain_seg_enable = cfg_.terrain_seg_enable;
  layer_cfg.surface_thickness_max = cfg_.terrain_surface_thickness_max;
  layer_cfg.flat_slope_max_deg = cfg_.terrain_flat_slope_max_deg;
  layer_cfg.slope_max_deg = cfg_.terrain_slope_max_deg;
  layer_cfg.slope_residual_max = cfg_.terrain_slope_residual_max;
  layer_cfg.cliff_height_min = cfg_.terrain_cliff_height_min;
  layer_cfg.cliff_shadow_check = cfg_.terrain_cliff_shadow_check;
  layer_cfg.cliff_free_air_margin = cfg_.terrain_cliff_free_air_margin;
  layer_cfg.plane_fit_radius = cfg_.terrain_plane_fit_radius;
  layer_cfg.plane_fit_min_neighbors = cfg_.terrain_plane_fit_min_neighbors;
  layer_cfg.tunnel_clearance_min = cfg_.terrain_tunnel_clearance_min;
  layer_cfg.tunnel_clearance_max = cfg_.terrain_tunnel_clearance_max;
  layer_cfg.tunnel_min_free_voxels = cfg_.terrain_tunnel_min_free_voxels;
  layer_cfg.slope_cost = static_cast<uint8_t>(std::clamp(cfg_.terrain_slope_cost, 0, 252));
  layer_cfg.tunnel_cost = static_cast<uint8_t>(std::clamp(cfg_.terrain_tunnel_cost, 0, 252));

  const int width = mapWidth();
  const int height = mapHeight();
  const double res = getResolution();
  const Vec3i min_id = localMapMinIndex();
  const Vec3f min_pos = localMapMinPosition();
  const Eigen::Vector2d origin(min_pos.x() - 0.5 * res, min_pos.y() - 0.5 * res);

  int z_min = 0;
  int z_max = 0;
  if (cfg_.terrain_seg_enable && cfg_.terrain_robot_relative_z) {
    posToGlobalIndex(last_sensor_z_ + cfg_.terrain_scan_z_rel_min, z_min);
    posToGlobalIndex(last_sensor_z_ + cfg_.terrain_scan_z_rel_max, z_max);
  } else {
    posToGlobalIndex(cfg_.scan_z_min_abs, z_min);
    posToGlobalIndex(cfg_.scan_z_max_abs, z_max);
  }
  if (z_min > z_max) {
    std::swap(z_min, z_max);
  }
  z_min = std::max(z_min, localMapMinIndex().z());
  z_max = std::min(z_max, localMapMaxIndex().z());
  const bool z_window_changed = (z_min != last_scan_z_min_ || z_max != last_scan_z_max_);
  last_scan_z_min_ = z_min;
  last_scan_z_max_ = z_max;

  const ProjectionSlideResult slide_result = layer_->syncSlidingWindow(
    width, height, res, Eigen::Vector2i(min_id.x(), min_id.y()), origin, layer_cfg);
  const bool geometry_changed = slide_result.full_refresh_required || z_window_changed;
  const size_t cell_count =
    static_cast<size_t>(std::max(0, width)) * static_cast<size_t>(std::max(0, height));

  const auto & dirty_columns = dirtyColumnIds();
  projection_dirty_scratch_.clear();
  projection_dirty_scratch_.reserve(dirty_columns.size() + slide_result.dirty_columns.size());
  projection_dirty_scratch_.insert(
    projection_dirty_scratch_.end(), dirty_columns.begin(), dirty_columns.end());
  projection_dirty_scratch_.insert(
    projection_dirty_scratch_.end(), slide_result.dirty_columns.begin(), slide_result.dirty_columns.end());

  const double dirty_ratio = std::clamp(cfg_.dirty_full_ratio, 0.0, 1.0);
  const bool dirty_over_ratio =
    cell_count > 0 &&
    projection_dirty_scratch_.size() > static_cast<size_t>(dirty_ratio * static_cast<double>(cell_count));
  const bool explicit_full_refresh = fullLayerRefreshRequired();
  const bool force_full_refresh =
    geometry_changed || explicit_full_refresh || !cfg_.dirty_column_en || dirty_over_ratio;
  const bool has_dirty_update =
    cfg_.dirty_column_en && !projection_dirty_scratch_.empty() && !force_full_refresh;

  runtime_stats_.projection_config_time = elapsedMs(config_start);
  runtime_stats_.projection_cell_count = static_cast<double>(cell_count);
  runtime_stats_.projection_z_min_id = static_cast<double>(z_min);
  runtime_stats_.projection_z_max_id = static_cast<double>(z_max);
  runtime_stats_.projection_z_layers = static_cast<double>(std::max(0, z_max - z_min + 1));
  runtime_stats_.projection_geometry_changed = geometry_changed ? 1.0 : 0.0;
  runtime_stats_.projection_full_layer_required = fullLayerRefreshRequired() ? 1.0 : 0.0;
  runtime_stats_.projection_dirty_column_enabled = cfg_.dirty_column_en ? 1.0 : 0.0;
  runtime_stats_.projection_dirty_over_ratio = dirty_over_ratio ? 1.0 : 0.0;

  const auto projection_start = std::chrono::steady_clock::now();
  ProjectionUpdateStats projection_stats;

  if (cfg_.terrain_seg_enable) {
    auto profile_scanner = [this, z_min, z_max](int mx, int my, ColumnVerticalProfile & prof) {
      this->scanColumnVertical(mx, my, z_min, z_max, prof);
    };
    if (force_full_refresh) {
      const auto full_start = std::chrono::steady_clock::now();
      layer_->updateFullTerrain3D(
        width, height, res, origin, current_update_time_, layer_cfg, profile_scanner, &projection_stats);
      runtime_stats_.projection_update_full_time = elapsedMs(full_start);
      runtime_stats_.full_layer_refresh_count += 1.0;
      if (geometry_changed) {
        runtime_stats_.projection_refresh_reason = "full_geometry_changed";
      } else if (explicit_full_refresh) {
        runtime_stats_.projection_refresh_reason = "full_required";
      } else if (!cfg_.dirty_column_en) {
        runtime_stats_.projection_refresh_reason = "full_dirty_disabled";
      } else if (dirty_over_ratio) {
        runtime_stats_.projection_refresh_reason = "full_dirty_over_ratio";
      } else {
        runtime_stats_.projection_refresh_reason = "full_required";
      }
    } else if (has_dirty_update) {
      const auto dirty_start = std::chrono::steady_clock::now();
      layer_->updateDirtyTerrain3D(width,
        height,
        res,
        origin,
        current_update_time_,
        layer_cfg,
        profile_scanner,
        projection_dirty_scratch_,
        false,
        &projection_stats);
      runtime_stats_.projection_update_dirty_time = elapsedMs(dirty_start);
      runtime_stats_.dirty_layer_update_count += 1.0;
      runtime_stats_.projection_refresh_reason = "dirty_update";
    } else {
      runtime_stats_.projection_no_update_count += 1.0;
      runtime_stats_.projection_refresh_reason = "no_dirty";
    }
  } else {
    auto legacy_scanner = [this, z_min, z_max](int mx, int my) {
      ColumnVerticalProfile prof;
      this->scanColumnVertical(mx, my, z_min, z_max, prof);
      ColumnStats stats;
      stats.observed_count = prof.observed_count;
      stats.occupied_count = prof.occupied_count;
      stats.occupied_z_index_min = prof.occupied_z_index_min;
      stats.occupied_z_index_max = prof.occupied_z_index_max;
      stats.occupied_z_min_abs = static_cast<double>(prof.occupied_z_min_abs);
      stats.occupied_z_max_abs = static_cast<double>(prof.occupied_z_max_abs);
      stats.last_hit_time = prof.last_hit_time;
      stats.last_update_time = prof.last_hit_time;
      return stats;
    };
    if (force_full_refresh) {
      const auto full_start = std::chrono::steady_clock::now();
      layer_->updateFull(
        width, height, res, origin, current_update_time_, layer_cfg, legacy_scanner, &projection_stats);
      runtime_stats_.projection_update_full_time = elapsedMs(full_start);
      runtime_stats_.full_layer_refresh_count += 1.0;
      if (geometry_changed) {
        runtime_stats_.projection_refresh_reason = "full_geometry_changed";
      } else if (explicit_full_refresh) {
        runtime_stats_.projection_refresh_reason = "full_required";
      } else if (!cfg_.dirty_column_en) {
        runtime_stats_.projection_refresh_reason = "full_dirty_disabled";
      } else if (dirty_over_ratio) {
        runtime_stats_.projection_refresh_reason = "full_dirty_over_ratio";
      } else {
        runtime_stats_.projection_refresh_reason = "full_required";
      }
    } else if (has_dirty_update) {
      const auto dirty_start = std::chrono::steady_clock::now();
      layer_->updateDirty(width,
        height,
        res,
        origin,
        current_update_time_,
        layer_cfg,
        legacy_scanner,
        projection_dirty_scratch_,
        false,
        &projection_stats);
      runtime_stats_.projection_update_dirty_time = elapsedMs(dirty_start);
      runtime_stats_.dirty_layer_update_count += 1.0;
      runtime_stats_.projection_refresh_reason = "dirty_update";
    } else {
      runtime_stats_.projection_no_update_count += 1.0;
      runtime_stats_.projection_refresh_reason = "no_dirty";
    }
  }

  if (!force_full_refresh) {
    for (const int hash : repeated_hit_hashes_) {
      Vec3i id;
      hashIdToGlobalIndex(hash, id);
      if (id.z() >= z_min && id.z() <= z_max) {
        layer_->refreshHitTime(id.x() - min_id.x(), id.y() - min_id.y(), current_update_time_);
      }
    }
  }
  runtime_stats_.projection_time = elapsedMs(projection_start);
  runtime_stats_.projection_total_time = runtime_stats_.projection_time;
  if (projection_stats.update_full_time_ms > 0.0) {
    runtime_stats_.projection_update_full_time = projection_stats.update_full_time_ms;
  }
  if (projection_stats.update_dirty_time_ms > 0.0) {
    runtime_stats_.projection_update_dirty_time = projection_stats.update_dirty_time_ms;
  }
  runtime_stats_.projection_mask_filter_time = projection_stats.mask_filter_time_ms;
  runtime_stats_.projection_value_mask_time = projection_stats.value_mask_time_ms;
  runtime_stats_.dirty_column_count = static_cast<double>(projection_dirty_scratch_.size());

  const bool projection_scanned = force_full_refresh || has_dirty_update;
  const bool time_clear_changed = layer_->advanceObstacleClearance(current_update_time_, layer_cfg);
  const bool layer_updated = projection_scanned || time_clear_changed;
  if (layer_updated) {
    ++projection_sequence_;
  }
  if (projection_scanned) {
    clearDirtyColumns();
  }
  if (!projection_scanned && time_clear_changed) {
    runtime_stats_.projection_refresh_reason = "time_clear";
  }

  // A live-only field cannot certify foreground when a prior is required.
  // Keep integrating live evidence, but require a successful lookup on this
  // update, even if the last transform is still cached.
  const bool prior_enabled = cfg_.prior_map_enable;
  bool transform_initialized = false;
  bool prior_changed = false;
  if (prior_enabled) {
    PriorMapTransform2D transform;
    if (!prior_map_.loaded || !getPriorMapTransform(transform)) {
      withdrawProjection("prior_unavailable");
      return;
    }
    const bool was_ready = prior_map_.transform_ready;
    const bool updated = updatePriorMapTransform(prior_map_, transform);
    transform_initialized = !was_ready && updated;
    prior_changed = refreshPriorMapProjectionCache(
      prior_map_, min_id.x(), min_id.y(), width, height, res, origin.x(), origin.y());
    if (!prior_map_.projection_cache_ready || prior_map_.cached_mask.size() != cell_count) {
      withdrawProjection("prior_unavailable");
      return;
    }
  }
  const bool prior_visualization_invalid = prior_projection_mask_.size() != cell_count;
  if (prior_changed || prior_visualization_invalid) {
    if (prior_enabled && prior_map_.projection_cache_ready && prior_map_.cached_mask.size() == cell_count) {
      prior_projection_mask_ = prior_map_.cached_mask;
    } else {
      prior_projection_mask_.assign(cell_count, 1U);
    }
  }
  if (transform_initialized && prior_map_.projection_cache_ready) {
    const auto occupied_count =
      std::count(prior_map_.cached_mask.begin(), prior_map_.cached_mask.end(), 0U);
    std::cout << "[PriorMap] initialized local projection cache " << width << "x" << height << " at " << res
              << " m/cell, occupied=" << occupied_count << std::endl;
  }

  const bool fused_buffer_invalid = fused_projection_mask_.size() != layer_->mask().size() ||
                                    fused_projection_values_.size() != layer_->values().size();
  // A fresh hit can also restore an expired cell without changing its 3D occupancy.
  const bool foreground_fusion_changed =
    rebuildDynamicForeground(prior_enabled, prior_changed || prior_visualization_invalid, cloud);
  const bool need_fuse =
    layer_updated || prior_changed || fused_buffer_invalid || foreground_fusion_changed;
  bool mask_changed = false;
  if (need_fuse) {
    mask_changed = rebuildFusedProjection(prior_enabled, slide_result.window_moved);
  }
  if (mask_changed) {
    ++mask_sequence_;
  }
  runtime_stats_.projection_sequence = static_cast<double>(projection_sequence_);
  runtime_stats_.layer_mask_changed = mask_changed ? 1.0 : 0.0;
  runtime_stats_.mask_sequence = static_cast<double>(mask_sequence_);

  if (cfg_.performance_enable) {
    const auto count_start = std::chrono::steady_clock::now();
    runtime_stats_.layer_mask_occupied_count = 0.0;
    runtime_stats_.layer_mask_free_count = 0.0;
    for (const auto mask : fused_projection_mask_) {
      if (mask == 0U) {
        runtime_stats_.layer_mask_occupied_count += 1.0;
      } else {
        runtime_stats_.layer_mask_free_count += 1.0;
      }
    }
    runtime_stats_.occupied_count = 0.0;
    runtime_stats_.unknown_count = 0.0;
    runtime_stats_.passable_count = 0.0;
    runtime_stats_.free_count = 0.0;
    runtime_stats_.terrain_flat_count = 0.0;
    runtime_stats_.terrain_slope_count = 0.0;
    runtime_stats_.terrain_tunnel_count = 0.0;
    runtime_stats_.terrain_cliff_count = 0.0;
    runtime_stats_.terrain_obstacle_count = 0.0;
    runtime_stats_.projection_thin_surface_count = projection_stats.thin_surface_count;
    runtime_stats_.projection_vertical_wall_count = projection_stats.vertical_wall_count;
    runtime_stats_.projection_hollow_tunnel_count = projection_stats.hollow_tunnel_count;
    runtime_stats_.projection_ambiguous_occupied_count = projection_stats.ambiguous_occupied_count;
    runtime_stats_.projection_empty_column_count = projection_stats.empty_column_count;
    runtime_stats_.projection_insufficient_observation_count =
      projection_stats.insufficient_observation_count;
    for (const auto & cell : layer_->cells()) {
      switch (cell.type) {
      case CellType::OCCUPIED:
        runtime_stats_.occupied_count += 1.0;
        break;
      case CellType::UNKNOWN:
        runtime_stats_.unknown_count += 1.0;
        break;
      case CellType::PASSABLE:
        runtime_stats_.passable_count += 1.0;
        break;
      case CellType::FREE:
        runtime_stats_.free_count += 1.0;
        break;
      }
      switch (cell.terrain) {
      case TerrainType::FLAT_GROUND:
        runtime_stats_.terrain_flat_count += 1.0;
        break;
      case TerrainType::SLOPE:
        runtime_stats_.terrain_slope_count += 1.0;
        break;
      case TerrainType::TUNNEL:
        runtime_stats_.terrain_tunnel_count += 1.0;
        break;
      case TerrainType::CLIFF_EDGE:
        runtime_stats_.terrain_cliff_count += 1.0;
        break;
      case TerrainType::OBSTACLE:
        runtime_stats_.terrain_obstacle_count += 1.0;
        break;
      case TerrainType::UNKNOWN:
        break;
      }
    }
    runtime_stats_.projection_count_cells_time = elapsedMs(count_start);
  }

  const bool field_geometry_changed =
    !field_ ||
    !field_->matchesGeometry(layer_->width(), layer_->height(), layer_->resolution(), layer_->origin());
  const bool should_update_field = cfg_.field_en && field_ && !layer_->empty() &&
                                   (mask_changed || field_geometry_changed || !field_->isValid());

  runtime_stats_.field_enabled = cfg_.field_en ? 1.0 : 0.0;
  runtime_stats_.field_dirty_before = 0.0;
  runtime_stats_.field_period_ready = 1.0;
  runtime_stats_.field_should_update = should_update_field ? 1.0 : 0.0;
  if (should_update_field) {
    const auto field_start = std::chrono::steady_clock::now();
    FieldBuildStats field_stats;
    field_stale_ = true;
    field_->update(layer_->width(),
      layer_->height(),
      layer_->resolution(),
      layer_->origin(),
      fused_projection_mask_,
      cfg_.field_inflation_radius,
      cfg_.field_max_distance,
      cfg_.field_min_distance,
      cfg_.field_clamp_distance_en,
      parseInterpolationMode(cfg_.field_interpolation),
      &field_stats);
    const double previous_field_update_time = last_field_update_time_;
    last_field_update_time_ = current_update_time_;
    last_field_stamp_ = current_update_time_;
    ++field_sequence_;
    field_stale_ = false;
    runtime_stats_.field_time = elapsedMs(field_start);
    runtime_stats_.field_update_from_mask_time = field_stats.total_time_ms;
    runtime_stats_.field_edt_positive_time = field_stats.edt_positive_time_ms;
    runtime_stats_.field_inverse_mask_time = field_stats.inverse_mask_time_ms;
    runtime_stats_.field_edt_negative_time = field_stats.edt_negative_time_ms;
    runtime_stats_.field_distance_fill_time = field_stats.distance_fill_time_ms;
    runtime_stats_.field_copy_time = field_stats.commit_time_ms;
    runtime_stats_.field_actual_update = 1.0;
    runtime_stats_.field_skip_reason = "none";
    runtime_stats_.field_update_count = 1.0;
    runtime_stats_.field_update_interval_ms =
      std::isfinite(previous_field_update_time)
        ? std::max(0.0, current_update_time_ - previous_field_update_time) * 1000.0
        : 0.0;
    runtime_stats_.field_update_hz_window = runtime_stats_.field_update_interval_ms > 1.0e-6
                                              ? 1000.0 / runtime_stats_.field_update_interval_ms
                                              : 0.0;
  } else {
    runtime_stats_.field_time = 0.0;
    runtime_stats_.field_actual_update = 0.0;
    if (!cfg_.field_en || !field_) {
      runtime_stats_.field_skip_reason = "disabled";
      runtime_stats_.field_skip_disabled_count = 1.0;
    } else if (layer_->empty()) {
      runtime_stats_.field_skip_reason = "layer_empty";
      runtime_stats_.field_skip_layer_empty_count = 1.0;
    } else if (!mask_changed && !field_geometry_changed && field_->isValid()) {
      runtime_stats_.field_skip_reason = "mask_unchanged";
    } else {
      runtime_stats_.field_skip_reason = "unknown";
      field_stale_ = true;
    }
    runtime_stats_.field_skipped_count = 1.0;
  }
  runtime_stats_.field_sequence = static_cast<double>(field_sequence_);
}

bool ROGMap::rebuildFusedProjection(bool prior_enabled, bool window_moved)
{
  if (!layer_ || layer_->empty()) {
    const bool had_data = !fused_projection_mask_.empty();
    fused_projection_mask_.clear();
    fused_projection_values_.clear();
    prior_projection_mask_.clear();
    return had_data;
  }

  const auto & dyn_mask = layer_->mask();
  const auto & dyn_vals = layer_->values();
  const size_t n = dyn_mask.size();
  const bool use_prior = prior_enabled && prior_map_.loaded && prior_map_.transform_ready &&
                         prior_map_.projection_cache_ready && prior_map_.cached_mask.size() == n;

  bool changed = window_moved || (fused_projection_mask_.size() != n);
  fused_projection_mask_.resize(n, 1U);
  fused_projection_values_.resize(n, 0U);

  const uint8_t * dm = dyn_mask.data();
  const uint8_t * dv = dyn_vals.data();
  const uint8_t * pm = use_prior ? prior_map_.cached_mask.data() : nullptr;
  uint8_t * fm = fused_projection_mask_.data();
  uint8_t * fv = fused_projection_values_.data();

  if (use_prior) {
    const bool clear_trails =
      cfg_.foreground_enable && cfg_.foreground_trail_clear_time > 0.0 && trail_prior_mask_.size() == n;
    const auto & cells = layer_->cells();
    for (size_t i = 0; i < n; ++i) {
      const bool prior_occ = (pm[i] == 0U);
      const auto & cell = cells[i];
      const bool clear_trail = clear_trails && clearForegroundTrail(i, cell);
      const uint8_t nm = prior_occ ? 0U : (clear_trail ? 1U : dm[i]);
      const uint8_t nv = prior_occ ? 254U : (clear_trail ? 0U : dv[i]);
      if (fm[i] != nm) {
        changed = true;
        fm[i] = nm;
      }
      fv[i] = nv;
    }
  } else {
    for (size_t i = 0; i < n; ++i) {
      const uint8_t nm = dm[i];
      if (fm[i] != nm) {
        changed = true;
        fm[i] = nm;
      }
      fv[i] = dv[i];
    }
  }
  return changed;
}

bool ROGMap::foregroundTrailExpired(const CellData & cell) const
{
  if (cell.raw_type != CellType::OCCUPIED || cell.raw_terrain != TerrainType::OBSTACLE) {
    return false;
  }
  if (!std::isfinite(cell.foreground_last_hit_time)) {
    return cell.height_delta < 0.03f && cell.last_hit_time > 0.0 &&
           current_update_time_ - cell.last_hit_time > cfg_.foreground_trail_clear_time;
  }
  return cell.last_hit_time > cell.foreground_last_hit_time + 1e-3 &&
         current_update_time_ - cell.foreground_last_hit_time > cfg_.foreground_trail_clear_time;
}

bool ROGMap::clearForegroundTrail(size_t index, const CellData & cell) const
{
  if (trail_prior_mask_[index] == 0U) {
    return false;
  }
  if (cell.raw_type == CellType::FREE || cell.raw_type == CellType::PASSABLE) {
    return cell.type == CellType::OCCUPIED;
  }
  if (cell.raw_type != CellType::OCCUPIED) {
    return false;
  }
  if (cell.raw_terrain == TerrainType::CLIFF_EDGE) {
    // Occlusion alone must not clear a cliff. Require a later return in the same cell.
    return std::isfinite(cell.foreground_last_hit_time) &&
           cell.last_hit_time > cell.foreground_last_hit_time + 1e-3 &&
           current_update_time_ - cell.foreground_last_hit_time > cfg_.foreground_trail_clear_time;
  }
  return foregroundTrailExpired(cell);
}

void ROGMap::refreshForegroundHitTimes(const PointCloud & cloud)
{
  const int width = layer_->width();
  const int height = layer_->height();
  const Vec3i min_id = localMapMinIndex();
  const float res_inv = static_cast<float>(sc_.resolution_inv);
  const auto & cells = layer_->cells();
  const double min_height = std::min(cfg_.foreground_min_height_above_ground, 0.05);
  const Eigen::Vector2d low = layer_->origin();
  const Eigen::Vector2d high = low + getResolution() * Eigen::Vector2d(width, height);
  for (const auto & point : cloud) {
    if (!(point.x >= low.x() && point.x <= high.x() && point.y >= low.y() && point.y <= high.y()) ||
        !std::isfinite(point.z)) {
      continue;
    }
    const int x = posAxisToGlobalIndexF(point.x, res_inv) - min_id.x();
    const int y = posAxisToGlobalIndexF(point.y, res_inv) - min_id.y();
    if (x < 0 || x >= width || y < 0 || y >= height) {
      continue;
    }
    const size_t index = static_cast<size_t>(y) * width + x;
    const auto & cell = cells[index];
    if (trail_prior_mask_[index] == 0U || cell.raw_type != CellType::OCCUPIED ||
        (cell.raw_terrain != TerrainType::OBSTACLE && cell.raw_terrain != TerrainType::CLIFF_EDGE) ||
        cell.foreground_last_hit_time == current_update_time_) {
      continue;
    }
    const double height_above_ground = point.z - foregroundGroundZ(cells, width, x, y, min_height);
    if (height_above_ground >= min_height &&
        height_above_ground <= cfg_.foreground_max_height_above_ground) {
      layer_->refreshForegroundHitTime(x, y, current_update_time_);
    }
  }
}

bool ROGMap::rebuildDynamicForeground(bool prior_enabled, bool prior_changed, const PointCloud * cloud)
{
  if (!cfg_.foreground_enable || !layer_ || layer_->empty()) {
    dynamic_foreground_mask_.clear();
    runtime_stats_.dynamic_foreground_count = 0.0;
    return false;
  }

  const int width = layer_->width();
  const int height = layer_->height();
  const size_t n = static_cast<size_t>(width) * static_cast<size_t>(height);
  const bool use_prior = prior_enabled && prior_map_.loaded && prior_map_.transform_ready &&
                         prior_map_.projection_cache_ready && prior_map_.cached_mask.size() == n;

  if (use_prior && (prior_changed || prior_dilated_mask_.size() != n || trail_prior_mask_.size() != n)) {
    const int rad = std::clamp(cfg_.foreground_prior_dilate_cells, 0, 8);
    prior_dilated_mask_ = dilatePriorMask(prior_map_.cached_mask, width, height, rad);
    trail_prior_mask_ = dilatePriorMask(prior_map_.cached_mask, width, height, 1);
  } else if (!use_prior) {
    prior_dilated_mask_.clear();
    trail_prior_mask_.clear();
  }

  const bool clear_trails = use_prior && cfg_.foreground_trail_clear_time > 0.0;
  if (clear_trails && cloud) {
    refreshForegroundHitTimes(*cloud);
  }

  dynamic_foreground_mask_.assign(n, 0U);
  const auto & cells = layer_->cells();
  const uint8_t * prior_dil = use_prior ? prior_dilated_mask_.data() : nullptr;
  const double max_age = cfg_.foreground_max_age;
  double fg_cnt = 0.0;
  bool fusion_changed = false;
  const bool fused_ready = fused_projection_mask_.size() == n && fused_projection_values_.size() == n;

  for (size_t i = 0; i < n; ++i) {
    const auto & cell = cells[i];
    if (cell.raw_type != CellType::OCCUPIED ||
        (cell.raw_terrain != TerrainType::OBSTACLE && cell.raw_terrain != TerrainType::CLIFF_EDGE)) {
      continue;
    }
    const bool expired = clear_trails && clearForegroundTrail(i, cell);
    if (clear_trails && fused_ready && trail_prior_mask_[i] != 0U &&
        (fused_projection_mask_[i] != (expired ? 1U : cell.mask) ||
          fused_projection_values_[i] != (expired ? 0U : cell.value))) {
      fusion_changed = true;
    }
    const bool is_fg_terrain = cell.raw_terrain == TerrainType::OBSTACLE ||
                               (cell.raw_terrain == TerrainType::CLIFF_EDGE &&
                                 cell.height_delta >= cfg_.foreground_min_height_above_ground);
    if (!is_fg_terrain || (prior_dil && prior_dil[i] == 0U)) {
      continue;
    }
    const double last_hit = clear_trails && std::isfinite(cell.foreground_last_hit_time)
                              ? cell.foreground_last_hit_time
                              : cell.last_hit_time;
    if (expired || (last_hit > 0.0 && current_update_time_ - last_hit > max_age)) {
      continue;
    }
    dynamic_foreground_mask_[i] = 1U;
    fg_cnt += 1.0;
  }
  runtime_stats_.dynamic_foreground_count = fg_cnt;
  return fusion_changed;
}

void ROGMap::extractDynamicForegroundCloud(vec_E<Vec3f> & out_points) const
{
  out_points.clear();
  if (!cfg_.foreground_enable || !layer_ || layer_->empty() || dynamic_foreground_mask_.empty()) {
    return;
  }

  const int width = layer_->width();
  const int height = layer_->height();
  const size_t n = static_cast<size_t>(width) * static_cast<size_t>(height);
  if (dynamic_foreground_mask_.size() != n || layer_->cells().size() != n) {
    return;
  }

  const int sx = sc_.map_size_i.x();
  const int sy = sc_.map_size_i.y();
  const int sz = sc_.map_size_i.z();
  const int z_min = std::max(last_scan_z_min_, local_map_bound_min_i_.z());
  const int z_max = std::min(last_scan_z_max_, local_map_bound_max_i_.z());
  if (z_min > z_max) {
    return;
  }

  const double res = sc_.resolution;
#ifdef ORIGIN_AT_CORNER
  const double half_cell = 0.5;
#else
  const double half_cell = 0.0;
#endif
  const Vec3i min_id = local_map_bound_min_i_;
  const int wz0 = wrapAxisToStorage(z_min, 2);
  const auto & cells = layer_->cells();

  for (int my = 0; my < height; ++my) {
    const size_t row = static_cast<size_t>(my) * static_cast<size_t>(width);
    const double py = (static_cast<double>(min_id.y() + my) + half_cell) * res;
    int wy = min_wy_ + my;
    if (wy >= sy) {
      wy -= sy;
    }
    for (int mx = 0; mx < width; ++mx) {
      const size_t idx = row + static_cast<size_t>(mx);
      if (dynamic_foreground_mask_[idx] == 0U) {
        continue;
      }

      // Estimate local ground Z from nearby non-obstacle terrain cells, falling back to column base
      double z_ground_ref = std::numeric_limits<double>::quiet_NaN();
      for (int rad = 1; rad <= 5 && !std::isfinite(z_ground_ref); ++rad) {
        for (int dy = -rad; dy <= rad && !std::isfinite(z_ground_ref); ++dy) {
          const int ny = my + dy;
          if (ny < 0 || ny >= height) {
            continue;
          }
          for (int dx = -rad; dx <= rad; ++dx) {
            if (std::abs(dx) != rad && std::abs(dy) != rad) {
              continue;
            }
            const int nx = mx + dx;
            if (nx < 0 || nx >= width) {
              continue;
            }
            const auto & nbr =
              cells[static_cast<size_t>(ny) * static_cast<size_t>(width) + static_cast<size_t>(nx)];
            if ((nbr.terrain == TerrainType::FLAT_GROUND || nbr.terrain == TerrainType::SLOPE ||
                  nbr.terrain == TerrainType::TUNNEL) &&
                std::isfinite(nbr.ground_z)) {
              z_ground_ref = static_cast<double>(nbr.ground_z);
              break;
            }
          }
        }
      }
      if (!std::isfinite(z_ground_ref) && std::isfinite(cells[idx].occupied_z_min_abs)) {
        z_ground_ref = static_cast<double>(cells[idx].occupied_z_min_abs);
      }

      const double px = (static_cast<double>(min_id.x() + mx) + half_cell) * res;
      int wx = min_wx_ + mx;
      if (wx >= sx) {
        wx -= sx;
      }
      const int16_t * col_ptr = occupancy_buffer_.data() + wx * sc_.stride_x + wy * sc_.stride_y;
      int wz = wz0;
      for (int gz = z_min; gz <= z_max; ++gz) {
        if (isOccupiedQ(col_ptr[wz])) {
          const double pz = (static_cast<double>(gz) + half_cell) * res;
          if (!std::isfinite(z_ground_ref) ||
              (pz >= z_ground_ref + cfg_.foreground_min_height_above_ground &&
                pz <= z_ground_ref + cfg_.foreground_max_height_above_ground)) {
            out_points.emplace_back(px, py, pz);
          }
        }
        if (++wz == sz) {
          wz = 0;
        }
      }
    }
  }
}

void ROGMap::refreshQuery()
{
  if (!query_) {
    return;
  }
  // Withdrawing the previous snapshot makes the ROS observer send a stamped
  // invalid scan. A valid scan with zero hits would imply observed free space.
  if (!layer_ || layer_->empty() || fused_projection_mask_.empty()) {
    query_->update(nullptr, nullptr);
    return;
  }

  const auto alloc_start = std::chrono::steady_clock::now();
  auto snapshot = std::make_shared<MapSnapshot>();
  runtime_stats_.query_snapshot_alloc_time = elapsedMs(alloc_start);
  snapshot->sequence = ++snapshot_sequence_;
  snapshot->snapshot_sequence = snapshot->sequence;
  snapshot->projection_sequence = projection_sequence_;
  snapshot->mask_sequence = mask_sequence_;
  snapshot->stamp = current_update_time_;
  snapshot->width = layer_->width();
  snapshot->height = layer_->height();
  snapshot->resolution = layer_->resolution();
  snapshot->origin_x = layer_->origin().x();
  snapshot->origin_y = layer_->origin().y();

  const auto values_start = std::chrono::steady_clock::now();
  snapshot->values = fused_projection_values_;
  runtime_stats_.query_copy_values_time = elapsedMs(values_start);

  const auto meta_start = std::chrono::steady_clock::now();
  const auto & cells = layer_->cells();
  const size_t n = cells.size();
  snapshot->types.resize(n);
  snapshot->terrain_types.resize(n);
  snapshot->ground_z.resize(n);
  snapshot->slope_deg.resize(n);
  snapshot->obstacle_sources.resize(n);
  snapshot->height_deltas.resize(n);
  snapshot->confidence.resize(n);
  for (size_t i = 0; i < n; ++i) {
    const auto & c = cells[i];
    const bool free = fused_projection_mask_[i] != 0U;
    const bool cleared = free && c.mask == 0U;
    auto terrain = c.terrain;
    if (cleared || (free && (terrain == TerrainType::CLIFF_EDGE || terrain == TerrainType::OBSTACLE))) {
      terrain = TerrainType::UNKNOWN;
    } else if (!free && c.hole_filled) {
      terrain = TerrainType::OBSTACLE;
    }
    snapshot->types[i] = static_cast<uint8_t>(cleared ? CellType::FREE : c.type);
    snapshot->terrain_types[i] = static_cast<uint8_t>(terrain);
    const bool cliff = terrain == TerrainType::CLIFF_EDGE;
    const bool measured = (c.col_flags & col_flags::kHasGround) != 0U;
    // Floating roofs also use CellData::ground_z, but have no measured floor.
    snapshot->ground_z[i] = measured && (free || cliff) && std::isfinite(c.ground_z)
                              ? c.ground_z
                              : std::numeric_limits<float>::quiet_NaN();
    snapshot->slope_deg[i] = free && measured ? c.slope_deg : 0.0f;
    if (cliff && (dynamic_foreground_mask_.empty() || !dynamic_foreground_mask_[i])) {
      snapshot->has_cliff_edge = true;
    }
    uint8_t source =
      prior_projection_mask_.size() == n && prior_projection_mask_[i] == 0U ? obstacle_source::kPrior : 0U;
    if (c.mask == 0U && fused_projection_mask_[i] == 0U) {
      source |= obstacle_source::kLive;
      if (c.occupied_clear_deadline > 0.) {
        source |= obstacle_source::kHeld;
      }
      if (c.hole_filled) {
        source |= obstacle_source::kFilled;
      }
    }
    snapshot->obstacle_sources[i] = source;
    snapshot->height_deltas[i] = c.height_delta;
    snapshot->confidence[i] = c.confidence;
  }
  snapshot->dynamic_foreground = dynamic_foreground_mask_;
  runtime_stats_.query_copy_types_height_delta_confidence_time = elapsedMs(meta_start);

  const bool field_valid =
    field_ && field_->isValid() &&
    field_->matchesGeometry(layer_->width(), layer_->height(), layer_->resolution(), layer_->origin()) &&
    !field_stale_;
  snapshot->field_sequence = field_sequence_;
  snapshot->field_stamp = last_field_stamp_;
  if (field_valid) {
    snapshot->distances = field_->distances();
    snapshot->field_stale = false;
    snapshot->field_max_distance = field_->maxDistance();
    snapshot->field_min_distance = field_->minDistance();
    snapshot->field_clamp_distance = field_->clampDistanceEnabled();
    snapshot->interpolation = field_->interpolationMode();
  } else {
    snapshot->distances.clear();
    snapshot->field_stale = true;
    if (field_) {
      snapshot->field_max_distance = field_->maxDistance();
      snapshot->field_min_distance = field_->minDistance();
      snapshot->field_clamp_distance = field_->clampDistanceEnabled();
      snapshot->interpolation = field_->interpolationMode();
    }
  }
  query_->update(snapshot, field_);
}

RobotState ROGMap::getRobotState() const
{
  std::lock_guard<std::mutex> lock(robot_state_mutex_);
  return robot_state_;
}

void ROGMap::updateRobotState(const Pose & pose)
{
  std::lock_guard<std::mutex> lock(robot_state_mutex_);
  robot_state_.p = pose.first;
  robot_state_.q = pose.second;
  robot_state_.rcv_time = getSystemWalltimeNow();
  robot_state_.rcv = true;
  robot_state_.yaw = get_yaw_from_quaternion<double>(pose.second);
}
