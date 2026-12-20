#pragma once

#include <cstdint>
#include <limits>

namespace rog_map {

enum class TerrainType : uint8_t
{
  UNKNOWN = 0,
  FLAT_GROUND = 1,
  SLOPE = 2,
  TUNNEL = 3,
  CLIFF_EDGE = 4,
  OBSTACLE = 5
};

struct VerticalRun
{
  int z_idx_bot{0};
  int z_idx_top{0};
  float z_min_exact{0.0f};
  float z_max_exact{0.0f};
  int occ_voxels{0};
  int free_above_to_next{0};
};

struct ColumnVerticalProfile
{
  static constexpr int kMaxRuns = 8;

  int observed_count{0};
  int occupied_count{0};
  int free_count{0};
  int occupied_z_index_min{std::numeric_limits<int>::max()};
  int occupied_z_index_max{std::numeric_limits<int>::min()};
  float occupied_z_min_abs{std::numeric_limits<float>::infinity()};
  float occupied_z_max_abs{-std::numeric_limits<float>::infinity()};
  float min_free_z{std::numeric_limits<float>::infinity()};
  float max_free_z{-std::numeric_limits<float>::infinity()};
  int free_below_first_occ{0};
  int contiguous_free_below_first_occ{0};
  double last_hit_time{0.0};
  int num_runs{0};
  VerticalRun runs[kMaxRuns];
};

}  // namespace rog_map
