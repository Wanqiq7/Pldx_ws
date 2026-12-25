#pragma once

#include <Eigen/Geometry>
#include <vector>

namespace rog_map {
struct MapSnapshot;
}

namespace minco_planner {

struct TerrainPolicy
{
  bool enable{true};
  double flat_slope_max_deg{8.0};
  double slope_full_deg{15.0};
  double slope_min_vel{1.0};
  double tunnel_max_vel{1.2};
  double cliff_max_vel{1.2};
  double cliff_slowdown_dist{0.7};
  double cliff_safe_dist{0.52};
  double cliff_weight{15000.0};
};

struct CliffRisk
{
  std::vector<Eigen::Vector2d> points;
  double safe_dist{0.0};
  double weight{0.0};
};

struct TerrainProfile
{
  Eigen::VectorXd limits;
  CliffRisk cliff;
};

TerrainProfile analyzeTerrain(const std::vector<Eigen::Vector3d> & path,
  const rog_map::MapSnapshot & field,
  const Eigen::Isometry3d & to_field,
  const TerrainPolicy & policy,
  double max_vel);

}  // namespace minco_planner
