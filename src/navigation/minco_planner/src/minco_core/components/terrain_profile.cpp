#include "minco_core/components/terrain_profile.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "rog_map/query_adapter.hpp"
#include "rog_map/terrain_types.hpp"

namespace minco_planner {
namespace {
using Eigen::Vector2d;
using rog_map::MapSnapshot;
using rog_map::TerrainType;

// Count distinct cells even when two consecutive samples land in the same cell.
struct Hits
{
  std::array<int, 3> cells{};
  size_t count{0};
  void add(int idx)
  {
    if (count < cells.size() &&
        std::find(cells.begin(), cells.begin() + count, idx) == cells.begin() + count) {
      cells[count++] = idx;
    }
  }
  bool enough() const { return count == cells.size(); }
};

bool dynamic(const MapSnapshot & f, int idx)
{
  return !f.dynamic_foreground.empty() && f.dynamic_foreground[idx] != 0U;
}

// A 5 cm step has its upper surface at the edge height. On RMUC the lip is
// 4.7 cm above the deck, but the floor beyond the lip is another 30 cm down.
// Use the local drop, bounded so a deeper floor cannot admit an unrelated tier.
float highSideThreshold(const MapSnapshot & f, int x, int y)
{
  const float rim = f.ground_z[y * f.width + x];
  float low = rim;
  const int r = static_cast<int>(std::ceil(0.30 / f.resolution));
  for (int j = std::max(0, y - r); j <= std::min(f.height - 1, y + r); ++j) {
    for (int i = std::max(0, x - r); i <= std::min(f.width - 1, x + r); ++i) {
      const int idx = j * f.width + i;
      if (!dynamic(f, idx) && static_cast<TerrainType>(f.terrain_types[idx]) != TerrainType::CLIFF_EDGE) {
        low = std::min(low, f.ground_z[idx]);
      }
    }
  }
  return rim - std::clamp((rim - low) * 0.5f, 0.02f, 0.07f);
}
}  // namespace

TerrainProfile analyzeTerrain(const std::vector<Eigen::Vector3d> & path,
  const MapSnapshot & f,
  const Eigen::Isometry3d & to_field,
  const TerrainPolicy & policy,
  double max_vel)
{
  TerrainProfile result;
  if (!policy.enable || path.size() < 2 || f.terrain_types.empty() || f.resolution <= 0.) {
    return result;
  }
  result.limits = Eigen::VectorXd::Constant(path.size() - 1, max_vel);
  auto & cliff = result.cliff;
  cliff.safe_dist = policy.cliff_safe_dist;
  cliff.weight = policy.cliff_weight;
  const Vector2d origin(f.origin_x, f.origin_y);
  const double radius = std::max(policy.cliff_slowdown_dist, cliff.safe_dist);
  const auto grid = [&](const Vector2d & p) -> Eigen::Vector2i {
    return ((p - origin) / f.resolution).array().floor().cast<int>();
  };
  const auto index = [&](const Eigen::Vector2i & cell) {
    return cell.x() < 0 || cell.y() < 0 || cell.x() >= f.width || cell.y() >= f.height
             ? -1
             : cell.y() * f.width + cell.x();
  };
  // Invert the same planar map used to query the field at planner z = 0.
  const Eigen::Matrix2d rotation = to_field.linear().topLeftCorner<2, 2>();
  const Vector2d offset = to_field.translation().head<2>();
  const Eigen::Matrix2d inverse = rotation.inverse();
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const Vector2d a = rotation * path[i].head<2>() + offset;
    const Vector2d b = rotation * path[i + 1].head<2>() + offset;
    const Vector2d delta = b - a;
    const int steps = std::max(1, static_cast<int>(std::ceil(delta.norm() / f.resolution)));
    const Vector2d side = 0.18 * Vector2d(-delta.y(), delta.x()).normalized();
    Hits slope, tunnel;
    double steepest = 0.;
    std::vector<std::pair<Vector2d, float>> ground;
    for (int k = 0; k <= steps; ++k) {
      const Vector2d p = a + (static_cast<double>(k) / steps) * delta;
      float z = std::numeric_limits<float>::quiet_NaN();
      for (int probe : {0, -1, 1}) {
        const int idx = index(grid(p + probe * side));
        if (idx < 0 || dynamic(f, idx)) {
          continue;
        }
        const auto type = static_cast<TerrainType>(f.terrain_types[idx]);
        if (type == TerrainType::TUNNEL) {
          tunnel.add(idx);
        }
        const double angle = f.slope_deg.empty() ? 0. : f.slope_deg[idx];
        if (type == TerrainType::SLOPE ||
            (type == TerrainType::TUNNEL && angle > policy.flat_slope_max_deg)) {
          slope.add(idx);
          steepest = std::max(steepest, angle);
        }
        if (f.has_cliff_edge && type != TerrainType::CLIFF_EDGE && !std::isfinite(z)) {
          z = f.ground_z[idx];
        }
      }
      if (std::isfinite(z)) {
        ground.emplace_back(p, z);
      }
    }
    double & limit = result.limits[i];
    if (slope.enough()) {
      const double range = std::max(1., policy.slope_full_deg - policy.flat_slope_max_deg);
      const double u = std::clamp((steepest - policy.flat_slope_max_deg) / range, 0., 1.);
      limit -= std::max(0., max_vel - policy.slope_min_vel) * u;
    }
    if (tunnel.enough()) {
      limit = std::min(limit, policy.tunnel_max_vel);
    }
    if (ground.empty()) {
      continue;
    }
    // Scan the expanded segment box once, instead of a full window per sample.
    const auto lo = grid(a.cwiseMin(b).array() - radius);
    const auto hi = grid(a.cwiseMax(b).array() + radius);
    for (int y = std::max(0, lo.y()); y <= std::min(f.height - 1, hi.y()); ++y) {
      for (int x = std::max(0, lo.x()); x <= std::min(f.width - 1, hi.x()); ++x) {
        const int idx = y * f.width + x;
        if (static_cast<TerrainType>(f.terrain_types[idx]) != TerrainType::CLIFF_EDGE || dynamic(f, idx) ||
            !std::isfinite(f.ground_z[idx])) {
          continue;
        }
        const Vector2d edge = origin + f.resolution * Vector2d(x + .5, y + .5);
        const float threshold = highSideThreshold(f, x, y);
        double distance2 = std::numeric_limits<double>::infinity();
        for (const auto & [p, z] : ground) {
          if (z >= threshold) {
            distance2 = std::min(distance2, (p - edge).squaredNorm());
          }
        }
        if (distance2 > radius * radius) {
          continue;
        }
        if (distance2 < policy.cliff_slowdown_dist * policy.cliff_slowdown_dist) {
          limit = std::min(limit, policy.cliff_max_vel);
        }
        const Vector2d point = inverse * (edge - offset);
        if (std::none_of(cliff.points.begin(), cliff.points.end(), [&](const Vector2d & other) {
              return (point - other).squaredNorm() < 0.15 * 0.15;
            })) {
          cliff.points.push_back(point);
        }
      }
    }
  }
  return result;
}
}  // namespace minco_planner
