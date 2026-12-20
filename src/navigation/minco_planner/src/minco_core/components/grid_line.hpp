#pragma once

#include "minco_core/cost_values.hpp"
#include "minco_core/planning_deadline.hpp"
#include "rog_map/map_query_interface.hpp"

#include <Eigen/LU>
#include <cmath>
#include <limits>

namespace minco_planner {

// Traverse every grid crossing, including both cardinal cells at a corner.
// Derive the grid axes from cell centres so rotated priors and ROG frames work too.
inline bool gridLineFree(const rog_map::MapQueryInterface & map,
  const Eigen::Vector3d & a,
  const Eigen::Vector3d & b,
  bool allowUnknown)
{
  unsigned x, y, endX, endY;
  if (!a.allFinite() || !b.allFinite() || !map.worldToMap(a.x(), a.y(), x, y) ||
      !map.worldToMap(b.x(), b.y(), endX, endY)) {
    return false;
  }
  const auto free = [&](unsigned i, unsigned j) {
    const auto cost = map.value(i, j);
    return cost == cost_values::NO_INFORMATION ? allowUnknown
                                               : cost < cost_values::INSCRIBED_INFLATED_OBSTACLE;
  };
  if (!free(x, y)) {
    return false;
  }
  if (x == endX && y == endY) {
    return true;
  }

  const auto centre = [&](unsigned i, unsigned j) {
    Eigen::Vector2d p;
    map.mapToWorld(i, j, p.x(), p.y());
    return p;
  };
  const auto origin = centre(0, 0);
  Eigen::Matrix2d axes;
  axes.col(0) = centre(1, 0) - origin;
  axes.col(1) = centre(0, 1) - origin;
  if (!axes.allFinite() || std::abs(axes.determinant()) < 1e-16) {
    return false;
  }
  const Eigen::Matrix2d inverse = axes.inverse();
  const Eigen::Vector2d from = inverse * (a.head<2>() - origin);
  const Eigen::Vector2d delta = inverse * (b - a).head<2>();
  const int sx = x < endX ? 1 : -1;
  const int sy = y < endY ? 1 : -1;
  constexpr double infinity = std::numeric_limits<double>::infinity();
  while (x != endX || y != endY) {
    PlanningDeadline::check();
    const double tx = x == endX ? infinity : (x + .5 * sx - from.x()) / delta.x();
    const double ty = y == endY ? infinity : (y + .5 * sy - from.y()) / delta.y();
    if (!std::isfinite(std::min(tx, ty))) {
      return false;
    }
    const bool stepX = tx <= ty + 1e-10;
    const bool stepY = ty <= tx + 1e-10;
    if (stepX && stepY && (!free(x + sx, y) || !free(x, y + sy))) {
      return false;
    }
    if (stepX) {
      x += sx;
    }
    if (stepY) {
      y += sy;
    }
    if (!free(x, y)) {
      return false;
    }
  }
  return true;
}

}  // namespace minco_planner
