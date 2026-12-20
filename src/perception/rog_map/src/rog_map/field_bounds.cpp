#include <rog_map/query_adapter.hpp>

#include "field_coordinates.hpp"

#include <algorithm>
#include <cmath>

namespace rog_map {
namespace {

// Bernstein controls of an interpolant restricted to [lo, hi]. The middle
// control is f(lo) + (hi-lo)*f'(lo)/2. They bound the entire polynomial,
// including quadratic undershoot between nonnegative EDT samples.
struct Range
{
  double lo;
  double hi;
};

void controls(const double in[3], Range range, bool quadratic, double out[3])
{
  const auto control = [&](double a, double b) {
    const double m = .5 * (a + b);
    if (!quadratic) {
      return (1. - m) * in[1] + m * in[2];
    }
    return .5 * (a * b - m) * in[0] + (1. - a * b) * in[1] + .5 * (a * b + m) * in[2];
  };
  out[0] = control(range.lo, range.lo);
  out[1] = control(range.lo, range.hi);
  out[2] = control(range.hi, range.hi);
}

bool patchClear(const MapSnapshot & s, int x, int y, Range u, Range v, double limit)
{
  const bool quadratic = s.interpolation == InterpolationMode::QUADRATIC && x > 0 && y > 0;
  const int first = quadratic ? 0 : 1;
  double rows[3][3]{};
  for (int j = first; j < 3; ++j) {
    double values[3]{};
    for (int i = first; i < 3; ++i) {
      values[i] = s.distances[static_cast<size_t>(y + j - 1) * s.width + x + i - 1];
    }
    controls(values, u, quadratic, rows[j]);
  }
  for (int i = 0; i < 3; ++i) {
    const double column[3] = {rows[0][i], rows[1][i], rows[2][i]};
    double bound[3];
    controls(column, v, quadratic, bound);
    for (double d : bound) {
      if (!std::isfinite(d) || d <= limit) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace

bool boxHasClearance(
  const MapSnapshot & s, const Eigen::Vector2d & low, const Eigen::Vector2d & high, double limit)
{
  const auto n = static_cast<size_t>(s.width) * static_cast<size_t>(s.height);
  if (s.values.size() != n || s.distances.size() != n || (low.array() > high.array()).any() ||
      !std::isfinite(limit) || (s.field_clamp_distance && !(s.field_max_distance > limit))) {
    return false;
  }
  FieldCoordinate x0, y0, x1, y1;
  if (!x0.locate(low.x(), s.origin_x, s.resolution, s.width) ||
      !y0.locate(low.y(), s.origin_y, s.resolution, s.height) ||
      !x1.locate(high.x(), s.origin_x, s.resolution, s.width) ||
      !y1.locate(high.y(), s.origin_y, s.resolution, s.height)) {
    return false;
  }

  // The value layer is cell-based, with boundaries half a pixel away
  // from interpolation knots. Unknown handling belongs to the projection.
  const auto cell = [](double pos, double origin, double resolution, int size) {
    return std::min(size - 1, static_cast<int>((pos - origin) / resolution));
  };
  const int left = cell(low.x(), s.origin_x, s.resolution, s.width);
  const int right = cell(high.x(), s.origin_x, s.resolution, s.width);
  const int bottom = cell(low.y(), s.origin_y, s.resolution, s.height);
  const int top = cell(high.y(), s.origin_y, s.resolution, s.height);
  for (int y = bottom; y <= top; ++y) {
    for (int x = left; x <= right; ++x) {
      const auto cost = s.values[static_cast<size_t>(y) * s.width + x];
      if (cost == 253U || cost == 254U) {
        return false;
      }
    }
  }
  for (int y = y0.index; y <= y1.index; ++y) {
    const Range v{y == y0.index ? y0.fraction : 0., y == y1.index ? y1.fraction : 1.};
    for (int x = x0.index; x <= x1.index; ++x) {
      const Range u{x == x0.index ? x0.fraction : 0., x == x1.index ? x1.fraction : 1.};
      if (!patchClear(s, x, y, u, v, limit)) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace rog_map
