#pragma once

#include <cmath>
#include <stdexcept>
#include <vector>

namespace minco_planner::smac {
// A passage is an oriented transverse segment in the search map. Charge its
// incremental time once when the edge crosses the midpoint, not on every cell.
struct PassageTime
{
  bool along_y;
  double midpoint;
  double low;
  double high;
  double forward_s;
  double reverse_s;

  double delay(double x, double y, double nx, double ny) const
  {
    const double a = along_y ? y : x;
    const double b = along_y ? ny : nx;
    if ((a < midpoint) == (b < midpoint)) {
      return 0.0;
    }
    const double fraction = (midpoint - a) / (b - a);
    const double cross = along_y ? x + fraction * (nx - x) : y + fraction * (ny - y);
    return cross >= low && cross <= high ? (b > a ? forward_s : reverse_s) : 0.0;
  }

  static std::vector<PassageTime> parse(const std::vector<double> & values)
  {
    if (values.empty() || values.size() % 6 != 0) {
      throw std::invalid_argument("Expected passage tuples: axis, midpoint, low, high, +s, -s");
    }
    for (double v : values) {
      if (!std::isfinite(v)) {
        throw std::invalid_argument("Non-finite passage parameter");
      }
    }
    std::vector<PassageTime> result;
    for (size_t i = 0; i < values.size(); i += 6) {
      const double * p = values.data() + i;
      if ((p[0] != 0.0 && p[0] != 1.0) || p[2] >= p[3] || p[4] < 0 || p[5] < 0) {
        throw std::invalid_argument("Invalid passage bounds, direction or time");
      }
      result.push_back({p[0] == 1.0, p[1], p[2], p[3], p[4], p[5]});
    }
    return result;
  }
};
}  // namespace minco_planner::smac
