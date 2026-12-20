#pragma once

#include <algorithm>
#include <cmath>

namespace rog_map {

// The map origin is a cell boundary, EDT samples are at cell centres.
// Hold the nearest sample constant only within the outer half-cell.
struct FieldCoordinate
{
  int index;
  double fraction;
  bool constant;

  bool locate(double position, double origin, double resolution, int count)
  {
    if (count < 2 || !std::isfinite(resolution) || resolution <= 0.0 ||
        !(position >= origin && position < origin + count * resolution)) {
      return false;
    }
    const double pixel = (position - origin) / resolution - 0.5;
    constant = pixel < 0.0 || pixel > count - 1.0;
    const double bounded = std::clamp(pixel, 0.0, count - 1.0);
    index = std::min(static_cast<int>(bounded), count - 2);
    fraction = bounded - index;
    return true;
  }
};

}  // namespace rog_map
