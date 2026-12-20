#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <rog_map/projection_layer.hpp>
#include <rog_map/rog_map_core/point_index.hpp>

namespace rog_map {
struct ForegroundObservation
{
  double stamp{}, odomStamp{};
  uint64_t instance{}, epoch{}, mapSequence{};
  Eigen::Vector3f sensor = Eigen::Vector3f::Zero();
  std::vector<Eigen::Vector3f> hits;
  std::array<float, 72> range{};
  std::string frame;
  std::array<float, 72> nearReturn{};
  bool valid{false};
  bool seesThrough(const Eigen::Vector2d & point, double radius) const
  {
    const Eigen::Vector2d d = point - sensor.head<2>().cast<double>();
    const double distance = d.norm();
    if (!(distance > radius && radius > 0))
      return false;
    // Bound the entire disk inside each intersected sector. At its edges,
    // the last ray through the disk can end well before distance + radius.
    // A return beyond that edge is evidence, even beside a wall or a cart.
    constexpr double step = M_PI / 36.;
    const double bearing = std::atan2(d.y(), d.x()) / step;
    const double span = std::asin(radius / distance) / step;
    const int first = static_cast<int>(std::floor(bearing - span));
    const int last = static_cast<int>(std::floor(bearing + span));
    for (int i = first; i <= last; ++i) {
      // The ray nearest the centre direction has the farthest intersection.
      const double angle = step * std::max({0., i - bearing, bearing - (i + 1)});
      const double across = distance * std::sin(angle);
      const double far = distance * std::cos(angle) +
                         std::sqrt(std::max(0., radius * radius - across * across));
      const int j = (i + 72) % 72;
      if (!(range[j] > far) || (nearReturn[j] > 0 && nearReturn[j] <= far))
        return false;
    }
    return true;
  }
  static int sector(double x, double y)
  {
    return static_cast<int>(std::floor(std::atan2(y, x) * 36.0 / M_PI) + 72) % 72;
  }
};

inline ForegroundObservation currentHits(const std::vector<Eigen::Vector3f> & points,
  const std::vector<CellData> & cells,
  const std::vector<uint8_t> & mask,
  const Eigen::Vector2i & min_id,
  int width,
  double resolution,
  double low,
  double high,
  const Eigen::Vector3f & sensor)
{
  ForegroundObservation out;
  out.sensor = sensor;
  if (width <= 0 || mask.empty() || cells.size() != mask.size() || cells.size() % width != 0 ||
      cells.size() / width > std::numeric_limits<int>::max() || !sensor.allFinite() ||
      !std::isfinite(resolution) || resolution <= 0.)
    return out;
  const double inverse = 1.0 / resolution;
  if (!std::isfinite(inverse) || inverse > std::numeric_limits<float>::max())
    return out;
  const float inv_f = static_cast<float>(inverse);
  if (!(inv_f > 0.f))
    return out;
  const int height = static_cast<int>(cells.size() / width);
  const auto localIndex = [inv_f](float position, int minimum, int count) -> int64_t {
    const double product = position * inv_f;
    if (!std::isfinite(product) || product < std::numeric_limits<int>::min() ||
        product > std::numeric_limits<int>::max())
      return -1;
#ifndef ORIGIN_AT_CENTER
    // In the corner grid, the half-open window also bounds the product before truncation.
    if (product < minimum || product >= static_cast<double>(minimum) + count)
      return -1;
#endif
    const int64_t local = static_cast<int64_t>(posAxisToGlobalIndexF(position, inv_f)) - minimum;
    return local >= 0 && local < count ? local : -1;
  };
  for (const auto & p : points) {
    if (!p.allFinite())
      continue;
    const auto x = localIndex(p.x(), min_id.x(), width);
    const auto y = localIndex(p.y(), min_id.y(), height);
    if (x < 0 || y < 0)
      continue;
    const size_t idx = static_cast<size_t>(y) * width + x;
    Eigen::Vector2f d = (p - sensor).head<2>();
    const int sector = ForegroundObservation::sector(d.x(), d.y());
    auto & range = out.range[sector];
    // A farther ground return must not hide a closer vertical surface.
    auto & nearest = out.nearReturn[sector];
    if (p.z() >= sensor.z() - .12f && (!nearest || nearest > d.norm()))
      nearest = d.norm();
    range = std::max(range, d.norm());
    out.valid = true;
    if (!mask[idx])
      continue;
    const double ground = foregroundGroundZ(cells, width, static_cast<int>(x), static_cast<int>(y), low);
    if (!std::isfinite(ground) || (p.z() - ground >= low && p.z() - ground <= high))
      out.hits.push_back(p);
  }
  return out;
}
}  // namespace rog_map
