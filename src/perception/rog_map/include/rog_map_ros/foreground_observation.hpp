#pragma once
#include <array>
#include <cmath>
#include <rog_map/projection_layer.hpp>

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
    const int span = static_cast<int>(std::ceil(std::asin(radius / distance) * 36 / M_PI));
    const int center = sector(d.x(), d.y());
    for (int i = -span; i <= span; ++i) {
      const int j = (center + i + 72) % 72;
      if (!(range[j] > distance + radius) || (nearReturn[j] > 0 && nearReturn[j] <= distance + radius))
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
  const Eigen::Vector2d & origin,
  int width,
  double resolution,
  double low,
  double high,
  const Eigen::Vector3f & sensor)
{
  ForegroundObservation out;
  out.sensor = sensor;
  if (width <= 0 || !(resolution > 0) || mask.empty() || cells.size() != mask.size() ||
      !sensor.allFinite() || !origin.allFinite())
    return out;
  const int height = static_cast<int>(cells.size() / width);
  for (const auto & p : points) {
    if (!p.allFinite())
      continue;
    Eigen::Vector2d xy = (p.head<2>().cast<double>() - origin) / resolution;
    if (xy.x() < 0 || xy.y() < 0 || xy.x() >= width || xy.y() >= height)
      continue;
    int x = static_cast<int>(xy.x()), y = static_cast<int>(xy.y()), idx = y * width + x;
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
    // Ground from the nearest non-obstacle column. Never use a moving box top as floor.
    double ground = NAN;
    for (int r = 1; r <= 5 && !std::isfinite(ground); ++r) {
      for (int j = std::max(0, y - r); j <= std::min(height - 1, y + r) && !std::isfinite(ground); ++j)
        for (int i = std::max(0, x - r); i <= std::min(width - 1, x + r); ++i) {
          const auto & c = cells[j * width + i];
          if ((c.terrain == TerrainType::FLAT_GROUND || c.terrain == TerrainType::SLOPE ||
                c.terrain == TerrainType::TUNNEL) &&
              std::isfinite(c.ground_z)) {
            ground = c.ground_z;
            break;
          }
        }
    }
    if (!std::isfinite(ground))
      ground = cells[idx].occupied_z_min_abs;
    if (!std::isfinite(ground) || (p.z() - ground >= low && p.z() - ground <= high))
      out.hits.push_back(p);
  }
  return out;
}
}  // namespace rog_map
