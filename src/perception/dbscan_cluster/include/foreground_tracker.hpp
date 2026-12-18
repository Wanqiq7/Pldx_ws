#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <vector>

namespace DBSCANCluster {
struct Track
{
  int id{};
  double hit_stamp{};
  Eigen::Vector3d position;
  Eigen::Vector2d velocity;
  Eigen::Vector3d size;
  Eigen::Quaterniond orientation;
  Eigen::Matrix2d covariance;
  bool confirmed{};
};

struct TrackSnapshot
{
  uint64_t generation{}, sequence{};
  double stamp{};
  bool valid{};
  std::vector<Track> tracks;
};

// One writer. Tracks always refer to the last measured box, never a synthetic hit.
class ForegroundTracker
{
public:
  ForegroundTracker();
  ~ForegroundTracker();
  TrackSnapshot update(uint64_t generation,
    double stamp,
    const Eigen::Vector3f & origin,
    const std::vector<Eigen::Vector3f> & hits);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace DBSCANCluster
