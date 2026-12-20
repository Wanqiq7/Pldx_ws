#pragma once
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace DBSCANCluster {
struct Track
{
  int id{};
  double hitStamp{};
  Eigen::Vector3d position;
  Eigen::Vector2d velocity;
  Eigen::Vector3d size;
  Eigen::Quaterniond orientation;
  Eigen::Matrix2d covariance;
  bool confirmed{};
  double firstHit{};

  static constexpr double coastTime() { return 0.45; }
};

struct TrackSnapshot
{
  uint64_t generation{}, sequence{};
  double stamp{};
  bool valid{};
  std::vector<Track> tracks;
  uint64_t instance{}, epoch{}, mapSequence{};
  std::string frame;
  std::array<float, 72> coverage{};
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
