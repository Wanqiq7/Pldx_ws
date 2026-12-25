#pragma once

#include <memory>
#include <mutex>
#include <vector>

#include <rog_map/field_layer.hpp>
#include <rog_map/map_query_interface.hpp>

namespace rog_map {

// The two layers may both contribute the same occupied seed. Keep the
// provenance with the immutable field so rejection diagnostics never read ahead.
namespace obstacle_source {
constexpr uint8_t kPrior = 1U;
constexpr uint8_t kLive = 2U;
constexpr uint8_t kHeld = 4U;
constexpr uint8_t kFilled = 8U;
}  // namespace obstacle_source

struct MapSnapshot
{
  uint64_t sequence{0};
  uint64_t projection_sequence{0};
  uint64_t mask_sequence{0};
  uint64_t snapshot_sequence{0};
  double stamp{0.0};
  int width{0};
  int height{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
  std::vector<uint8_t> values;
  std::vector<uint8_t> types;
  std::vector<uint8_t> terrain_types;
  std::vector<float> ground_z;
  std::vector<float> slope_deg;
  bool has_cliff_edge{false};
  std::vector<uint8_t> obstacle_sources;
  std::vector<uint8_t> dynamic_foreground;
  std::vector<double> distances;
  std::vector<float> height_deltas;
  std::vector<float> confidence;
  uint64_t field_sequence{0};
  double field_stamp{0.0};
  bool field_stale{true};
  double field_max_distance{3.0};
  double field_min_distance{-1.0};
  bool field_clamp_distance{true};
  InterpolationMode interpolation{InterpolationMode::BILINEAR};
};

// Sufficient condition on the interpolated field and occupied cells, not a distance to physical geometry.
bool boxHasClearance(
  const MapSnapshot & snapshot, const Eigen::Vector2d & low, const Eigen::Vector2d & high, double limit);

struct QueryCounters
{
  uint64_t ok{0};
  uint64_t failed{0};
  uint64_t out_of_map{0};
  uint64_t interpolation_failed{0};
  uint64_t tf_failed{0};
  uint64_t snapshot_invalid{0};
  uint64_t field_uninitialized{0};
  uint64_t nonfinite_input{0};
  uint64_t nonfinite_output{0};
};

class QueryAdapter : public MapQueryInterface
{
public:
  void update(
    const std::shared_ptr<const MapSnapshot> & snapshot, const std::shared_ptr<DynamicLayer> & field);

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override;
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const override;

  unsigned int sizeX() const override;
  unsigned int sizeY() const override;
  double resolution() const override;
  double originX() const override;
  double originY() const override;

  uint8_t value(unsigned int mx, unsigned int my) const override;
  // Returned pointer is only valid until the next snapshot update. Prefer copyValues() or snapshot().
  const unsigned char * values() const override;
  bool copyValues(std::vector<unsigned char> & out) const override;
  std::shared_ptr<const MapSnapshot> snapshot() const;
  QueryCounters queryCounters() const;

  bool isValid(unsigned int mx, unsigned int my) const override;
  bool isFree(unsigned int mx, unsigned int my) const override;

  QueryResult query(const Eigen::Vector3d & pos) const override;
  bool evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const override;

private:
  QueryResult recorded(QueryResult result) const;

  mutable std::mutex mutex_;
  mutable std::mutex counters_mutex_;
  std::shared_ptr<const MapSnapshot> snapshot_;
  std::shared_ptr<DynamicLayer> field_;
  mutable QueryCounters counters_;
};

}  // namespace rog_map
