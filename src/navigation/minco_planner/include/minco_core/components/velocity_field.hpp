#pragma once

#include "minco_core/components/map_query_adapters.hpp"

#include <vector>

namespace minco_planner {

struct VelocityTarget
{
  Eigen::Vector2d center{Eigen::Vector2d::Zero()};
  Eigen::Vector2d velocity{Eigen::Vector2d::Zero()};
  double radius{0.35};
  double closing_speed{0.0};
};

struct VelocityFieldConfig
{
  double pred_horizon{1.5};
  double max_forward_len{2.2};
  double speed_threshold{0.15};
  double speed_full{0.65};
  double lateral_margin{0.40};
  double rear_margin{0.15};
  double max_distance_delta{0.65};
  double smooth_min_k{0.05};
};

class VelocityField
{
public:
  struct Sample
  {
    double delta{0.0};
    Eigen::Vector2d gradient{Eigen::Vector2d::Zero()};
  };

  explicit VelocityField(const std::vector<VelocityTarget> & targets, VelocityFieldConfig config = {});

  bool empty() const { return targets_.empty(); }

  // Positions and gradients are in the field frame.
  Sample sampleVelocityDelta(const Eigen::Vector2d & point) const;
  void applyPhysical(const Eigen::Vector2d & point, double & distance, Eigen::Vector3d & gradient) const;

private:
  struct Target
  {
    Eigen::Vector2d center;
    double radius;
    Eigen::Vector2d forward{Eigen::Vector2d::Zero()};
    double forward_length{0.0};
    double rear_length{0.0};
    double lateral_length{0.0};
    double amplitude{0.0};
  };

  std::vector<Target> targets_;
  double smooth_min_k_;
};

class VelocityMapQuery final : public rog_map::MapQueryInterface
{
public:
  // The base query must come from a successful PlanningQuery capture.
  VelocityMapQuery(PlanningQuery base, VelocityField field);

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override;
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const override;
  unsigned int sizeX() const override { return base_.query->sizeX(); }
  unsigned int sizeY() const override { return base_.query->sizeY(); }
  double resolution() const override { return base_.query->resolution(); }
  double originX() const override { return base_.query->originX(); }
  double originY() const override { return base_.query->originY(); }
  uint8_t value(unsigned int mx, unsigned int my) const override { return base_.query->value(mx, my); }
  const unsigned char * values() const override { return base_.query->values(); }
  bool copyValues(std::vector<unsigned char> & out) const override { return base_.query->copyValues(out); }
  bool isValid(unsigned int mx, unsigned int my) const override { return base_.query->isValid(mx, my); }
  bool isFree(unsigned int mx, unsigned int my) const override { return base_.query->isFree(mx, my); }

  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override;
  bool queryPhysicalAndDelta(const Eigen::Vector3d & pos, double & distance, double & delta) const;
  bool evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const override;
  void sampleVelocityDeltaGrid(const rog_map::MapSnapshot & field, std::vector<float> & out_delta) const;

private:
  PlanningQuery base_;
  VelocityField field_;
};

}  // namespace minco_planner
