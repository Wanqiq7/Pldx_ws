#include "minco_core/components/velocity_field.hpp"

#include <rog_map/query_adapter.hpp>

#include <algorithm>
#include <utility>

namespace minco_planner {

VelocityField::VelocityField(const std::vector<VelocityTarget> & targets, VelocityFieldConfig config)
: smooth_min_k_(config.smooth_min_k)
{
  targets_.reserve(targets.size());
  for (const auto & target : targets) {
    Target model{target.center, target.radius};
    const double speed = target.velocity.norm();
    if (speed > config.speed_threshold) {
      const double t =
        std::clamp((speed - config.speed_threshold) / (config.speed_full - config.speed_threshold), 0., 1.);
      model.forward = target.velocity / speed;
      model.rear_length = target.radius + config.rear_margin;
      const double closing = std::max(0.0, target.closing_speed);
      const double effective_speed = speed + closing;
      const double forward_cap =
        closing > 0.05 ? std::max(config.max_forward_len, 2.6) : config.max_forward_len;
      model.forward_length =
        model.rear_length + std::min(effective_speed * config.pred_horizon, forward_cap);
      model.lateral_length = target.radius + config.lateral_margin;
      model.amplitude = config.max_distance_delta * t * t * (3. - 2. * t);
    }
    targets_.push_back(model);
  }
}

VelocityField::Sample VelocityField::sampleVelocityDelta(const Eigen::Vector2d & point) const
{
  Sample result;
  for (const auto & target : targets_) {
    if (target.amplitude == 0.0) {
      continue;
    }
    const Eigen::Vector2d offset = point - target.center;
    const Eigen::Vector2d lateral(-target.forward.y(), target.forward.x());
    const double u = offset.dot(target.forward);
    const double length = u >= 0.0 ? target.forward_length : target.rear_length;
    const double x = u / length;
    const double y = offset.dot(lateral) / target.lateral_length;
    const double support = 1.0 - x * x - y * y;
    if (support > 0.0) {
      result.delta += target.amplitude * support * support;
      result.gradient -= 4.0 * target.amplitude * support *
                         (x / length * target.forward + y / target.lateral_length * lateral);
    }
  }
  return result;
}

void VelocityField::applyPhysical(
  const Eigen::Vector2d & point, double & distance, Eigen::Vector3d & gradient) const
{
  constexpr double center_epsilon = 1e-6;
  for (const auto & target : targets_) {
    const Eigen::Vector2d offset = point - target.center;
    const double norm = offset.norm();
    double body_distance = norm - target.radius;
    Eigen::Vector2d body_gradient;
    if (norm < center_epsilon) {
      // Match the radial SDF and its slope at epsilon, with zero slope at the center.
      const double t = norm / center_epsilon;
      body_distance = (2.0 - t) * t * norm - target.radius;
      body_gradient = ((4.0 - 3.0 * t) / center_epsilon) * offset;
    } else {
      body_gradient = offset / norm;
    }

    const double difference = distance - body_distance;
    if (difference >= smooth_min_k_) {
      distance = body_distance;
      gradient << body_gradient, 0.0;
    } else if (difference > -smooth_min_k_) {
      const double weight = 0.5 + 0.5 * difference / smooth_min_k_;
      distance += weight * (-difference - smooth_min_k_ * (1.0 - weight));
      gradient *= 1.0 - weight;
      gradient.head<2>() += weight * body_gradient;
    }
  }
}

VelocityMapQuery::VelocityMapQuery(PlanningQuery base, VelocityField field)
: base_(std::move(base)), field_(std::move(field))
{
}

bool VelocityMapQuery::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
{
  return base_.query->worldToMap(wx, wy, mx, my);
}

void VelocityMapQuery::mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const
{
  base_.query->mapToWorld(mx, my, wx, wy);
}

rog_map::QueryResult VelocityMapQuery::query(const Eigen::Vector3d & pos) const
{
  auto result = base_.query->query(pos);
  if (!result.ok || field_.empty()) {
    return result;
  }
  const Eigen::Vector2d point = (base_.toField * pos).head<2>();
  Eigen::Vector3d gradient = base_.toField.linear() * result.gradient;
  field_.applyPhysical(point, result.distance, gradient);
  const auto velocity = field_.sampleVelocityDelta(point);
  result.distance -= velocity.delta;
  gradient.head<2>() -= velocity.gradient;
  result.gradient = base_.toField.linear().transpose() * gradient;
  return result;
}

bool VelocityMapQuery::queryPhysicalAndDelta(
  const Eigen::Vector3d & pos, double & distance, double & delta) const
{
  auto result = base_.query->query(pos);
  delta = 0.;
  if (result.ok && !field_.empty()) {
    const Eigen::Vector2d point = (base_.toField * pos).head<2>();
    field_.applyPhysical(point, result.distance, result.gradient);
    delta = field_.sampleVelocityDelta(point).delta;
  }
  distance = result.distance;
  return result.ok;
}

bool VelocityMapQuery::evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const
{
  const auto result = query(pos);
  dist = result.distance;
  grad = result.gradient;
  return result.ok;
}

void VelocityMapQuery::sampleVelocityDeltaGrid(
  const rog_map::MapSnapshot & field, std::vector<float> & out_delta) const
{
  out_delta.assign(static_cast<size_t>(field.width) * field.height, 0.0f);
  if (field_.empty()) {
    return;
  }
  for (int y = 0; y < field.height; ++y) {
    for (int x = 0; x < field.width; ++x) {
      const Eigen::Vector2d point(
        field.origin_x + (x + 0.5) * field.resolution, field.origin_y + (y + 0.5) * field.resolution);
      out_delta[static_cast<size_t>(y) * field.width + x] = field_.sampleVelocityDelta(point).delta;
    }
  }
}

}  // namespace minco_planner
