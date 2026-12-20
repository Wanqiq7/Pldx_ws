#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <vector>

namespace minco_planner {
// Immutable per solve. Centres and velocities are in the observation frame
// at the estimated command start. No extrapolation past the calibrated horizon.
struct DynamicRisk
{
  struct Target
  {
    Eigen::Vector2d centre, velocity;
    double radius;
  };
  Eigen::Isometry3d toField{Eigen::Isometry3d::Identity()};
  std::vector<Target> targets;
  double horizon{}, weight{};
  struct Sample
  {
    double cost{}, timeDerivative{};
    Eigen::Vector3d gradient{Eigen::Vector3d::Zero()};
  };

  Sample evaluate(const Eigen::Vector3d & position, double time) const
  {
    Sample result;
    if (time >= horizon || time < 0. || targets.empty())
      return result;
    const Eigen::Vector2d p = (toField * position).head<2>();
    // A C1 taper prevents a jump when a quadrature node leaves the prediction.
    const double fade = std::min(.35, horizon);
    const double u = std::min(1., (horizon - time) / fade);
    const double w = weight * u * u * (3. - 2. * u);
    const double dw = -weight * 6. * u * (1. - u) / fade;
    Eigen::Vector2d grad = Eigen::Vector2d::Zero();
    for (const auto & target : targets) {
      const double speed = target.velocity.norm();
      Eigen::Vector2d axis = Eigen::Vector2d::UnitX();
      if (speed > .1)
        axis = target.velocity / speed;
      const Eigen::Vector2d normal(-axis.y(), axis.x());
      const Eigen::Vector2d delta = p - target.centre - time * target.velocity;
      const double b = target.radius + .23 * time;
      const double a = b + (speed > .1 ? .2 * speed : 0.);
      const double x = axis.dot(delta) / a, y = normal.dot(delta) / b;
      const double h = 1. - x * x - y * y;
      if (h <= 0.)
        continue;
      const Eigen::Vector2d spatial = -2. * ((x / a) * axis + (y / b) * normal);
      const double temporal = -spatial.dot(target.velocity) + 2. * .23 * (x * x / a + y * y / b);
      const double scale = 3. * w * h * h;
      result.cost += w * h * h * h;
      result.timeDerivative += scale * temporal + dw * h * h * h;
      grad += scale * spatial;
    }
    result.gradient = toField.linear().topRows<2>().transpose() * grad;
    return result;
  }
};
}  // namespace minco_planner
