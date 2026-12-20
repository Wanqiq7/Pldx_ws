#ifndef MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_
#define MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_

#include "minco_core/header.hpp"

namespace minco_planner {
struct GuardView;
struct PlanningQuery;

class TrajectorySafetyChecker
{
public:
  void configure(double safe_dist, double sample_dt, rclcpp::Logger logger);
  void setQuery(std::shared_ptr<rog_map::MapQueryInterface> dynamic_query);

  void setStaticQuery(std::shared_ptr<StaticPriorCostmap> prior) { prior_ = std::move(prior); }

  bool checkMoving(const traj_opt::Trajectory & traj,
    const PlanningQuery & query,
    const GuardView & view,
    double progress,
    double horizon) const;
  bool checkPoint(const Eigen::Vector3d & pos) const;
  bool checkTrajectory(const traj_opt::Trajectory & traj, double start_time = 0.0) const;
  double getDistance(const Eigen::Vector3d & pos) const;

private:
  bool ensureQueryAvailable() const;

  std::shared_ptr<rog_map::MapQueryInterface> dynamic_query_;
  std::shared_ptr<StaticPriorCostmap> prior_;
  double safe_dist_{0.0};
  double sample_dt_{0.05};
  rclcpp::Logger logger_{rclcpp::get_logger("TrajectorySafetyChecker")};
};

}  // namespace minco_planner

#endif  // MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_
