#pragma once

#include <foreground_tracker.hpp>
#include <rog_map_ros/foreground_observation.hpp>
#include <ros_interfaces/dynamic_execution.hpp>

#include <condition_variable>
#include <deque>
#include <optional>
#include <thread>

namespace rog_map {
struct MapSnapshot;
}
namespace minco_planner {
struct GuardConfig
{
  double radius{}, target_radius{}, delay{}, braking{}, speed{}, horizon{}, visibility{};
  double timeout{.20}, skew{.08}, hold_timeout{8.};
  bool enforce{};
  void validate() const;
};

struct GuardView
{
  GuardConfig config;
  double now{};
  Eigen::Vector2d position, velocity;
  rog_map::ForegroundObservation observation;
  DBSCANCluster::TrackSnapshot snapshot;
  std::shared_ptr<const rog_map::MapSnapshot> field;
  bool clearBox(const Eigen::Vector2d & low, const Eigen::Vector2d & high, double start, double end) const;
  bool admits(double vx, double vy) const;
  double remaining() const;
};

// Only sensor callbacks and the worker touch the input queue. The controller
// gets a bounded predicate over a frozen view, with no locks back into ROS.
class DynamicGuard
{
public:
  using Gate = ros_interfaces::DynamicExecution;
  using Trace = std::function<void(const DBSCANCluster::TrackSnapshot &)>;
  explicit DynamicGuard(GuardConfig settings, std::shared_ptr<Gate> execution, Trace trace = {});
  ~DynamicGuard();
  const GuardConfig config;
  const std::shared_ptr<Gate> gate;
  bool continuouslyStopped(double since) const;
  void diagnose(std::function<void()> task);
  void observe(rog_map::ForegroundObservation input);
  void chassis(double stamp, const Eigen::Vector3f & position, const Eigen::Vector2d & velocity);
  std::shared_ptr<GuardView> capture(double now, std::shared_ptr<const rog_map::MapSnapshot> field);
  uint64_t generation() const;
  void reset();
  bool grant(const std::shared_ptr<const GuardView> & view, uint32_t id, double start);
  uint64_t dropped() const;

private:
  struct Chassis
  {
    double stamp;
    Eigen::Vector3f position;
    Eigen::Vector2d velocity;
  };
  struct Work
  {
    rog_map::ForegroundObservation input;
    Chassis chassis;
    uint64_t generation;
  };
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<Work> pending_;
  std::function<void()> diagnostic_;
  std::deque<Chassis> chassis_;
  std::shared_ptr<const GuardView> latest_;
  uint64_t generation_{1}, instance_{}, epoch_{}, dropped_{};
  double last_stamp_{}, last_time_{};
  bool stop_{false};
  void invalidateLocked();
  void run();
  Trace trace_;
  std::thread worker_;
};
}  // namespace minco_planner
