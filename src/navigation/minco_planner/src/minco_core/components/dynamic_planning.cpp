#include "minco_core/components/dynamic_guard.hpp"
#include "minco_core/components/map_query_adapters.hpp"
#include "minco_core/minco_planner.hpp"
#include <yaml-cpp/yaml.h>

namespace minco_planner {
void MincoPlanner::configureGuard(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & prefix, double collision)
{
  const auto key = prefix + "dynamic_avoidance.";
  if (!node->has_parameter(key + "mode"))
    node->declare_parameter(key + "mode", "off");
  auto mode = node->get_parameter(key + "mode").as_string();
  if (mode == "off")
    return;
  if ((mode != "shadow" && mode != "guard") || !rog_map_ros_)
    throw std::invalid_argument("Invalid dynamic mode or missing ROGMap");
  if (!node->has_parameter(key + "trace"))
    node->declare_parameter(key + "trace", false);
  guard_trace_ = node->get_parameter(key + "trace").as_bool();
  GuardConfig c;
  c.enforce = mode == "guard";
  auto value = [&](std::string name, double fallback) {
    if (!node->has_parameter(key + name))
      node->declare_parameter(key + name, fallback);
    const double result = node->get_parameter(key + name).as_double();
    if (!(result > 0.) || !std::isfinite(result))
      throw std::invalid_argument("Missing or invalid dynamic calibration: " + key + name);
    return result;
  };
  c.delay = value("response_sec", c.enforce ? 0. : .2);
  c.braking = value("deceleration", c.enforce ? 0. : 2.);
  c.speed = value("speed_limit", c.enforce ? 0. : 1.5);
  c.visibility = value("visible_range", c.enforce ? 0. : 3.5);
  c.horizon = value("horizon_sec", c.enforce ? 0. : 1.5);
  c.target_radius = value("target_radius", c.enforce ? 0. : .36);
  c.timeout = value("observation_timeout_sec", .2);
  c.skew = value("max_skew_sec", .08);
  c.hold_timeout = value("hold_timeout_sec", 8.);
  double padding = 0.;
  node->get_parameter_or("prior_map.footprint_padding", padding, 0.);
  double radius = 0.;
  node->get_parameter_or("prior_map.robot_radius", radius, collision);
  std::string footprint;
  node->get_parameter_or("prior_map.footprint", footprint, std::string{});
  if (!footprint.empty()) {
    auto vertices = YAML::Load(footprint);
    if (!vertices.IsSequence() || vertices.size() < 3)
      throw std::invalid_argument("Missing footprint vertices");
    radius = 0.;
    for (auto vertex : vertices) {
      const double r = std::hypot(vertex[0].as<double>(), vertex[1].as<double>());
      if (!std::isfinite(r))
        throw std::invalid_argument("Invalid footprint vertex");
      radius = std::max(radius, r);
    }
  }
  if (!std::isfinite(padding) || padding < 0 || !std::isfinite(radius) || radius <= 0)
    throw std::invalid_argument("Invalid guard geometry");
  c.radius = std::max(collision, radius + padding);
  if (c.enforce && node->has_parameter("odom_frame") &&
      node->get_parameter("odom_frame").as_string() != rog_frame_)
    throw std::invalid_argument("Dynamic guard requires chassis commands in the ROGMap frame");
  c.validate();
  DynamicGuard::Trace trace;
  if (guard_trace_) {
    trace = [owner = node_, logger = logger_](const auto & snapshot) {
      const auto node = owner.lock();
      if (!node)
        return;
      const double now = node->now().seconds();
      for (const auto & track : snapshot.tracks)
        RCLCPP_INFO(logger,
          "[Track] t=%.3f scan=%.3f hit=%.3f seq=%lu gen=%lu id=%d xy=%.3f,%.3f v=%.3f,%.3f confirmed=%d",
          now,
          snapshot.stamp,
          track.hit_stamp,
          snapshot.sequence,
          snapshot.generation,
          track.id,
          track.position.x(),
          track.position.y(),
          track.velocity.x(),
          track.velocity.y(),
          track.confirmed);
    };
  }
  dynamic_guard_ = std::make_shared<DynamicGuard>(
    c, c.enforce ? DynamicGuard::Gate::forNode(node, true) : nullptr, std::move(trace));
  if (c.enforce)
    minco_config.max_vel = std::min(minco_config.max_vel, c.speed);
}

bool MincoPlanner::guarding() const
{
  return dynamic_guard_ && dynamic_guard_->config.enforce;
}
double MincoPlanner::holdTimeout() const
{
  return dynamic_guard_->config.hold_timeout;
}

bool MincoPlanner::mayAdvanceWaypoint() const
{
  if (!guarding())
    return true;
  std::lock_guard<std::recursive_mutex> lock(control_mutex_);
  return !guard_blocked_ && isTrajSafe() && !dynamic_guard_->gate->denied();
}

bool MincoPlanner::stoppedSample(double & stamp, double previous) const
{
  ros_interfaces::ChassisWorldState state;
  if (!getChassisState(state))
    return false;
  stamp = rclcpp::Time(state.pose.header.stamp).seconds();
  double age = nowSeconds() - stamp;
  return stamp > 0. && age >= 0. && age <= dynamic_guard_->config.skew &&
         std::hypot(state.linear.x, state.linear.y) <= .05 &&
         (previous < 0 || previous == stamp || dynamic_guard_->continuouslyStopped(previous));
}

void MincoPlanner::beginBraking()
{
  if (!guard_blocked_) {
    clear_sequence_ = 0;
    invalidateTrajectory();
  }
  guard_blocked_ = true;
  guard_refresh_ = false;
}

bool MincoPlanner::checkGuard(const traj_opt::Trajectory & traj, uint32_t id, double stamp, bool candidate)
{
  if (!dynamic_guard_)
    return true;
  auto & guard = *dynamic_guard_;
  auto query = PlanningQuery::capture(map_);
  const double now = candidate ? stamp : nowSeconds();
  auto view = guard.capture(now, query.field);
  if (!guarding()) {
    // Diagnostics run without a control deadline or access to execution permits.
    // The worker owns the copies, including the pinned frame and observation.
    const double progress = candidate ? 0. : std::max(0., now - stamp);
    guard.diagnose([query, view, traj, progress, now, id, logger = logger_, trace = guard_trace_] {
      TrajectorySafetyChecker checker;
      bool clear = false;
      if (view) {
        checker.configure(view->config.radius, .05, logger);
        clear = view->admits(view->velocity.x(), view->velocity.y()) &&
                checker.checkMoving(traj, query, *view, progress, view->remaining());
      }
      if (trace || !clear)
        RCLCPP_INFO(logger,
          "[Guard] mode=shadow t=%.3f id=%u scan=%.3f tracks=%zu clear=%d",
          now,
          id,
          view ? view->snapshot.stamp : 0.,
          view ? view->snapshot.tracks.size() : 0ul,
          clear);
    });
    return true;
  }
  bool clear = false, caution = false;
  double progress = 0;
  if (view) {
    if (!candidate) {
      const auto feedback = guard.gate->progress(id);
      progress = feedback.second;
      if (now - std::max(stamp, feedback.first) > guard.config.delay)
        return false;
    }
    const double bound = view->remaining();
    const double brake = guard.config.delay + view->velocity.norm() / guard.config.braking;
    const double horizon = guard_blocked_ ? bound : std::min(bound, brake + .45);
    const bool moving_ok = view->admits(view->velocity.x(), view->velocity.y());
    const bool current = candidate
                           ? request_generation_ == view->snapshot.generation
                           : (active_generation_ == view->snapshot.generation && !guard.gate->denied());
    const double t = std::clamp(progress, 0., traj.getTotalDuration());
    const Eigen::Vector2d predicted = (query.toField * traj.getPos(t)).head<2>();
    const bool aligned =
      (predicted - view->position).norm() <= guard.config.radius + guard.config.speed * guard.config.delay;
    clear = current && aligned && moving_ok &&
            safety_checker_->checkMoving(traj, query, *view, progress, horizon);
    if (clear && horizon < bound && !view->snapshot.tracks.empty())
      caution = !safety_checker_->checkMoving(traj, query, *view, progress, bound);
    if (guard_blocked_ && clear) {
      // Never restart through the last measured position merely because
      // extrapolation says the target will have moved by our arrival.
      auto observed = *view;
      for (auto & track : observed.snapshot.tracks)
        track.velocity.setZero();
      clear = safety_checker_->checkMoving(traj, query, observed, 0., bound);
      // The first clean scan after braking is only evidence. Wait for an
      // independent observation and recheck a new plan from measured rest.
      Eigen::Vector2d delta =
        (query.toField * traj.getPos(std::min(.5, traj.getTotalDuration()))).head<2>() - view->position;
      if (clear && delta.norm() > .01) {
        const Eigen::Vector2d v = delta.normalized() * std::min(.5, guard.config.speed);
        clear = view->admits(v.x(), v.y());
      }
      if (!clear)
        clear_sequence_ = 0;
      if (clear && (clear_sequence_ == 0 || clear_generation_ != view->snapshot.generation)) {
        clear_generation_ = view->snapshot.generation;
        clear_sequence_ = view->snapshot.sequence;
      }
      clear = clear && view->snapshot.sequence > clear_sequence_;
    } else if (!clear) {
      clear_sequence_ = 0;
    }
    if (clear) {
      guard_refresh_ = caution;
      clear = guard.grant(view, id, stamp);
      if (clear)
        active_generation_ = view->snapshot.generation;
    }
  }
  if (auto node = node_.lock()) {
    RCLCPP_INFO_THROTTLE(logger_,
      *node->get_clock(),
      guard_trace_ ? 0 : 250,
      "[Guard] mode=%s t=%.3f id=%u scan=%.3f sequence=%lu map=%lu tracks=%zu dropped=%lu clear=%d "
      "caution=%d progress=%.3f",
      "guard",
      now,
      id,
      view ? view->snapshot.stamp : 0.,
      view ? view->snapshot.sequence : 0ul,
      view ? view->observation.map_sequence : 0ul,
      view ? view->snapshot.tracks.size() : 0ul,
      guard.dropped(),
      clear,
      caution,
      progress);
  }
  return clear;
}
}  // namespace minco_planner
