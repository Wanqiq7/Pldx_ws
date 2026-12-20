#include "minco_core/components/dynamic_guard.hpp"
#include "minco_core/components/map_query_adapters.hpp"
#include "minco_core/minco_planner.hpp"
#include "minco_core/planning_deadline.hpp"
#include <limits>
#include <rog_map/query_adapter.hpp>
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
  full_ = mode == "full";
  if ((mode != "shadow" && mode != "guard" && !full_) || !rog_map_ros_)
    throw std::invalid_argument("Invalid dynamic mode or missing ROGMap");
  if (!node->has_parameter(key + "trace"))
    node->declare_parameter(key + "trace", false);
  guardTrace_ = node->get_parameter(key + "trace").as_bool();
  GuardConfig c;
  c.enforce = mode == "guard" || full_;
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
  c.visibility = value("visible_range", c.enforce ? 0. : 3.);
  c.horizon = value("horizon_sec", c.enforce ? 0. : 1.5);
  c.targetRadius = value("target_radius", c.enforce ? 0. : .36);
  c.timeout = value("observation_timeout_sec", .2);
  c.skew = value("max_skew_sec", .08);
  c.holdTimeout = value("hold_timeout_sec", 8.);
  double padding = 0.;
  node->get_parameter_or("prior_map.footprint_padding", padding, 0.);
  double radius = 0.;
  node->get_parameter_or("prior_map.robot_radius", radius, collision);
  std::string footprint;
  node->get_parameter_or("prior_map.footprint", footprint, std::string{});
  c.selfRadius = radius;
  if (!footprint.empty()) {
    // No heading is committed for emergency rotation. The outer sweep uses all
    // vertices. Never remove measured returns inside that outer sweep.
    c.selfRadius = 0.;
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
  if (!node->has_parameter(key + "calibration_profile"))
    node->declare_parameter(key + "calibration_profile", "");
  DynamicGuard::Trace trace;
  if (guardTrace_) {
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
          track.hitStamp,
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

bool MincoPlanner::hasActiveDynamicTarget(const geometry_msgs::msg::PoseStamped & current) const
{
  if (!full_ || !dynamic_guard_) {
    return false;
  }
  const auto view = dynamic_guard_->latestObservation();
  if (!view || !view->snapshot.valid || view->snapshot.frame != rog_frame_) {
    return false;
  }
  const double now = nowSeconds();
  const Eigen::Vector2d position = current.header.frame_id == rog_frame_
                                     ? Eigen::Vector2d(current.pose.position.x, current.pose.position.y)
                                     : view->observation.sensor.head<2>().cast<double>().eval();
  return std::any_of(
    view->snapshot.tracks.begin(), view->snapshot.tracks.end(), [&](const DBSCANCluster::Track & track) {
      const double age = now - track.hitStamp;
      return age >= 0. && age <= track.coastTime() && (track.position.head<2>() - position).squaredNorm() < 25.;
    });
}
double MincoPlanner::holdTimeout() const
{
  return full_ ? std::numeric_limits<double>::infinity() : dynamic_guard_->config.holdTimeout;
}

bool MincoPlanner::mayAdvanceWaypoint() const
{
  if (!guarding())
    return true;
  std::lock_guard<std::recursive_mutex> lock(control_mutex_);
  return !guardBlocked_ && isTrajSafe() && !dynamic_guard_->gate->denied();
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

void MincoPlanner::beginBraking(const char * reason)
{
  if (!guardBlocked_) {
    if (guardTrace_) {
      const double now = nowSeconds();
      double elapsed = NAN, duration = NAN;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (has_last_traj_) {
          elapsed = now - last_traj_.start_WT;
          duration = last_traj_.getTotalDuration();
        }
      }
      RCLCPP_INFO(logger_,
        "[GuardBrake] reason=%s id=%u elapsed=%.6f duration=%.6f t=%.6f",
        reason,
        opt_trajectory_id_,
        elapsed,
        duration,
        now);
    }
    invalidateTrajectory();
  }
  guardBlocked_ = true;
}

bool MincoPlanner::checkGuard(const traj_opt::Trajectory & traj,
  uint32_t id,
  double stamp,
  bool candidate,
  const char ** failure)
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
    guard.diagnose([query, view, traj, progress, now, id, logger = logger_, trace = guardTrace_] {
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
  if (failure)
    *failure = "snapshot_missing";
  bool clear = false;
  double progress = 0;
  const char * reason = "missing";
  for (int attempt = 0; view && attempt < 2; ++attempt) {
    PlanningDeadline::check();
    if (!candidate) {
      const auto feedback = guard.gate->progress(id);
      progress = feedback.progress;
      if (now - std::max(stamp, feedback.stamp) > guard.config.delay) {
        if (failure)
          *failure = "feedback_timeout";
        return false;
      }
    }
    view->progress = progress;
    const double bound = view->remaining();
    const double brake = guard.config.delay + view->velocity.norm() / guard.config.braking;
    // Validate the new reference through one rolling-replan cycle past the active guard horizon.
    const double horizon = std::min(bound, brake + (candidate ? .50 : .30));
    if (guardTrace_)
      view->traceStage = guardBlocked_ ? "restart" : "trajectory";
    const double t = std::clamp(progress, 0., traj.getTotalDuration());
    const Eigen::Vector2d predicted = (query.toField * traj.getPos(t)).head<2>();
    // The commit path already swept the candidate for static clearance.
    const bool startClear =
      !candidate ||
      rog_map::boxHasClearance(*view->field, view->position, view->position, guard.config.radius);
    bool movingOk = true;
    if (!candidate) {
      const double next = std::min(t + .10, traj.getTotalDuration());
      // The trajectory sweep verifies the reference used to leave the soft band.
      Eigen::Vector2d departure = Eigen::Vector2d::Zero();
      if (next > t) {
        departure = ((query.toField * traj.getPos(next)).head<2>() - predicted) / (next - t);
      }
      movingOk = view->admits(view->velocity.x(), view->velocity.y(), now, progress, "braking", &departure);
    }
    const bool current = candidate
                           ? requestGeneration_ == view->snapshot.generation
                           : (activeGeneration_ == view->snapshot.generation && !guard.gate->denied());
    const bool aligned =
      (predicted - view->position).norm() <= guard.config.radius + guard.config.speed * guard.config.delay;
    clear = current && aligned && startClear && movingOk &&
            safety_checker_->checkMoving(traj, query, *view, progress, horizon);
    if (failure && !clear)
      *failure = !current
                   ? (activeGeneration_ != view->snapshot.generation ? "generation" : "permit_denied")
                 : !aligned    ? "alignment"
                 : !startClear ? "static_start"
                 : !movingOk   ? "braking_conflict"
                               : "moving_conflict";
    reason = !current      ? "reference"
             : !aligned    ? "alignment"
             : !startClear ? "static_start"
             : !movingOk   ? "braking"
             : !clear      ? "trajectory"
                           : "ok";
    if (clear) {
      if (guardTrace_)
        view->traceStage = "permit";
      clear = guard.grant(view, id, stamp);
      if (clear) {
        activeGeneration_ = view->snapshot.generation;
        break;
      }
      reason = "permit";
      if (failure)
        *failure = "permit_denied";
      // The worker can finish a scan between capture and grant. Retry only
      // that race, in the original deadline and the original generation.
      if (!attempt) {
        query = PlanningQuery::capture(map_);
        auto newer = guard.capture(now, query.field);
        if (newer && newer->snapshot.generation == view->snapshot.generation &&
            newer->snapshot.sequence > view->snapshot.sequence) {
          view = std::move(newer);
          continue;
        }
      }
    }
    break;
  }
  if (auto node = node_.lock()) {
    RCLCPP_INFO_THROTTLE(logger_,
      *node->get_clock(),
      guardTrace_ ? 0 : 250,
      "[Guard] mode=%s t=%.3f id=%u scan=%.3f sequence=%lu map=%lu tracks=%zu dropped=%lu clear=%d "
      "progress=%.3f reason=%s",
      full_ ? "full" : "guard",
      now,
      id,
      view ? view->snapshot.stamp : 0.,
      view ? view->snapshot.sequence : 0ul,
      view ? view->observation.mapSequence : 0ul,
      view ? view->snapshot.tracks.size() : 0ul,
      guard.dropped(),
      clear,
      progress,
      reason);
  }
  return clear;
}
}  // namespace minco_planner
