#include "minco_core/minco_fsm.hpp"

// C++ standard library
#include <cmath>
#include <iostream>

// Project
#include "minco_core/minco_planner.hpp"

namespace minco_planner {

// -----------------------------------------------------------------------------
// 1) Construction / Destruction
// -----------------------------------------------------------------------------

MincoFsm::MincoFsm(const PlannerPtr & planner, const RecoveryPtr & recovery_server)
: planner_(planner), recovery_server_(recovery_server)
{
}

void MincoFsm::cancelGoal()
{
  has_goal_ = false;
  last_replan_time_ = 0.0;
  recovery_attempts_ = 0;
  if (recovery_server_) {
    recovery_server_->clearMissionGoal();
  }
  // Disabled to prevent zero-velocity deadlock
  // changeState("CANCEL_GOAL", State::EMER_STOP);
  changeState("CANCEL_GOAL", State::WAIT_GOAL);
}

// -----------------------------------------------------------------------------
// 2) Core business interface
// -----------------------------------------------------------------------------

void MincoFsm::callMainFsmOnce(bool poll_only)
{
  if (!planner_ || !recovery_server_) {
    return;
  }

  if (poll_only && (!has_goal_ || (state_ != State::GENERATE_TRAJ && state_ != State::FOLLOW_TRAJ &&
                                    state_ != State::BRAKING && state_ != State::HOLDING)))
    return;

  // Consume latest goal (createPlan only sets this flag).
  // Disabled to prevent zero-velocity deadlock
  // if (state_ != State::EMER_STOP && state_ != State::RECOVERING) {
  if (!poll_only && state_ != State::RECOVERING) {
    geometry_msgs::msg::PoseStamped new_goal;
    if (planner_->consumePendingGoal(new_goal)) {
      goal_ = new_goal;
      has_goal_ = true;
      recovery_attempts_ = 0;
      recovery_server_->setMissionGoal(new_goal);
      changeState("NewGoal", State::GENERATE_TRAJ);
    }
  }

  // Get current robot pose.
  geometry_msgs::msg::PoseStamped current_pose;
  const bool has_odom = planner_->getRobotPose(current_pose);

  if (poll_only && !has_odom && !planner_->guarding())
    return;

  if (planner_->guarding() && has_goal_ && state_ != State::FAILED && state_ != State::BRAKING &&
      state_ != State::HOLDING && (planner_->guardBlocked() || !has_odom)) {
    planner_->beginBraking(has_odom ? "guard_blocked" : "odom_missing");
    emer_stop_start_time_ = planner_->nowSeconds();
    holdRetry_ = emer_stop_start_time_;
    stopSince_ = lastStopSample_ = -1.;
    changeState("DYNAMIC_GUARD", State::BRAKING);
    if (poll_only)
      return;
  }

  switch (state_) {
  case State::INIT: {
    if (!has_odom) {
      return;
    }
    changeState("INIT", State::WAIT_GOAL);
    break;
  }

  case State::WAIT_GOAL: {
    if (!has_goal_) {
      return;
    }
    changeState("WAIT_GOAL", State::GENERATE_TRAJ);
    break;
  }

  case State::GENERATE_TRAJ: {
    if (!has_goal_) {
      changeState("GENERATE_TRAJ", State::WAIT_GOAL);
      return;
    }
    if (!has_odom) {
      changeState("GENERATE_TRAJ", State::INIT);
      return;
    }

    auto handle_generate_replan_failure = [this, &current_pose](
                                            const char * escape_reason, const char * emer_reason) {
      Eigen::Vector2d escape_vel;
      const auto decision = recovery_server_->handleReplanFailure(
        planner_->nowSeconds(),
        current_pose,
        [this](const Eigen::Vector3d & p) {
          return planner_->getEsdfDistance(p);
        },
        escape_vel);

      if (decision != RecoverServer::RecoveryDecision::NONE && !admitRecoveryAttempt(emer_reason)) {
        return;
      }

      if (decision == RecoverServer::RecoveryDecision::DO_ESCAPE) {
        current_escape_vel_ = escape_vel;
        changeState(escape_reason, State::RECOVERING);
        return;
      }

      // ENTER_EMER_STOP (no escape direction, attempt counted) or NONE (threshold
      // not reached): stay in GENERATE_TRAJ and retry. EMER_STOP stays disabled
      // to prevent the zero-velocity deadlock.
    };

    const auto result = planner_->planAsync(current_pose, goal_, true, poll_only);
    // A timeout is not evidence of being stuck; the planner retries after its cooldown.
    if (!result || *result == MincoPlanner::PlanOutcome::TIMEOUT) {
      return;
    }
    if (*result == MincoPlanner::PlanOutcome::INFEASIBLE || *result == MincoPlanner::PlanOutcome::UNSAFE) {
      if (planner_->guarding()) {
        planner_->beginBraking(
          *result == MincoPlanner::PlanOutcome::UNSAFE ? "unsafe_plan" : "infeasible_plan");
        return;
      }
      handle_generate_replan_failure("GEN_STUCK_TRIGGER_RECOVERING", "GENERATE_RECOVERY_FAIL");
      return;
    }

    if (*result == MincoPlanner::PlanOutcome::COMMITTED) {
      recovery_server_->onReplanSuccess();
      recovery_attempts_ = 0;
    }
    traveled_dist_ = 0.0;
    changeState("GENERATE_TRAJ", State::FOLLOW_TRAJ);
    break;
  }

  case State::FOLLOW_TRAJ: {
    if (!has_goal_) {
      changeState("FOLLOW_TRAJ", State::WAIT_GOAL);
      return;
    }
    if (!has_odom) {
      changeState("FOLLOW_TRAJ", State::INIT);
      return;
    }

    // Arrival proximity is evidence only. Nav2's GoalChecker owns completion;
    // keep planning/tracking until the FollowPath action exits.

    const double now_s = planner_->nowSeconds();

    const bool trajectory_safe = planner_->isTrajSafe();
    const bool trajectory_expired = planner_->isTrajectoryTimeExpired(now_s);
    const bool planning = planner_->planningInProgress();
    const bool dynamic = !poll_only && planner_->hasActiveDynamicTarget(current_pose);
    const double elapsed = now_s - last_replan_time_;
    const bool periodic = !poll_only && (dynamic ? elapsed >= .20 - 1e-6 : elapsed > 1.);
    const bool refresh_before_expiry =
      !poll_only && planner_->isTrajectoryTimeExpired(now_s + .20);
    if (!(trajectory_expired || !trajectory_safe || planning || periodic || refresh_before_expiry)) {
      return;
    }

    const auto result = planner_->planAsync(current_pose, goal_, dynamic, poll_only);
    if (periodic && !planning && !result && planner_->planningInProgress()) {
      last_replan_time_ = now_s;
    }
    // KEPT_PREVIOUS means the refresh failed: keep tracking without resetting the
    // recovery failure count.
    if (!result || *result == MincoPlanner::PlanOutcome::KEPT_PREVIOUS) {
      return;
    }
    if (*result != MincoPlanner::PlanOutcome::COMMITTED) {
      const bool can_follow_old_trajectory = trajectory_safe && planner_->isTrajSafe();
      // A failed refresh may fall back to an unexpired safe trajectory. An
      // unsafe trajectory must be revoked even when its nominal duration remains.
      if (can_follow_old_trajectory && !planner_->isTrajectoryTimeExpired(planner_->nowSeconds())) {
        return;
      }

      if (planner_->guarding()) {
        planner_->beginBraking(can_follow_old_trajectory ? "traj_expired" : "traj_unsafe");
        return;
      }

      if (!can_follow_old_trajectory) {
        planner_->invalidateTrajectory();
      }

      // Budget exhaustion says nothing about blockage: retry locally after the
      // planner cooldown instead of escalating to global search or recovery.
      if (*result == MincoPlanner::PlanOutcome::TIMEOUT) {
        return;
      }

      // 1. 失败诊断：区分是”前方路被挡”还是”自身被卡死”
      Eigen::Vector3d cur_p(current_pose.pose.position.x, current_pose.pose.position.y, 0.0);
      double dist = planner_->getEsdfDistance(cur_p);

      // 2. 诊断为安全 (ESDF >= 0.25m)：纯粹前方路障，立即绕路
      if (dist >= 0.25) {
        // recovery_server_->onReplanSuccess();  // 清空失败计数
        changeState("PATH_BLOCKED_DETOUR", State::GENERATE_TRAJ);
        return;
      }

      // 3. 诊断为危险 (ESDF < 0.25m)：陷入死角，请求推离自救
      Eigen::Vector2d escape_vel;
      const auto decision = recovery_server_->handleReplanFailure(
        planner_->nowSeconds(),
        current_pose,
        [this](const Eigen::Vector3d & p) {
          return planner_->getEsdfDistance(p);
        },
        escape_vel);

      if (decision != RecoverServer::RecoveryDecision::NONE &&
          !admitRecoveryAttempt("FOLLOW_REPLAN_RECOVERY")) {
        return;
      }

      if (decision == RecoverServer::RecoveryDecision::DO_ESCAPE) {
        current_escape_vel_ = escape_vel;
        changeState("STUCK_TRIGGER_RECOVERING", State::RECOVERING);
        return;
      }

      if (decision == RecoverServer::RecoveryDecision::ENTER_EMER_STOP) {
        // EMER_STOP stays disabled (zero-velocity deadlock); retry with a global search.
        changeState("FOLLOW_REPLAN_RECOVERY", State::GENERATE_TRAJ);
        return;
      }

      return;
    }

    recovery_server_->onReplanSuccess();
    recovery_attempts_ = 0;

    traveled_dist_ = 0.0;
    return;
  }

  case State::BRAKING:
  case State::HOLDING: {
    const double now = planner_->nowSeconds();
    if (now < emer_stop_start_time_ || now - emer_stop_start_time_ > planner_->holdTimeout()) {
      failGoal("DYNAMIC_WAIT_TIMEOUT");
      return;
    }
    if (!has_odom) {
      stopSince_ = lastStopSample_ = -1.;
      return;
    }

    const bool submit = !poll_only && now >= holdRetry_ - 1e-6;
    const auto result = planner_->planAsync(current_pose, goal_, true, !submit);
    if (result == MincoPlanner::PlanOutcome::COMMITTED) {
      recovery_server_->onReplanSuccess();
      recovery_attempts_ = 0;
      last_replan_time_ = now;
      changeState(state_ == State::BRAKING ? "braking_replan_committed" : "holding_replan_committed",
        State::FOLLOW_TRAJ);
      return;
    }
    if (submit && !result && planner_->planningInProgress()) {
      holdRetry_ = now + .20;
    }

    if (poll_only) {
      return;
    }
    double sample = 0.;
    if (!planner_->stoppedSample(sample, lastStopSample_) || sample < lastStopSample_) {
      stopSince_ = lastStopSample_ = -1.;
      if (state_ == State::HOLDING) {
        changeState("CHASSIS_CHANGED", State::BRAKING);
      }
      return;
    }
    lastStopSample_ = sample;
    if (stopSince_ < 0.) {
      stopSince_ = sample;
    }
    if (state_ == State::BRAKING && sample - stopSince_ >= .20 - 1e-6) {
      changeState("braking_measured_stopped", State::HOLDING);
    }
    return;
  }

  case State::RECOVERING: {
    if (!has_odom) {
      return;
    }

    const double now_s = planner_->nowSeconds();
    Eigen::Vector3d cur_p(current_pose.pose.position.x, current_pose.pose.position.y, 0.0);
    double dist = planner_->getEsdfDistance(cur_p);

    // 条件1: 成功挤出泥坑 (ESDF 距离恢复安全)
    if (dist > 0.40) {
      recovery_server_->finishRecovery(true, now_s);
      changeState("ESCAPE_SUCCESS", State::GENERATE_TRAJ);
      return;
    }

    // 条件2: 挣扎超时保护
    if (!recovery_server_->inRecovery(now_s)) {
      recovery_server_->finishRecovery(false, now_s);
      // Disabled to prevent zero-velocity deadlock
      // changeState("ESCAPE_TIMEOUT", State::EMER_STOP);
      changeState("ESCAPE_TIMEOUT", State::GENERATE_TRAJ);
      return;
    }

    // A rejected escape cannot move the robot. Retry global planning on
    // the next tick while the recovery cooldown prevents another push.
    if (!planner_->publishEscapeCommand(current_pose, current_escape_vel_)) {
      recovery_server_->finishRecovery(false, now_s);
      changeState("ESCAPE_BLOCKED", State::GENERATE_TRAJ, true);
    }
    return;
  }

  case State::FAILED:
    // Terminal for this goal. The failure notice already stopped the controller;
    // only a new goal (consumed above) or cancellation leaves this state.
    if (!has_goal_) {
      changeState("FAILED", State::WAIT_GOAL);
    }
    return;

  default:
    break;
  }
}

// -----------------------------------------------------------------------------
// 3) Helpers
// -----------------------------------------------------------------------------

namespace {
[[maybe_unused]] const char * StateToString(MincoFsm::State s)
{
  switch (s) {
  case MincoFsm::State::INIT:
    return "INIT";
  case MincoFsm::State::WAIT_GOAL:
    return "WAIT_GOAL";
  case MincoFsm::State::GENERATE_TRAJ:
    return "GENERATE_TRAJ";
  case MincoFsm::State::FOLLOW_TRAJ:
    return "FOLLOW_TRAJ";
  case MincoFsm::State::BRAKING:
    return "BRAKING";
  case MincoFsm::State::HOLDING:
    return "HOLDING";
  case MincoFsm::State::RECOVERING:
    return "RECOVERING";
  case MincoFsm::State::FAILED:
    return "FAILED";
  // Disabled to prevent zero-velocity deadlock
  // case MincoFsm::State::EMER_STOP:
  //   return "EMER_STOP";
  default:
    return "UNKNOWN";
  }
}

}  // namespace

bool MincoFsm::admitRecoveryAttempt(const char * caller)
{
  if (++recovery_attempts_ <= recovery_server_->maxAttempts()) {
    return true;
  }
  failGoal(caller);
  return false;
}

void MincoFsm::failGoal(const char * caller)
{
  // has_goal_ stays set: FAILED belongs to this goal. createPlan() resubmits an
  // identical goal while the FSM is FAILED instead of deduplicating it.
  recovery_server_->reset();
  changeState(caller, State::FAILED);
  planner_->invalidateTrajectory(true);
  RCLCPP_ERROR(rclcpp::get_logger("minco_fsm"),
    "[MincoFSM] [%s] goal failed after %d recovery attempts without a committed reference",
    caller ? caller : "?",
    std::max(0, recovery_attempts_ - 1));
}

void MincoFsm::changeState(const char * caller, State new_state, bool reference_revoked)
{
  if (state_ == new_state) {
    return;
  }

  // Revoke both the interrupted trajectory and the final escape command.
  // GENERATE_TRAJ must produce a fresh cold-start trajectory before tracking.
  if (!reference_revoked && (new_state == State::RECOVERING || state_ == State::RECOVERING)) {
    planner_->invalidateTrajectory();
  }
  // finishRecovery records the cooldown. Only a new mission or cancellation
  // should reset that clock. A rejected escape has already cleared its markers.
  if (!reference_revoked && state_ == State::RECOVERING) {
    planner_->clearRecoveryDebugVisualization();
  }

  if (planner_->guarding()) {
    // Use the ROS logging lock shared by GuardWire. A separately buffered
    // stdout stream can otherwise split an event in the merged process log.
    RCLCPP_INFO(rclcpp::get_logger("minco_fsm"),
      "[MincoFSM] t=%.6f %s -> %s %s",
      planner_->nowSeconds(),
      StateToString(state_),
      StateToString(new_state),
      caller ? caller : "?");
  }

  // std::cout << "[MincoFSM] [" << (caller ? caller : "?") << "] change state from ["
  //           << StateToString(state_) << "] to [" << StateToString(new_state) << "]" << std::endl;

  last_state_ = state_;
  state_ = new_state;
}

}  // namespace minco_planner
