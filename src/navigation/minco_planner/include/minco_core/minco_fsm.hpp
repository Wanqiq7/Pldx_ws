#ifndef MINCO_PLANNER__MINCO_FSM_HPP_
#define MINCO_PLANNER__MINCO_FSM_HPP_

#include "minco_core/header.hpp"

namespace minco_planner {

class MincoPlanner;
class RecoverServer;

class MincoFsm
{
public:
  // === Internal Types ===
  enum class State
  {
    INIT,
    WAIT_GOAL,
    GENERATE_TRAJ,
    FOLLOW_TRAJ,
    BRAKING,
    HOLDING,
    RECOVERING,
    FAILED,  // Recovery attempts exhausted; waits for a new goal or cancellation.
  };

  using PlannerPtr = std::shared_ptr<MincoPlanner>;
  using RecoveryPtr = std::shared_ptr<RecoverServer>;

  // === Constructor & Lifecycle ===
  MincoFsm(const PlannerPtr & planner, const RecoveryPtr & recovery_server);

  // === Core Planning Interfaces ===
  void callMainFsmOnce(bool poll_only = false);
  void cancelGoal();

  // === Utility & Helper Functions ===
  State getState() const { return state_; }

private:
  // === Utility & Helper Functions ===
  // --- State Transition ---
  void changeState(const char * caller, State new_state, bool reference_revoked = false);
  // Counts one recovery attempt; returns false (and fails the goal) once the
  // attempts since the last committed reference exceed the configured limit.
  bool admitRecoveryAttempt(const char * caller);
  void failGoal(const char * caller);

  // === Core Modules (Pointers to FSM, Optimizers, etc.) ===
  PlannerPtr planner_;
  RecoveryPtr recovery_server_;

  // === State Variables & Caches ===
  // --- FSM State ---
  State state_{State::INIT};
  State last_state_{State::INIT};

  // --- Goal Lifecycle ---
  bool has_goal_{false};
  geometry_msgs::msg::PoseStamped goal_;

  // --- Motion Tracking Cache ---
  double last_replan_time_{0.0};
  bool has_last_pose_{false};
  double last_pose_x_{0.0};
  double last_pose_y_{0.0};
  double traveled_dist_{0.0};

  // --- Recovery / Emergency Runtime ---
  double emer_stop_start_time_{0.0};
  double stopSince_{-1.0};
  double lastStopSample_{-1.0};
  double holdRetry_{0.0};
  Eigen::Vector2d current_escape_vel_{0.0, 0.0};
  // Reset by a new goal, cancellation or a committed reference only, never by
  // RecoverServer::reset(), so repeated escape cycles stay bounded.
  int32_t recovery_attempts_{0};
};

}  // namespace minco_planner

#endif  // MINCO_PLANNER__MINCO_FSM_HPP_
