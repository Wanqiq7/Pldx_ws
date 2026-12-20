#include "icp_relocalization/localization_state_machine.hpp"

#include <algorithm>
#include <chrono>
#include <limits>
#include <random>
#include <sstream>

namespace icp_relocalization::v2 {

const char * LocalizationStateMachine::statusName(const LocalizationStatus status)
{
  switch (status) {
  case LocalizationStatus::Initializing:
    return "INITIALIZING";
  case LocalizationStatus::Normal:
    return "NORMAL";
  case LocalizationStatus::ObsDegraded:
    return "OBS_DEGRADED";
  case LocalizationStatus::Suspect:
    return "SUSPECT";
  case LocalizationStatus::Lost:
    return "LOST";
  }
  return "UNKNOWN";
}

bool LocalizationStateMachine::poseTrusted(const LocalizationStatus status)
{
  return status == LocalizationStatus::Normal || status == LocalizationStatus::ObsDegraded;
}

bool LocalizationStateMachine::tfFrozen(const LocalizationStatus status)
{
  return status == LocalizationStatus::Suspect || status == LocalizationStatus::Lost;
}

bool LocalizationStateMachine::recoveryPath(const LocalizationStatus status)
{
  return status == LocalizationStatus::Initializing || status == LocalizationStatus::Suspect ||
         status == LocalizationStatus::Lost;
}

LocalizationStateSnapshot LocalizationStateMachine::snapshot() const
{
  return {status_,
    reason_,
    generation_,
    consecutive_conflicts_,
    consecutive_model_invalid_,
    consecutive_suspect_failures_};
}

void LocalizationStateMachine::advanceGeneration()
{
  ++generation_;
  if (generation_ == 0U) {
    ++generation_;
  }
}

void LocalizationStateMachine::initialize(const std::string & reason)
{
  status_ = LocalizationStatus::Initializing;
  reason_ = reason;
  clearEvidence();
  advanceGeneration();
}

void LocalizationStateMachine::onFrontendResetCompleted()
{
  if (poseTrusted(status_)) {
    // A frontend can advance its epoch independently of our reset service.
    forceLost("frontend epoch changed");
    return;
  }
  clearEvidence();
  advanceGeneration();
}

void LocalizationStateMachine::clearEvidence()
{
  consecutive_conflicts_ = 0;
  consecutive_model_invalid_ = 0;
  consecutive_suspect_failures_ = 0;
}

LocalizationTransition LocalizationStateMachine::onVelocityOrJumpSpike(
  const std::string & reason, const bool escalate_to_lost)
{
  LocalizationTransition tr;
  tr.previous = status_;
  tr.current = status_;
  tr.reason = reason_;
  if (!poseTrusted(status_)) {
    return tr;
  }

  status_ = escalate_to_lost ? LocalizationStatus::Lost : LocalizationStatus::Suspect;
  reason_ = reason;
  clearEvidence();
  tr.current = status_;
  tr.reason = reason_;
  tr.changed = tr.previous != tr.current;
  if (tr.changed) {
    advanceGeneration();
  }
  return tr;
}

LocalizationTransition LocalizationStateMachine::onObservationModelInvalid(
  const std::string & reason, const int model_invalid_before_suspect)
{
  LocalizationTransition tr;
  tr.previous = status_;
  tr.current = status_;
  tr.reason = reason_;
  if (!poseTrusted(status_)) {
    return tr;
  }

  ++consecutive_model_invalid_;
  consecutive_suspect_failures_ = 0;
  const int threshold = std::max(1, model_invalid_before_suspect);
  std::ostringstream oss;
  oss << "observation model invalid " << consecutive_model_invalid_ << "/" << threshold << ": " << reason;
  reason_ = oss.str();
  status_ =
    consecutive_model_invalid_ >= threshold ? LocalizationStatus::Suspect : LocalizationStatus::ObsDegraded;
  if (status_ == LocalizationStatus::Suspect) {
    clearEvidence();
  }
  tr.current = status_;
  tr.reason = reason_;
  tr.changed = tr.previous != tr.current;
  if (tr.changed) {
    advanceGeneration();
  }
  return tr;
}

LocalizationTransition LocalizationStateMachine::onTrustedCorrection(
  const std::string & reason, const TrustedCorrectionSource source)
{
  LocalizationTransition tr;
  tr.previous = status_;
  tr.current = status_;
  tr.reason = reason_;
  if (source == TrustedCorrectionSource::RegularObservation && !poseTrusted(status_)) {
    return tr;
  }

  clearEvidence();
  status_ = LocalizationStatus::Normal;
  reason_ = reason;
  tr.current = status_;
  tr.reason = reason_;
  tr.changed = tr.previous != tr.current;
  if (tr.changed) {
    advanceGeneration();
  }
  return tr;
}

LocalizationTransition LocalizationStateMachine::onCorrectionConflict(
  const std::string & reason, const int conflicts_before_suspect)
{
  LocalizationTransition tr;
  tr.previous = status_;
  tr.current = status_;
  tr.reason = reason_;
  if (!poseTrusted(status_)) {
    return tr;
  }

  ++consecutive_conflicts_;
  consecutive_suspect_failures_ = 0;
  const int threshold = std::max(1, conflicts_before_suspect);
  std::ostringstream oss;
  oss << "correction conflict " << consecutive_conflicts_ << "/" << threshold << ": " << reason;
  reason_ = oss.str();
  status_ =
    consecutive_conflicts_ >= threshold ? LocalizationStatus::Suspect : LocalizationStatus::ObsDegraded;
  if (status_ == LocalizationStatus::Suspect) {
    clearEvidence();
  }
  tr.current = status_;
  tr.reason = reason_;
  tr.changed = tr.previous != tr.current;
  if (tr.changed) {
    advanceGeneration();
  }
  return tr;
}

LocalizationTransition LocalizationStateMachine::forceLost(const std::string & reason)
{
  LocalizationTransition tr;
  tr.previous = status_;
  clearEvidence();
  status_ = LocalizationStatus::Lost;
  reason_ = reason;
  tr.current = status_;
  tr.reason = reason_;
  tr.changed = tr.previous != tr.current;
  advanceGeneration();
  return tr;
}

LocalizationTransition LocalizationStateMachine::onRecoveryFailure(
  const int suspect_failures_before_lost, const std::string & source_name)
{
  LocalizationTransition tr;
  tr.previous = status_;
  if (status_ == LocalizationStatus::Suspect) {
    ++consecutive_suspect_failures_;
    const int limit = std::max(1, suspect_failures_before_lost);
    std::ostringstream oss;
    oss << source_name << " recovery failed " << consecutive_suspect_failures_ << "/" << limit
        << " in SUSPECT";
    if (consecutive_suspect_failures_ >= limit) {
      status_ = LocalizationStatus::Lost;
      oss << "; escalating to LOST";
    }
    reason_ = oss.str();
  } else if (status_ == LocalizationStatus::Lost) {
    reason_ = source_name + " global recovery failed in LOST";
  } else {
    reason_ = "initial global localization via " + source_name + " pending";
  }

  tr.current = status_;
  tr.reason = reason_;
  tr.changed = tr.previous != tr.current;
  if (tr.changed) {
    advanceGeneration();
  }
  return tr;
}

void TrustedPoseProjector::clear()
{
  has_pose_ = false;
  trusted_map_body_ = Eigen::Matrix4d::Identity();
  epoch_ = 0;
  stamp_sec_ = 0.0;
}

bool TrustedPoseProjector::updateIfNewer(
  const Eigen::Matrix4d & T_map_body, const double stamp_sec, const uint64_t epoch)
{
  if (!T_map_body.allFinite() || !std::isfinite(stamp_sec) || stamp_sec <= 0.0) {
    return false;
  }
  if (has_pose_ && (epoch < epoch_ || (epoch == epoch_ && stamp_sec < stamp_sec_))) {
    return false;
  }
  return commitCorrection(T_map_body, stamp_sec, epoch);
}

bool TrustedPoseProjector::commitCorrection(
  const Eigen::Matrix4d & T_map_body, const double stamp_sec, const uint64_t epoch)
{
  if (!T_map_body.allFinite()) {
    return false;
  }
  trusted_map_body_ = T_map_body;
  epoch_ = epoch;
  stamp_sec_ = stamp_sec;
  has_pose_ = true;
  return true;
}

TrustedPoseProjector::Projection TrustedPoseProjector::project(const bool pose_trusted,
  const Eigen::Matrix4d & T_map_odom_nominal,
  const Eigen::Matrix4d & T_odom_body) const
{
  Projection out;
  out.global_pose_available = pose_trusted || has_pose_;
  if (!pose_trusted && has_pose_) {
    out.T_map_body = trusted_map_body_;
    out.T_map_odom = trusted_map_body_ * poseInverse(T_odom_body);
    out.frozen_from_cache = true;
    return out;
  }
  out.T_map_odom = T_map_odom_nominal;
  out.T_map_body = T_map_odom_nominal * T_odom_body;
  return out;
}

BackendResetCoordinator::BackendResetCoordinator() : requester_instance_id_(makeRequesterId())
{
}

uint64_t BackendResetCoordinator::makeRequesterId() noexcept
{
  uint64_t entropy = 0;
  try {
    std::random_device rd;
    entropy = (static_cast<uint64_t>(rd()) << 32U) ^ static_cast<uint64_t>(rd());
  } catch (...) {
    entropy = 0;
  }
  uint64_t v = entropy ^ static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
  v ^= v >> 30U;
  v *= 0xbf58476d1ce4e5b9ULL;
  v ^= v >> 27U;
  v *= 0x94d049bb133111ebULL;
  v ^= v >> 31U;
  return v != 0U ? v : 1U;
}

void BackendResetCoordinator::clearRuntimeState()
{
  active_.reset();
  last_request_at_ = -1.0e9;
  last_attempt_at_ = -1.0e9;
}

bool BackendResetCoordinator::canBegin(const double now_steady_sec, const double min_gap_sec) const
{
  if (active_.has_value()) {
    return false;
  }
  return (now_steady_sec - last_request_at_) >= std::max(0.0, min_gap_sec);
}

std::optional<FrontendResetTransaction> BackendResetCoordinator::begin(const double now_steady_sec,
  const double min_gap_sec,
  const uint64_t active_epoch,
  const bool queue_during_cooldown)
{
  if (active_ || (!queue_during_cooldown && !canBegin(now_steady_sec, min_gap_sec)) ||
      active_epoch == std::numeric_limits<uint64_t>::max()) {
    return std::nullopt;
  }
  uint64_t tx_id = ++next_transaction_id_;
  if (tx_id == 0U) {
    tx_id = ++next_transaction_id_;
  }
  active_ = FrontendResetTransaction{requester_instance_id_, tx_id, active_epoch + 1U};
  earliest_send_at_ = last_request_at_ + std::max(0., min_gap_sec);
  return active_;
}

bool BackendResetCoordinator::tryMarkSent(const double now_steady_sec)
{
  if (!active_ || active_->transaction_id == last_sent_transaction_id_ ||
      now_steady_sec < earliest_send_at_) {
    return false;
  }
  last_request_at_ = last_attempt_at_ = now_steady_sec;
  last_sent_transaction_id_ = active_->transaction_id;
  return true;
}

void BackendResetCoordinator::cancelUnsent()
{
  if (active_ && active_->transaction_id != last_sent_transaction_id_) {
    active_.reset();
  }
}

std::optional<FrontendResetTransaction> BackendResetCoordinator::retryIfExpired(
  const double now_steady_sec, const double response_timeout_sec)
{
  if (!active_ || active_->transaction_id != last_sent_transaction_id_ ||
      (now_steady_sec - last_attempt_at_) < std::max(0.5, response_timeout_sec)) {
    return std::nullopt;
  }
  last_attempt_at_ = now_steady_sec;
  return active_;
}

bool BackendResetCoordinator::completeTransaction(const uint64_t transaction_id, const bool succeeded)
{
  if (!active_ || active_->transaction_id != transaction_id ||
      transaction_id != last_sent_transaction_id_) {
    return false;
  }
  active_.reset();
  if (succeeded) {
    ++completed_resets_;
  }
  return true;
}

}  // namespace icp_relocalization::v2
