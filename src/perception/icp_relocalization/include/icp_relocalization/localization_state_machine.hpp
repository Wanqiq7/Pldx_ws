#pragma once

#include "icp_relocalization/se3_math.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace icp_relocalization::v2 {

enum class LocalizationStatus
{
  Initializing,
  Normal,
  ObsDegraded,
  Suspect,
  Lost,
};

enum class TrustedCorrectionSource
{
  RegularObservation,
  Relocalization,
};

struct LocalizationTransition
{
  LocalizationStatus previous{LocalizationStatus::Initializing};
  LocalizationStatus current{LocalizationStatus::Initializing};
  bool changed{false};
  std::string reason;
};

struct LocalizationStateSnapshot
{
  LocalizationStatus status{LocalizationStatus::Initializing};
  std::string reason;
  uint64_t generation{1};
  int consecutive_conflicts{0};
  int consecutive_model_invalid{0};
  int consecutive_suspect_failures{0};
};

class LocalizationStateMachine
{
public:
  static const char * statusName(LocalizationStatus status);
  static bool poseTrusted(LocalizationStatus status);
  static bool tfFrozen(LocalizationStatus status);
  static bool recoveryPath(LocalizationStatus status);

  LocalizationStatus status() const noexcept { return status_; }
  const std::string & reason() const noexcept { return reason_; }
  uint64_t generation() const noexcept { return generation_; }
  LocalizationStateSnapshot snapshot() const;

  void initialize(const std::string & reason);
  void onFrontendResetCompleted();
  void clearEvidence();

  LocalizationTransition onVelocityOrJumpSpike(const std::string & reason, bool escalate_to_lost = false);
  LocalizationTransition onObservationModelInvalid(
    const std::string & reason, int model_invalid_before_suspect = 1);
  LocalizationTransition onTrustedCorrection(const std::string & reason, TrustedCorrectionSource source);
  LocalizationTransition onCorrectionConflict(const std::string & reason, int conflicts_before_suspect);
  LocalizationTransition forceLost(const std::string & reason);
  LocalizationTransition onRecoveryFailure(
    int suspect_failures_before_lost, const std::string & source_name);

private:
  void advanceGeneration();

  LocalizationStatus status_{LocalizationStatus::Initializing};
  std::string reason_{"initializing"};
  uint64_t generation_{1};
  int consecutive_conflicts_{0};
  int consecutive_model_invalid_{0};
  int consecutive_suspect_failures_{0};
};

// Projects map->odom TF dynamically: uses nominal T_map_odom when trusted, and freezes
// the last trusted T_map_body when SUSPECT/LOST so diverging odometry cannot fling the robot.
class TrustedPoseProjector
{
public:
  struct Projection
  {
    Eigen::Matrix4d T_map_odom{Eigen::Matrix4d::Identity()};
    Eigen::Matrix4d T_map_body{Eigen::Matrix4d::Identity()};
    bool global_pose_available{false};
    bool frozen_from_cache{false};
  };

  void clear();
  bool hasPose() const noexcept { return has_pose_; }
  const Eigen::Matrix4d & trustedMapBodyPose() const noexcept { return trusted_map_body_; }
  uint64_t trustedEpoch() const noexcept { return epoch_; }
  double trustedStamp() const noexcept { return stamp_sec_; }

  bool updateIfNewer(const Eigen::Matrix4d & T_map_body, double stamp_sec, uint64_t epoch);
  bool commitCorrection(const Eigen::Matrix4d & T_map_body, double stamp_sec, uint64_t epoch);

  Projection project(bool pose_trusted,
    const Eigen::Matrix4d & T_map_odom_nominal,
    const Eigen::Matrix4d & T_odom_body) const;

private:
  bool has_pose_{false};
  Eigen::Matrix4d trusted_map_body_{Eigen::Matrix4d::Identity()};
  uint64_t epoch_{0};
  double stamp_sec_{0.0};
};

struct FrontendResetTransaction
{
  uint64_t requester_instance_id{0};
  uint64_t transaction_id{0};
  uint64_t target_epoch{0};
};

class BackendResetCoordinator
{
public:
  BackendResetCoordinator();

  uint64_t requesterInstanceId() const noexcept { return requester_instance_id_; }
  bool pending() const noexcept { return active_.has_value(); }
  uint64_t lastSentTransactionId() const noexcept { return last_sent_transaction_id_; }
  uint64_t completedResets() const noexcept { return completed_resets_; }

  void clearRuntimeState();
  bool canBegin(double now_steady_sec, double min_gap_sec) const;
  std::optional<FrontendResetTransaction> begin(
    double now_steady_sec, double min_gap_sec, uint64_t active_epoch, bool queue_during_cooldown = false);
  // Reserve an automatic reset immediately, but start its timeout only on dispatch.
  bool tryMarkSent(double now_steady_sec);
  void cancelUnsent();
  std::optional<FrontendResetTransaction> retryIfExpired(
    double now_steady_sec, double response_timeout_sec);
  bool completeTransaction(uint64_t transaction_id, bool succeeded);

private:
  static uint64_t makeRequesterId() noexcept;

  const uint64_t requester_instance_id_;
  std::optional<FrontendResetTransaction> active_;
  uint64_t next_transaction_id_{0};
  uint64_t last_sent_transaction_id_{0};
  uint64_t completed_resets_{0};
  double earliest_send_at_{-1.0e9};
  double last_request_at_{-1.0e9};
  double last_attempt_at_{-1.0e9};
};

}  // namespace icp_relocalization::v2
