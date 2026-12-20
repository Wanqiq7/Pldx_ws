#pragma once

#include "icp_relocalization/se3_math.hpp"

#include <cstdint>
#include <string>

namespace icp_relocalization::v2 {

struct OdometryNoiseConfig
{
  double translation_variance_per_second{0.0004};
  double rotation_variance_per_second{1.0e-5};
  double translation_variance_per_meter{0.0005};
  double rotation_variance_per_radian{2.0e-5};
  double min_translation_variance{1.0e-6};
  double min_rotation_variance{1.0e-7};

  Matrix6d covariance(double dt_sec, double delta_translation_m, double delta_rotation_rad) const;
};

struct InnovationAssessment
{
  bool valid{false};
  int degrees_of_freedom{0};
  double nis{0.0};
  double upper_tail_probability{0.0};
  std::string invalid_reason;
};

struct FilterPrediction
{
  Eigen::Matrix4d T_map_body{Eigen::Matrix4d::Identity()};
  Matrix6d covariance_local{Matrix6d::Identity()};
  double dt_sec{0.0};
  double delta_translation_m{0.0};
  double delta_rotation_rad{0.0};
};

struct FilterUpdateResult
{
  bool updated{false};
  Eigen::Matrix4d T_map_odom{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d T_map_body{Eigen::Matrix4d::Identity()};
  Matrix6d covariance_local{Matrix6d::Identity()};
  double applied_translation_m{0.0};
  double applied_rotation_rad{0.0};
};

// Exact on-manifold SE(3) Markov-chain pose filter with partial-rank observability fusion
// and exact chi-squared NIS innovation gating.
class PoseChainFilter
{
public:
  explicit PoseChainFilter(const OdometryNoiseConfig & noise = OdometryNoiseConfig{});

  void configure(const OdometryNoiseConfig & noise);
  void reset();

  bool anchored() const noexcept { return anchored_; }
  uint64_t anchorEpoch() const noexcept { return anchor_epoch_; }
  const Eigen::Matrix4d & mapFromOdom() const noexcept { return T_map_odom_; }
  const Eigen::Matrix4d & lastMapBodyPose() const noexcept { return T_last_map_body_; }
  const Matrix6d & lastCovariance() const noexcept { return P_last_local_; }

  void anchor(const Eigen::Matrix4d & T_map_body,
    const Eigen::Matrix4d & T_odom_body,
    const Matrix6d & covariance_local,
    double stamp_sec,
    uint64_t epoch);

  FilterPrediction predict(const Eigen::Matrix4d & T_odom_body, double stamp_sec) const;

  static InnovationAssessment assessInnovation(const Eigen::Matrix4d & T_pred,
    const Matrix6d & P_pred_local,
    const Eigen::Matrix4d & T_meas,
    const PoseSqrtInformation & L_right);

  FilterUpdateResult update(const FilterPrediction & prediction,
    const Eigen::Matrix4d & T_meas,
    const PoseSqrtInformation & L_right,
    const Eigen::Matrix4d & T_odom_body,
    double stamp_sec);

  // Advance chain state with odometry only (e.g. during OBS_DEGRADED when rejecting a conflicting obs).
  void propagateOnly(
    const FilterPrediction & prediction, const Eigen::Matrix4d & T_odom_body, double stamp_sec);

private:
  OdometryNoiseConfig noise_;
  bool anchored_{false};
  uint64_t anchor_epoch_{0};
  double last_stamp_sec_{0.0};
  Eigen::Matrix4d T_map_odom_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d T_last_odom_body_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d T_last_map_body_{Eigen::Matrix4d::Identity()};
  Matrix6d P_last_local_{Matrix6d::Identity() * 0.01};
};

}  // namespace icp_relocalization::v2
