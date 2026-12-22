#pragma once

#include "icp_relocalization/se3_math.hpp"

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace icp_relocalization::v2 {

struct RegistrationConfig
{
  double target_voxel_resolution{0.10};
  double coarse_voxel_resolution{0.25};
  double source_voxel_resolution{0.15};
  int max_iterations{20};
  int coarse_max_iterations{14};
  double max_correspondence_distance{0.40};
  double coarse_max_correspondence_distance{1.80};
  double max_plane_neighbor_distance{0.60};
  int plane_knn{10};
  double max_plane_eigenvalue_ratio{0.18};
  double tracking_plane_full_weight_ratio{0.02};
  double min_plane_middle_eigenvalue_ratio{0.08};
  int min_correspondences{60};
  double min_correspondence_ratio{0.35};
  double coarse_trigger_min_correspondence_ratio{0.30};
  double min_overlap_ratio{0.45};
  double overlap_distance{0.35};
  double max_rmse{0.15};
  double huber_delta{0.10};
  double coarse_huber_delta{0.35};
  double residual_std_floor{0.025};
  double measurement_translation_std_floor{0.006};
  double measurement_rotation_std_floor_rad{0.0005};
  int min_coverage_sectors{6};
  double degeneracy_condition_threshold{10.0};
};

struct PoseHessianAnalysis
{
  bool valid{false};
  std::string invalid_reason;
  Matrix6d hessian{Matrix6d::Zero()};
  Matrix6d diagonal_sqrt{Matrix6d::Identity()};
  Matrix6d inverse_diagonal_sqrt{Matrix6d::Identity()};
  Vector6d eigenvalues{Vector6d::Zero()};
  Matrix6d eigenvectors{Matrix6d::Identity()};
  int rank{0};
  Eigen::Vector3d translation_spectrum{Eigen::Vector3d::Zero()};
  Eigen::Vector3d rotation_spectrum{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d translation_basis{Eigen::Matrix3d::Identity()};
  Eigen::Matrix3d rotation_basis{Eigen::Matrix3d::Identity()};
  Vector6d aligned_strength{Vector6d::Zero()};
  std::array<bool, 6> weak_directions{{true, true, true, true, true, true}};
  double translation_condition{std::numeric_limits<double>::infinity()};
  double rotation_condition{std::numeric_limits<double>::infinity()};
  Matrix6d preconditioner{Matrix6d::Identity()};
};

struct PoseLinearSolveReport
{
  int iterations{0};
  double relative_residual{std::numeric_limits<double>::infinity()};
  bool used_rank_fallback{false};
};

struct ObservabilityQuality
{
  int source_points{0};
  int correspondences{0};
  double correspondence_ratio{0.0};
  double overlap_ratio{0.0};
  int coverage_sectors{0};
  double rmse{std::numeric_limits<double>::infinity()};
  double min_eigenvalue{0.0};
  double max_eigenvalue{0.0};
  double condition_number{std::numeric_limits<double>::infinity()};
  int observable_rank{0};
  Eigen::Vector3d translation_spectrum{Eigen::Vector3d::Zero()};
  Eigen::Vector3d rotation_spectrum{Eigen::Vector3d::Zero()};
  double translation_condition{std::numeric_limits<double>::infinity()};
  double rotation_condition{std::numeric_limits<double>::infinity()};
  std::array<bool, 6> weak_directions{{true, true, true, true, true, true}};
  bool residual_ok{false};
  bool correspondences_ok{false};
  bool overlap_ok{false};
  bool observable{false};
};

struct PoseMeasurementInformation
{
  bool valid{false};
  int rank{0};
  double residual_variance{0.0};
  PoseSqrtInformation sqrt_information_left;
  PoseSqrtInformation sqrt_information_right;
  Matrix6d covariance_local{Matrix6d::Zero()};
  bool covariance_valid{false};
  std::string invalid_reason;
};

struct RegistrationResult
{
  bool converged{false};
  bool used_coarse_level{false};
  int iterations{0};
  double elapsed_ms{0.0};
  double model_validity_rmse_limit{0.0};
  Eigen::Matrix4d T_map_source{Eigen::Matrix4d::Identity()};
  ObservabilityQuality quality;
  PoseHessianAnalysis hessian_analysis;
  PoseLinearSolveReport linear_solve;
  PoseMeasurementInformation measurement_information;

  bool likelihoodValid() const
  {
    return converged && T_map_source.allFinite() && measurement_information.valid &&
           measurement_information.rank > 0;
  }

  // Partial-rank safe validity for NORMAL tracking (tolerates degenerate corridors).
  bool modelValid() const
  {
    return likelihoodValid() && std::isfinite(quality.rmse) && quality.rmse <= model_validity_rmse_limit;
  }

  // A weak corridor direction is acceptable, but a noisy match must not
  // erase recent conflict evidence just because its innovation is small.
  bool canRestoreTracking() const { return modelValid() && quality.residual_ok; }

  // Strict full-rank 6-DOF validity for cold-start initialization and relocalization anchors.
  bool anchorValid() const
  {
    return likelihoodValid() && quality.residual_ok && quality.correspondences_ok && quality.overlap_ok &&
           quality.observable && measurement_information.covariance_valid;
  }
};

PoseHessianAnalysis analyzePoseHessian(const Matrix6d & hessian, double degeneracy_condition_threshold);

bool solveObservablePoseSystem(const PoseHessianAnalysis & analysis,
  const Vector6d & gradient,
  Vector6d * increment,
  PoseLinearSolveReport * report = nullptr);

bool betterRegistrationResult(const RegistrationResult & lhs, const RegistrationResult & rhs);

// Immutable, thread-safe global two-level (fine + coarse) point-to-plane registration engine.
class PointToPlaneRegistration
{
public:
  enum class Mode
  {
    Anchor,
    Tracking
  };

  PointToPlaneRegistration();
  ~PointToPlaneRegistration();

  PointToPlaneRegistration(const PointToPlaneRegistration &) = delete;
  PointToPlaneRegistration & operator=(const PointToPlaneRegistration &) = delete;

  bool setTargetMap(const Cloud & global_map, const RegistrationConfig & config);
  bool ready() const noexcept;
  const RegistrationConfig & config() const noexcept { return config_; }

  Cloud::ConstPtr fineTargetCloud() const;

  // Thread-safe after setTargetMap() completes.
  RegistrationResult align(const Cloud & source_local,
    const Eigen::Matrix4d & initial_T_map_source,
    double information_scale = 1.0,
    bool force_coarse = false,
    Mode mode = Mode::Anchor) const;

  // Thread-safe overlap ratio against the fine target KD-tree.
  double computeOverlap(
    const Cloud & source_local, const Eigen::Matrix4d & T_map_source, double distance) const;

private:
  struct PreparedPlane
  {
    Eigen::Vector3d point{Eigen::Vector3d::Zero()};
    Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
    double tracking_weight{1.0};
    bool valid{false};
  };

  struct PlaneCorrespondence
  {
    Eigen::Vector3d source{Eigen::Vector3d::Zero()};
    Eigen::Vector3d target{Eigen::Vector3d::Zero()};
    Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
    double residual{0.0};
    double tracking_weight{1.0};
  };

  struct PreparedLevel;

  struct LevelRun
  {
    Eigen::Matrix4d estimate{Eigen::Matrix4d::Identity()};
    std::vector<PlaneCorrespondence> correspondences;
    PoseHessianAnalysis hessian_analysis;
    PoseLinearSolveReport linear_solve;
    int iterations{0};
    bool converged{false};
  };

  bool prepareLevel(const Cloud & input_cloud,
    double voxel_size,
    double max_corr_dist,
    double max_plane_neighbor_dist,
    double huber_delta,
    int min_correspondences,
    std::unique_ptr<PreparedLevel> & level_out) const;

  std::vector<PlaneCorrespondence> buildCorrespondences(
    const PreparedLevel & level, const Cloud & source, const Eigen::Matrix4d & T_map_source) const;

  Eigen::Matrix4d solveOnce(const std::vector<PlaneCorrespondence> & correspondences,
    const Eigen::Matrix4d & T_map_source,
    double huber_delta,
    double max_correspondence_distance,
    bool is_coarse,
    Mode mode,
    PoseHessianAnalysis * analysis,
    bool * solved,
    PoseLinearSolveReport * report) const;

  LevelRun runLevel(const PreparedLevel & level,
    const Cloud & source,
    const Eigen::Matrix4d & initial_guess,
    int max_iterations,
    bool is_coarse,
    Mode mode,
    std::vector<PlaneCorrespondence> initial_correspondences) const;

  ObservabilityQuality evaluateQuality(const std::vector<PlaneCorrespondence> & correspondences,
    const Cloud & source,
    const Eigen::Matrix4d & T_map_source,
    const PoseHessianAnalysis & analysis) const;

  PoseMeasurementInformation buildMeasurementInformation(const PoseHessianAnalysis & analysis,
    const Eigen::Matrix4d & T_map_source,
    double rmse,
    int correspondences,
    double information_scale) const;

  static double residualRmse(const std::vector<PlaneCorrespondence> & correspondences);

  RegistrationConfig config_;
  std::unique_ptr<PreparedLevel> fine_level_;
  std::unique_ptr<PreparedLevel> coarse_level_;
};

}  // namespace icp_relocalization::v2
