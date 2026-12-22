#include "icp_relocalization/point_to_plane_registration.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <nanoflann.hpp>
#include <numeric>

namespace icp_relocalization::v2 {
namespace {

constexpr double kRoundoff = 64.0 * std::numeric_limits<double>::epsilon();

struct NanoflannCloudAdaptor
{
  const Cloud & cloud;
  explicit NanoflannCloudAdaptor(const Cloud & c) : cloud(c) {}
  inline std::size_t kdtree_get_point_count() const { return cloud.points.size(); }
  inline float kdtree_get_pt(const std::size_t idx, const std::size_t dim) const
  {
    const auto & p = cloud.points[idx];
    if (dim == 0) {
      return p.x;
    }
    if (dim == 1) {
      return p.y;
    }
    return p.z;
  }
  template <class BBOX> bool kdtree_get_bbox(BBOX &) const { return false; }
};

using NanoflannTree =
  nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float, NanoflannCloudAdaptor>,
    NanoflannCloudAdaptor,
    3,
    std::size_t>;

Eigen::Matrix3d pseudoInverse3x3(const Eigen::Matrix3d & matrix)
{
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(matrix);
  if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) {
    return Eigen::Matrix3d::Zero();
  }
  const double tolerance = kRoundoff * solver.eigenvalues().cwiseAbs().maxCoeff();
  Eigen::Vector3d inv = Eigen::Vector3d::Zero();
  for (int i = 0; i < 3; ++i) {
    if (solver.eigenvalues()(i) > tolerance) {
      inv(i) = 1.0 / solver.eigenvalues()(i);
    }
  }
  return solver.eigenvectors() * inv.asDiagonal() * solver.eigenvectors().transpose();
}

bool analyzeSchurBlock(const Eigen::Matrix3d & schur,
  const Eigen::Matrix3d & original,
  const double limit,
  Eigen::Vector3d * spectrum,
  Eigen::Matrix3d * aligned_basis,
  Eigen::Vector3d * strength,
  std::array<bool, 6> * weak,
  const int offset,
  double * condition,
  Eigen::Matrix3d * preconditioner)
{
  const Eigen::Matrix3d symmetric = 0.5 * (schur + schur.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(symmetric);
  if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) {
    return false;
  }
  const double roundoff = kRoundoff * original.norm();
  if (solver.eigenvalues().minCoeff() < -8.0 * roundoff) {
    return false;
  }
  *spectrum = solver.eigenvalues().cwiseMax(0.0);
  for (int i = 0; i < 3; ++i) {
    if ((*spectrum)(i) <= roundoff) {
      (*spectrum)(i) = 0.0;
    }
  }
  const double largest = spectrum->maxCoeff();
  *condition =
    spectrum->minCoeff() > 0.0 ? largest / spectrum->minCoeff() : std::numeric_limits<double>::infinity();

  std::array<int, 3> order{0, 1, 2};
  std::array<int, 3> best = order;
  double best_score = -1.0;
  do {
    double score = 0.0;
    for (int axis = 0; axis < 3; ++axis) {
      score += std::abs(solver.eigenvectors()(axis, order[static_cast<std::size_t>(axis)]));
    }
    if (score > best_score) {
      best = order;
      best_score = score;
    }
  } while (std::next_permutation(order.begin(), order.end()));

  Eigen::Vector3d inv = Eigen::Vector3d::Zero();
  const double floor_val = std::max(largest / limit, std::max(roundoff, 1.0e-300));
  for (int axis = 0; axis < 3; ++axis) {
    const int mode = best[static_cast<std::size_t>(axis)];
    aligned_basis->col(axis) = solver.eigenvectors().col(mode);
    if ((*aligned_basis)(axis, axis) < 0.0) {
      aligned_basis->col(axis) *= -1.0;
    }
    (*strength)(axis) = largest > 0.0 ? (*spectrum)(mode) / largest : 0.0;
    (*weak)[static_cast<std::size_t>(offset + axis)] = (*strength)(axis) < (1.0 / limit);
    inv(axis) = 1.0 / std::max((*spectrum)(mode), floor_val);
  }
  *preconditioner = (*aligned_basis) * inv.asDiagonal() * aligned_basis->transpose();
  return preconditioner->allFinite();
}

double huberWeight(const double residual, const double delta)
{
  if (delta <= 0.0) {
    return 1.0;
  }
  const double a = std::abs(residual);
  return a <= delta ? 1.0 : delta / a;
}

int horizontalSector(const Eigen::Vector3d & p, const int num_sectors)
{
  const double angle = std::atan2(p.y(), p.x());
  const int idx = static_cast<int>(
    std::floor((normalizeAngle(angle) + kPi) / (2.0 * kPi) * static_cast<double>(num_sectors)));
  return std::clamp(idx, 0, num_sectors - 1);
}

// Apply common-mode covariance floor to a right-tangent sqrt information matrix L (r x 6):
//   Cov_eff = (L^T L)^+ + C_floor  ->  in subspace of L:  S = I_r + L C_floor L^T
//   L_bounded = S^{-1/2} L
bool applyCommonModeFloor(
  const PoseSqrtInformation & L_in, const Matrix6d & C_floor, PoseSqrtInformation * L_out)
{
  const Eigen::Index r = L_in.rows();
  if (r <= 0 || L_in.cols() != 6 || !L_in.allFinite() || !C_floor.allFinite()) {
    return false;
  }
  Eigen::MatrixXd S = Eigen::MatrixXd::Identity(r, r) + L_in * C_floor * L_in.transpose();
  S = 0.5 * (S + S.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(S);
  if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite() ||
      solver.eigenvalues().minCoeff() <= 1.0e-12) {
    return false;
  }
  const Eigen::VectorXd inv_sqrt = solver.eigenvalues().cwiseSqrt().cwiseInverse();
  const Eigen::MatrixXd S_inv_sqrt =
    solver.eigenvectors() * inv_sqrt.asDiagonal() * solver.eigenvectors().transpose();
  *L_out = S_inv_sqrt * L_in;
  return L_out->allFinite();
}

}  // namespace

struct PointToPlaneRegistration::PreparedLevel
{
  Cloud::Ptr target;
  std::unique_ptr<NanoflannCloudAdaptor> adaptor;
  std::unique_ptr<NanoflannTree> tree;
  std::vector<PreparedPlane> planes;
  double max_correspondence_distance{0.4};
  double huber_delta{0.1};
  int min_correspondences{60};
};

PointToPlaneRegistration::PointToPlaneRegistration() = default;
PointToPlaneRegistration::~PointToPlaneRegistration() = default;

PoseHessianAnalysis analyzePoseHessian(const Matrix6d & hessian, const double requested_limit)
{
  PoseHessianAnalysis out;
  if (!hessian.allFinite()) {
    out.invalid_reason = "pose Hessian contains non-finite values";
    return out;
  }
  const double limit = (std::isfinite(requested_limit) && requested_limit > 1.0) ? requested_limit : 10.0;
  out.hessian = 0.5 * (hessian + hessian.transpose());
  const double magnitude = out.hessian.cwiseAbs().maxCoeff();
  if (magnitude == 0.0) {
    out.valid = true;
    out.weak_directions.fill(true);
    return out;
  }

  for (const int offset : {0, 3}) {
    const double scale = std::max(out.hessian.block<3, 3>(offset, offset).norm(), magnitude * kRoundoff);
    const double root = std::sqrt(scale);
    out.diagonal_sqrt.block<3, 3>(offset, offset) = root * Eigen::Matrix3d::Identity();
    out.inverse_diagonal_sqrt.block<3, 3>(offset, offset) = (1.0 / root) * Eigen::Matrix3d::Identity();
  }

  const Matrix6d balanced = out.inverse_diagonal_sqrt * out.hessian * out.inverse_diagonal_sqrt;
  Eigen::SelfAdjointEigenSolver<Matrix6d> full(balanced);
  if (full.info() != Eigen::Success || !full.eigenvalues().allFinite()) {
    out.invalid_reason = "pose Hessian eigendecomposition failed";
    return out;
  }
  const double max_eig = full.eigenvalues().cwiseAbs().maxCoeff();
  const double roundoff_tol = kRoundoff * max_eig;
  if (full.eigenvalues().minCoeff() < -8.0 * roundoff_tol) {
    out.invalid_reason = "pose Hessian is materially indefinite";
    return out;
  }
  // Drop both machine-precision nullspace and truly degenerate noise-dominated modes
  // (e.g. slight corner-PCA normal leakage along a smooth corridor axis).
  const double nullspace_ratio = std::clamp(1.0 / (limit * limit * 10.0), kRoundoff, 1.0e-3);
  const double tolerance = std::max(roundoff_tol, nullspace_ratio * max_eig);
  out.eigenvalues = full.eigenvalues();
  out.eigenvectors = full.eigenvectors();
  for (int i = 0; i < 6; ++i) {
    if (out.eigenvalues(i) > tolerance) {
      ++out.rank;
    } else {
      out.eigenvalues(i) = 0.0;
    }
  }

  const Eigen::Matrix3d tt = out.hessian.topLeftCorner<3, 3>();
  const Eigen::Matrix3d rr = out.hessian.bottomRightCorner<3, 3>();
  const Eigen::Matrix3d tr = out.hessian.topRightCorner<3, 3>();
  const Eigen::Matrix3d st = tt - tr * pseudoInverse3x3(rr) * tr.transpose();
  const Eigen::Matrix3d sr = rr - tr.transpose() * pseudoInverse3x3(tt) * tr;

  Eigen::Matrix3d pt;
  Eigen::Matrix3d pr;
  Eigen::Vector3d strength_t;
  Eigen::Vector3d strength_r;
  if (!analyzeSchurBlock(st,
        tt,
        limit,
        &out.translation_spectrum,
        &out.translation_basis,
        &strength_t,
        &out.weak_directions,
        0,
        &out.translation_condition,
        &pt) ||
      !analyzeSchurBlock(sr,
        rr,
        limit,
        &out.rotation_spectrum,
        &out.rotation_basis,
        &strength_r,
        &out.weak_directions,
        3,
        &out.rotation_condition,
        &pr)) {
    out.invalid_reason = "Schur complement is invalid or materially indefinite";
    return out;
  }

  out.aligned_strength << strength_t, strength_r;
  out.preconditioner.setZero();
  out.preconditioner.topLeftCorner<3, 3>() = pt;
  out.preconditioner.bottomRightCorner<3, 3>() = pr;
  out.valid = true;
  return out;
}

bool solveObservablePoseSystem(const PoseHessianAnalysis & analysis,
  const Vector6d & gradient,
  Vector6d * increment,
  PoseLinearSolveReport * diagnostics)
{
  PoseLinearSolveReport report;
  if (diagnostics != nullptr) {
    *diagnostics = report;
  }
  if (increment == nullptr || !analysis.valid || analysis.rank == 0 || !gradient.allFinite()) {
    return false;
  }
  increment->setZero();
  const double rhs_norm = (analysis.inverse_diagonal_sqrt * gradient).norm();
  if (rhs_norm == 0.0) {
    report.relative_residual = 0.0;
    if (diagnostics != nullptr) {
      *diagnostics = report;
    }
    return true;
  }

  const auto relativeResidual = [&](const Vector6d & val) {
    return (analysis.inverse_diagonal_sqrt * (gradient - analysis.hessian * val)).norm() / rhs_norm;
  };

  constexpr double kTol = 1.0e-10;
  if (analysis.rank == 6) {
    Vector6d residual = gradient;
    Vector6d z = analysis.preconditioner * residual;
    Vector6d direction = z;
    double rz = residual.dot(z);
    for (int i = 0; i < 24; ++i) {
      const Vector6d hd = analysis.hessian * direction;
      const double denom = direction.dot(hd);
      if (!std::isfinite(denom) || denom <= 0.0 || !std::isfinite(rz) || rz <= 0.0) {
        break;
      }
      const double alpha = rz / denom;
      *increment += alpha * direction;
      residual -= alpha * hd;
      report.iterations = i + 1;
      report.relative_residual = relativeResidual(*increment);
      if (increment->allFinite() && report.relative_residual <= kTol) {
        if (diagnostics != nullptr) {
          *diagnostics = report;
        }
        return true;
      }
      z = analysis.preconditioner * residual;
      const double next = residual.dot(z);
      if (!std::isfinite(next)) {
        break;
      }
      direction = z + (next / rz) * direction;
      rz = next;
    }
  }

  Vector6d inv = Vector6d::Zero();
  Vector6d obs_mask = Vector6d::Zero();
  for (int i = 0; i < 6; ++i) {
    if (analysis.eigenvalues(i) > 0.0) {
      inv(i) = 1.0 / analysis.eigenvalues(i);
      obs_mask(i) = 1.0;
    }
  }
  const Vector6d bal_rhs = analysis.inverse_diagonal_sqrt * gradient;
  const Vector6d proj_rhs = analysis.eigenvectors.transpose() * bal_rhs;
  *increment =
    analysis.inverse_diagonal_sqrt * analysis.eigenvectors * (inv.array() * proj_rhs.array()).matrix();
  report.used_rank_fallback = true;
  // Evaluate residual within the retained observable eigenspace (unobservable directions are
  // intentionally zeroed so corridor noise cannot slide the estimate).
  const Vector6d bal_res = analysis.eigenvectors.transpose() *
                           (analysis.inverse_diagonal_sqrt * (gradient - analysis.hessian * (*increment)));
  const double obs_rhs_norm = (obs_mask.array() * proj_rhs.array()).matrix().norm();
  const double obs_res_norm = (obs_mask.array() * bal_res.array()).matrix().norm();
  report.relative_residual = obs_rhs_norm > 0.0 ? (obs_res_norm / obs_rhs_norm) : 0.0;
  if (diagnostics != nullptr) {
    *diagnostics = report;
  }
  return increment->allFinite() && report.relative_residual <= 1.0e-7;
}

bool betterRegistrationResult(const RegistrationResult & lhs, const RegistrationResult & rhs)
{
  // Strongly prefer substantially higher overlap so a full-support true match
  // beats a partial accidental match with marginally smaller RMSE.
  if (lhs.quality.overlap_ratio > rhs.quality.overlap_ratio + 0.05) {
    return true;
  }
  if (lhs.quality.overlap_ratio < rhs.quality.overlap_ratio - 0.05) {
    return false;
  }
  // Within comparable overlap, prefer lower RMSE, then higher overlap.
  if (lhs.quality.rmse < rhs.quality.rmse - 1.0e-4) {
    return true;
  }
  if (lhs.quality.rmse > rhs.quality.rmse + 1.0e-4) {
    return false;
  }
  if (lhs.quality.overlap_ratio > rhs.quality.overlap_ratio + 1.0e-4) {
    return true;
  }
  if (lhs.quality.overlap_ratio < rhs.quality.overlap_ratio - 1.0e-4) {
    return false;
  }
  if (lhs.quality.min_eigenvalue > rhs.quality.min_eigenvalue + 1.0e-9) {
    return true;
  }
  if (lhs.quality.min_eigenvalue < rhs.quality.min_eigenvalue - 1.0e-9) {
    return false;
  }
  return lhs.quality.condition_number < rhs.quality.condition_number;
}

bool PointToPlaneRegistration::prepareLevel(const Cloud & input_cloud,
  const double voxel_size,
  const double max_corr_dist,
  const double max_plane_neighbor_dist,
  const double huber_delta,
  const int min_correspondences,
  std::unique_ptr<PreparedLevel> & level_out) const
{
  auto level = std::make_unique<PreparedLevel>();
  level->target = voxelizeCloud(input_cloud, voxel_size);
  if (!level->target || level->target->size() < 10U) {
    return false;
  }
  level->max_correspondence_distance = std::max(0.05, max_corr_dist);
  level->huber_delta = std::max(0.01, huber_delta);
  level->min_correspondences = std::max(12, min_correspondences);

  level->adaptor = std::make_unique<NanoflannCloudAdaptor>(*level->target);
  level->tree =
    std::make_unique<NanoflannTree>(3, *level->adaptor, nanoflann::KDTreeSingleIndexAdaptorParams(16));
  level->tree->buildIndex();

  const std::size_t n_pts = level->target->points.size();
  level->planes.assign(n_pts, PreparedPlane{});
  const std::size_t k = static_cast<std::size_t>(std::max(4, config_.plane_knn));
  const std::size_t min_k = static_cast<std::size_t>(std::max(3, config_.plane_knn / 2));
  const float max_neighbor_d2 = max_plane_neighbor_dist > 0.0
                                  ? static_cast<float>(max_plane_neighbor_dist * max_plane_neighbor_dist)
                                  : std::numeric_limits<float>::infinity();

  int valid_planes = 0;
#pragma omp parallel for reduction(+ : valid_planes) schedule(static)
  for (std::size_t i = 0; i < n_pts; ++i) {
    const auto & pt = level->target->points[i];
    const float query[3] = {pt.x, pt.y, pt.z};
    std::vector<std::size_t> indices(k);
    std::vector<float> dist_sq(k);
    const std::size_t found = level->tree->knnSearch(query, k, indices.data(), dist_sq.data());
    if (found < min_k) {
      continue;
    }
    if (dist_sq[found - 1U] > max_neighbor_d2) {
      continue;
    }

    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (std::size_t j = 0; j < found; ++j) {
      const auto & np = level->target->points[indices[j]];
      centroid += Eigen::Vector3d(np.x, np.y, np.z);
    }
    centroid /= static_cast<double>(found);

    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (std::size_t j = 0; j < found; ++j) {
      const auto & np = level->target->points[indices[j]];
      const Eigen::Vector3d d = Eigen::Vector3d(np.x, np.y, np.z) - centroid;
      cov.noalias() += d * d.transpose();
    }
    cov /= static_cast<double>(found);

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
    if (solver.info() != Eigen::Success) {
      continue;
    }
    const Eigen::Vector3d & vals = solver.eigenvalues();
    if (vals.z() <= 1.0e-12 || vals.x() < -1.0e-12 ||
        vals.x() / vals.z() > config_.max_plane_eigenvalue_ratio ||
        vals.y() / vals.z() < config_.min_plane_middle_eigenvalue_ratio) {
      continue;
    }

    Eigen::Vector3d normal = solver.eigenvectors().col(0).normalized();
    const Eigen::Vector3d target_v(pt.x, pt.y, pt.z);
    if (normal.dot(target_v - centroid) > 0.0) {
      normal = -normal;
    }
    PreparedPlane & plane = level->planes[i];
    plane.point = centroid;
    plane.normal = normal;
    // In tracking, reduce the influence of mixed surfaces without dropping support.
    const double ratio = vals.x() / vals.z();
    const double threshold = config_.tracking_plane_full_weight_ratio;
    if (threshold > 0.0 && ratio > threshold) {
      plane.tracking_weight = threshold / ratio;
    }
    plane.valid = true;
    ++valid_planes;
  }

  if (valid_planes < 10) {
    return false;
  }
  level_out = std::move(level);
  return true;
}

bool PointToPlaneRegistration::setTargetMap(const Cloud & global_map, const RegistrationConfig & config)
{
  config_ = config;
  config_.target_voxel_resolution = std::max(0.02, config_.target_voxel_resolution);
  config_.coarse_voxel_resolution =
    std::max(config_.target_voxel_resolution * 1.5, config_.coarse_voxel_resolution);
  config_.source_voxel_resolution = std::max(0.02, config_.source_voxel_resolution);
  config_.max_iterations = std::max(1, config_.max_iterations);
  config_.coarse_max_iterations = std::max(1, config_.coarse_max_iterations);
  config_.max_correspondence_distance = std::max(0.05, config_.max_correspondence_distance);
  config_.coarse_max_correspondence_distance =
    std::max(config_.max_correspondence_distance * 1.5, config_.coarse_max_correspondence_distance);
  config_.plane_knn = std::max(4, config_.plane_knn);
  config_.min_correspondences = std::max(12, config_.min_correspondences);
  config_.degeneracy_condition_threshold = std::max(1.0 + 1.0e-6, config_.degeneracy_condition_threshold);

  fine_level_.reset();
  coarse_level_.reset();

  const bool fine_ok = prepareLevel(global_map,
    config_.target_voxel_resolution,
    config_.max_correspondence_distance,
    config_.max_plane_neighbor_distance,
    config_.huber_delta,
    config_.min_correspondences,
    fine_level_);
  if (!fine_ok) {
    return false;
  }

  const double scale = config_.coarse_voxel_resolution / config_.target_voxel_resolution;
  const int coarse_min_corr = std::max(15,
    std::min(config_.min_correspondences,
      static_cast<int>(std::ceil(config_.min_correspondences / (scale * scale)))));
  prepareLevel(global_map,
    config_.coarse_voxel_resolution,
    config_.coarse_max_correspondence_distance,
    config_.max_plane_neighbor_distance > 0.0 ? config_.max_plane_neighbor_distance * scale : 0.0,
    config_.coarse_huber_delta,
    coarse_min_corr,
    coarse_level_);

  return ready();
}

bool PointToPlaneRegistration::ready() const noexcept
{
  return fine_level_ && fine_level_->target && !fine_level_->target->empty();
}

Cloud::ConstPtr PointToPlaneRegistration::fineTargetCloud() const
{
  return fine_level_ ? Cloud::ConstPtr(fine_level_->target) : Cloud::ConstPtr();
}

std::vector<PointToPlaneRegistration::PlaneCorrespondence> PointToPlaneRegistration::buildCorrespondences(
  const PreparedLevel & level, const Cloud & source, const Eigen::Matrix4d & T_map_source) const
{
  std::vector<PlaneCorrespondence> correspondences;
  correspondences.reserve(source.points.size());
  const Eigen::Matrix3d R = T_map_source.block<3, 3>(0, 0);
  const Eigen::Vector3d t = T_map_source.block<3, 1>(0, 3);
  const float max_d2 =
    static_cast<float>(level.max_correspondence_distance * level.max_correspondence_distance);

  for (const auto & p : source.points) {
    if (!pointIsFinite(p)) {
      continue;
    }
    const Eigen::Vector3d ps(p.x, p.y, p.z);
    const Eigen::Vector3d pt = R * ps + t;
    const float q[3] = {static_cast<float>(pt.x()), static_cast<float>(pt.y()), static_cast<float>(pt.z())};
    std::size_t idx = 0;
    float d2 = std::numeric_limits<float>::infinity();
    if (level.tree->knnSearch(q, 1U, &idx, &d2) < 1U || d2 > max_d2) {
      continue;
    }
    const auto & plane = level.planes[idx];
    if (!plane.valid) {
      continue;
    }
    const double residual = plane.normal.dot(pt - plane.point);
    if (!std::isfinite(residual)) {
      continue;
    }
    correspondences.push_back({ps, pt, plane.normal, residual, plane.tracking_weight});
  }
  return correspondences;
}

Eigen::Matrix4d PointToPlaneRegistration::solveOnce(
  const std::vector<PlaneCorrespondence> & correspondences,
  const Eigen::Matrix4d & T_map_source,
  const double huber_delta,
  const double max_correspondence_distance,
  const bool is_coarse,
  const Mode mode,
  PoseHessianAnalysis * analysis,
  bool * solved,
  PoseLinearSolveReport * report) const
{
  const Eigen::Matrix3d R_T = T_map_source.block<3, 3>(0, 0).transpose();
  Matrix6d information = Matrix6d::Zero();
  Vector6d gradient = Vector6d::Zero();
  for (const auto & c : correspondences) {
    // Translation-invariant right SE(3) perturbation in local source/body frame:
    //   p_t(xi) = R (p_s + rho + phi x p_s) + t
    //   dr/d(rho) = n^T R = n_b^T,  dr/d(phi) = (p_s x n_b)^T
    // Eliminates artificial map-origin lever arm ||t|| from Hessian conditioning and rank!
    const Eigen::Vector3d n_b = R_T * c.normal;
    Eigen::Matrix<double, 1, 6> J;
    J.block<1, 3>(0, 0) = n_b.transpose();
    J.block<1, 3>(0, 3) = c.source.cross(n_b).transpose();
    const double weight = mode == Mode::Tracking ? c.tracking_weight : 1.0;
    const double w = weight * huberWeight(c.residual, huber_delta);
    information.noalias() += w * J.transpose() * J;
    gradient.noalias() += -w * J.transpose() * c.residual;
  }
  information = 0.5 * (information + information.transpose());

  const PoseHessianAnalysis spectral =
    analyzePoseHessian(information, config_.degeneracy_condition_threshold);
  if (analysis != nullptr) {
    *analysis = spectral;
  }
  Vector6d increment = Vector6d::Zero();
  if (!solveObservablePoseSystem(spectral, gradient, &increment, report)) {
    if (solved != nullptr) {
      *solved = false;
    }
    return Eigen::Matrix4d::Identity();
  }

  const double trans_limit =
    std::max(0.05, is_coarse ? std::min(1.5, max_correspondence_distance) : max_correspondence_distance);
  const double rot_limit = degreesToRadians(is_coarse ? 18.0 : 8.0);
  const double trans_norm = increment.head<3>().norm();
  const double rot_norm = increment.tail<3>().norm();
  if (trans_norm > trans_limit) {
    increment.head<3>() *= trans_limit / trans_norm;
  }
  if (rot_norm > rot_limit) {
    increment.tail<3>() *= rot_limit / rot_norm;
  }

  if (solved != nullptr) {
    *solved = true;
  }
  return se3Exp(increment);
}

PointToPlaneRegistration::LevelRun PointToPlaneRegistration::runLevel(const PreparedLevel & level,
  const Cloud & source,
  const Eigen::Matrix4d & initial_guess,
  const int max_iterations,
  const bool is_coarse,
  const Mode mode,
  std::vector<PlaneCorrespondence> correspondences) const
{
  LevelRun run;
  run.estimate = initial_guess;
  for (int iter = 0; iter < std::max(1, max_iterations); ++iter) {
    if (correspondences.empty()) {
      correspondences = buildCorrespondences(level, source, run.estimate);
    }
    if (static_cast<int>(correspondences.size()) < level.min_correspondences) {
      break;
    }

    bool solved = false;
    const Eigen::Matrix4d delta = solveOnce(correspondences,
      run.estimate,
      level.huber_delta,
      level.max_correspondence_distance,
      is_coarse,
      mode,
      nullptr,
      &solved,
      nullptr);
    if (!solved) {
      break;
    }
    run.estimate = run.estimate * delta;
    ++run.iterations;
    const double trans = delta.block<3, 1>(0, 3).norm();
    const double rot = rotationAngleFromMatrix(delta);
    correspondences.clear();
    if (trans < 1.0e-4 && rot < degreesToRadians(0.02)) {
      break;
    }
  }

  run.correspondences = buildCorrespondences(level, source, run.estimate);
  bool final_solved = false;
  const Eigen::Matrix4d final_step = solveOnce(run.correspondences,
    run.estimate,
    level.huber_delta,
    level.max_correspondence_distance,
    is_coarse,
    mode,
    &run.hessian_analysis,
    &final_solved,
    &run.linear_solve);
  run.converged = false;
  if (final_solved) {
    constexpr double kAcceptedFinalTrans = 8.0e-3;
    const double kAcceptedFinalRot = degreesToRadians(0.15);
    run.converged = final_step.block<3, 1>(0, 3).norm() <= kAcceptedFinalTrans &&
                    rotationAngleFromMatrix(final_step) <= kAcceptedFinalRot;
  }
  return run;
}

double PointToPlaneRegistration::residualRmse(const std::vector<PlaneCorrespondence> & correspondences)
{
  if (correspondences.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  double sum_sq = 0.0;
  for (const auto & c : correspondences) {
    sum_sq += c.residual * c.residual;
  }
  return std::sqrt(sum_sq / static_cast<double>(correspondences.size()));
}

double PointToPlaneRegistration::computeOverlap(
  const Cloud & source_local, const Eigen::Matrix4d & T_map_source, const double distance) const
{
  if (!ready() || source_local.empty() || distance <= 0.0) {
    return 0.0;
  }
  const Eigen::Matrix3d R = T_map_source.block<3, 3>(0, 0);
  const Eigen::Vector3d t = T_map_source.block<3, 1>(0, 3);
  const float max_d2 = static_cast<float>(distance * distance);
  std::size_t hits = 0;
  std::size_t total = 0;
  for (const auto & p : source_local.points) {
    if (!pointIsFinite(p)) {
      continue;
    }
    ++total;
    const Eigen::Vector3d pt = R * Eigen::Vector3d(p.x, p.y, p.z) + t;
    const float q[3] = {static_cast<float>(pt.x()), static_cast<float>(pt.y()), static_cast<float>(pt.z())};
    std::size_t idx = 0;
    float d2 = std::numeric_limits<float>::infinity();
    if (fine_level_->tree->knnSearch(q, 1U, &idx, &d2) >= 1U && d2 <= max_d2) {
      ++hits;
    }
  }
  return total > 0U ? static_cast<double>(hits) / static_cast<double>(total) : 0.0;
}

ObservabilityQuality PointToPlaneRegistration::evaluateQuality(
  const std::vector<PlaneCorrespondence> & correspondences,
  const Cloud & source,
  const Eigen::Matrix4d & T_map_source,
  const PoseHessianAnalysis & analysis) const
{
  constexpr int kSectors = 36;
  std::array<int, kSectors> sectors{};
  double sum_sq = 0.0;
  for (const auto & c : correspondences) {
    sum_sq += c.residual * c.residual;
    sectors[static_cast<std::size_t>(horizontalSector(c.source, kSectors))] = 1;
  }

  ObservabilityQuality q;
  q.source_points = static_cast<int>(source.points.size());
  q.correspondences = static_cast<int>(correspondences.size());
  q.correspondence_ratio = q.source_points > 0
                             ? static_cast<double>(q.correspondences) / static_cast<double>(q.source_points)
                             : 0.0;
  q.coverage_sectors = std::accumulate(sectors.begin(), sectors.end(), 0);
  q.rmse = correspondences.empty() ? std::numeric_limits<double>::infinity()
                                   : std::sqrt(sum_sq / static_cast<double>(correspondences.size()));
  q.overlap_ratio = computeOverlap(source, T_map_source, config_.overlap_distance);

  q.residual_ok = config_.max_rmse <= 0.0 || (std::isfinite(q.rmse) && q.rmse <= config_.max_rmse);
  q.correspondences_ok = q.correspondences >= config_.min_correspondences &&
                         q.correspondence_ratio >= config_.min_correspondence_ratio &&
                         q.coverage_sectors >= config_.min_coverage_sectors;
  q.overlap_ok = q.overlap_ratio >= config_.min_overlap_ratio;

  if (analysis.valid) {
    q.min_eigenvalue = analysis.aligned_strength.minCoeff();
    q.max_eigenvalue = analysis.aligned_strength.maxCoeff();
    q.observable_rank = analysis.rank;
    q.translation_spectrum = analysis.translation_spectrum;
    q.rotation_spectrum = analysis.rotation_spectrum;
    q.translation_condition = analysis.translation_condition;
    q.rotation_condition = analysis.rotation_condition;
    q.weak_directions = analysis.weak_directions;
    if (q.min_eigenvalue > 0.0) {
      q.condition_number = q.max_eigenvalue / q.min_eigenvalue;
    }
  }
  q.observable = analysis.valid && q.observable_rank == 6;
  return q;
}

PoseMeasurementInformation PointToPlaneRegistration::buildMeasurementInformation(
  const PoseHessianAnalysis & analysis,
  const Eigen::Matrix4d & T_map_source,
  const double rmse,
  const int correspondences,
  const double information_scale) const
{
  PoseMeasurementInformation out;
  if (!analysis.valid || !std::isfinite(rmse) || rmse < 0.0 || !std::isfinite(information_scale) ||
      information_scale <= 0.0 || correspondences < config_.min_correspondences || analysis.rank <= 0) {
    out.invalid_reason = !analysis.valid && !analysis.invalid_reason.empty()
                           ? analysis.invalid_reason
                           : "insufficient correspondences or invalid Hessian";
    return out;
  }

  const double count = static_cast<double>(correspondences);
  const double dof = std::max(1.0, count - static_cast<double>(analysis.rank));
  out.residual_variance =
    std::max(config_.residual_std_floor * config_.residual_std_floor, rmse * rmse * count / dof);
  if (!std::isfinite(out.residual_variance) || out.residual_variance <= 0.0) {
    out.invalid_reason = "invalid residual variance";
    return out;
  }

  PoseSqrtInformation L_right(static_cast<Eigen::Index>(analysis.rank), 6);
  const double inv_std = std::sqrt(information_scale / out.residual_variance);
  const int first_retained = 6 - analysis.rank;
  for (int row = 0; row < analysis.rank; ++row) {
    const int eig_idx = first_retained + row;
    L_right.row(row) = inv_std * std::sqrt(analysis.eigenvalues(eig_idx)) *
                       analysis.eigenvectors.col(eig_idx).transpose() * analysis.diagonal_sqrt;
  }
  if (!L_right.allFinite()) {
    out.invalid_reason = "non-finite right sqrt information";
    return out;
  }

  if (config_.measurement_translation_std_floor > 0.0 || config_.measurement_rotation_std_floor_rad > 0.0) {
    Matrix6d C_floor = Matrix6d::Zero();
    C_floor.diagonal().head<3>().setConstant(
      config_.measurement_translation_std_floor * config_.measurement_translation_std_floor);
    C_floor.diagonal().tail<3>().setConstant(
      config_.measurement_rotation_std_floor_rad * config_.measurement_rotation_std_floor_rad);
    PoseSqrtInformation bounded_right;
    if (!applyCommonModeFloor(L_right, C_floor, &bounded_right)) {
      out.invalid_reason = "failed to apply common-mode covariance floor";
      return out;
    }
    L_right = std::move(bounded_right);
  }
  PoseSqrtInformation L_left = L_right * poseAdjoint(poseInverse(T_map_source));

  out.sqrt_information_left = std::move(L_left);
  out.sqrt_information_right = std::move(L_right);
  out.rank = analysis.rank;
  out.valid = out.sqrt_information_right.allFinite();

  if (out.valid && out.rank == 6) {
    Matrix6d info_right = out.sqrt_information_right.transpose() * out.sqrt_information_right;
    info_right = 0.5 * (info_right + info_right.transpose());
    Eigen::LDLT<Matrix6d> ldlt(info_right);
    if (ldlt.info() == Eigen::Success && (ldlt.vectorD().array() > 1.0e-12).all()) {
      Matrix6d cov = ldlt.solve(Matrix6d::Identity());
      cov = 0.5 * (cov + cov.transpose());
      if (cov.allFinite()) {
        out.covariance_local = cov;
        out.covariance_valid = true;
      }
    }
  }
  return out;
}

RegistrationResult PointToPlaneRegistration::align(const Cloud & source_local,
  const Eigen::Matrix4d & initial_T_map_source,
  const double information_scale,
  const bool force_coarse,
  const Mode mode) const
{
  const auto start = std::chrono::steady_clock::now();
  RegistrationResult result;
  result.model_validity_rmse_limit =
    config_.max_rmse > 0.0 ? std::max(2.0 * config_.max_rmse, 0.5 * config_.max_correspondence_distance)
                           : config_.max_correspondence_distance;

  if (!ready() || source_local.empty() || !initial_T_map_source.allFinite()) {
    return result;
  }

  const Cloud::Ptr fine_source = voxelizeCloud(source_local, config_.source_voxel_resolution);
  if (!fine_source || static_cast<int>(fine_source->size()) < config_.min_correspondences) {
    return result;
  }

  std::vector<PlaneCorrespondence> fine_initial;
  double initial_rmse = std::numeric_limits<double>::infinity();
  int initial_support = 0;
  bool needs_coarse = force_coarse;
  if (!force_coarse) {
    fine_initial = buildCorrespondences(*fine_level_, *fine_source, initial_T_map_source);
    initial_rmse = residualRmse(fine_initial);
    initial_support = static_cast<int>(fine_initial.size());
    const int required_support = std::max(config_.min_correspondences,
      static_cast<int>(std::ceil(
        config_.coarse_trigger_min_correspondence_ratio * static_cast<double>(fine_source->size()))));
    needs_coarse = initial_support < required_support || initial_rmse > result.model_validity_rmse_limit;
  }

  Eigen::Matrix4d fine_seed = initial_T_map_source;
  int total_iterations = 0;

  if (needs_coarse && coarse_level_) {
    const Cloud::Ptr coarse_source = voxelizeCloud(
      *fine_source, std::max(config_.source_voxel_resolution * 1.5, config_.coarse_voxel_resolution));
    if (coarse_source && static_cast<int>(coarse_source->size()) >= coarse_level_->min_correspondences) {
      result.used_coarse_level = true;
      const LevelRun coarse = runLevel(*coarse_level_,
        *coarse_source,
        initial_T_map_source,
        config_.coarse_max_iterations,
        /*is_coarse=*/true,
        Mode::Anchor,
        {});
      total_iterations += coarse.iterations;
      if (coarse.iterations > 0 && coarse.estimate.allFinite()) {
        std::vector<PlaneCorrespondence> cand_fine =
          buildCorrespondences(*fine_level_, *fine_source, coarse.estimate);
        const double cand_rmse = residualRmse(cand_fine);
        const bool enough_support = static_cast<int>(cand_fine.size()) >= config_.min_correspondences;
        const bool improves = force_coarse || static_cast<int>(cand_fine.size()) > initial_support ||
                              (std::isfinite(cand_rmse) && cand_rmse + 1.0e-9 < initial_rmse);
        if (enough_support && improves) {
          fine_seed = coarse.estimate;
          fine_initial = std::move(cand_fine);
        } else if (force_coarse) {
          fine_seed = coarse.estimate;
          fine_initial = std::move(cand_fine);
        }
      }
    }
  }

  LevelRun fine = runLevel(*fine_level_,
    *fine_source,
    fine_seed,
    config_.max_iterations,
    /*is_coarse=*/false,
    mode,
    std::move(fine_initial));
  total_iterations += fine.iterations;

  result.iterations = total_iterations;
  result.T_map_source = fine.estimate;
  result.quality =
    evaluateQuality(fine.correspondences, *fine_source, fine.estimate, fine.hessian_analysis);
  result.measurement_information = buildMeasurementInformation(fine.hessian_analysis,
    fine.estimate,
    result.quality.rmse,
    static_cast<int>(fine.correspondences.size()),
    information_scale);
  result.hessian_analysis = fine.hessian_analysis;
  result.linear_solve = fine.linear_solve;
  result.converged = fine.converged;
  result.elapsed_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  return result;
}

}  // namespace icp_relocalization::v2
