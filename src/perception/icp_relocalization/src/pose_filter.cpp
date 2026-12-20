#include "icp_relocalization/pose_filter.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <boost/math/distributions/chi_squared.hpp>
#include <cmath>
#include <exception>

namespace icp_relocalization::v2 {

Matrix6d OdometryNoiseConfig::covariance(
  const double dt_sec, const double delta_translation_m, const double delta_rotation_rad) const
{
  const double dt = std::max(0.0, std::isfinite(dt_sec) ? dt_sec : 0.0);
  const double dtrans = std::max(0.0, std::isfinite(delta_translation_m) ? delta_translation_m : 0.0);
  const double drot = std::max(0.0, std::isfinite(delta_rotation_rad) ? delta_rotation_rad : 0.0);

  const double trans_var = std::max(min_translation_variance,
    translation_variance_per_second * dt + translation_variance_per_meter * dtrans);
  const double rot_var = std::max(
    min_rotation_variance, rotation_variance_per_second * dt + rotation_variance_per_radian * drot);

  Matrix6d Q = Matrix6d::Zero();
  Q.diagonal().head<3>().setConstant(trans_var);
  Q.diagonal().tail<3>().setConstant(rot_var);
  return Q;
}

PoseChainFilter::PoseChainFilter(const OdometryNoiseConfig & noise) : noise_(noise)
{
}

void PoseChainFilter::configure(const OdometryNoiseConfig & noise)
{
  noise_ = noise;
}

void PoseChainFilter::reset()
{
  anchored_ = false;
  anchor_epoch_ = 0;
  last_stamp_sec_ = 0.0;
  T_map_odom_ = Eigen::Matrix4d::Identity();
  T_last_odom_body_ = Eigen::Matrix4d::Identity();
  T_last_map_body_ = Eigen::Matrix4d::Identity();
  P_last_local_ = Matrix6d::Identity() * 0.01;
}

void PoseChainFilter::anchor(const Eigen::Matrix4d & T_map_body,
  const Eigen::Matrix4d & T_odom_body,
  const Matrix6d & covariance_local,
  const double stamp_sec,
  const uint64_t epoch)
{
  T_last_map_body_ = T_map_body;
  T_last_odom_body_ = T_odom_body;
  T_map_odom_ = T_map_body * poseInverse(T_odom_body);
  Matrix6d cov = 0.5 * (covariance_local + covariance_local.transpose());
  if (!cov.allFinite()) {
    cov = Matrix6d::Identity() * 0.01;
  } else {
    Eigen::LDLT<Matrix6d> check(cov);
    if (check.info() != Eigen::Success || (check.vectorD().array() <= 1.0e-12).any()) {
      cov = Matrix6d::Identity() * 0.01;
    }
  }
  P_last_local_ = cov;
  last_stamp_sec_ = stamp_sec;
  anchor_epoch_ = epoch;
  anchored_ = true;
}

FilterPrediction PoseChainFilter::predict(const Eigen::Matrix4d & T_odom_body, const double stamp_sec) const
{
  FilterPrediction pred;
  if (!anchored_) {
    pred.T_map_body = T_odom_body;
    pred.covariance_local = Matrix6d::Identity() * 1.0;
    return pred;
  }

  const Eigen::Matrix4d delta_odom = poseInverse(T_last_odom_body_) * T_odom_body;
  pred.T_map_body = T_last_map_body_ * delta_odom;
  pred.dt_sec = std::max(0.0, stamp_sec - last_stamp_sec_);
  pred.delta_translation_m = delta_odom.block<3, 1>(0, 3).norm();
  pred.delta_rotation_rad = rotationAngleFromMatrix(delta_odom);

  const Matrix6d Ad_inv = poseAdjoint(poseInverse(delta_odom));
  const Matrix6d Q = noise_.covariance(pred.dt_sec, pred.delta_translation_m, pred.delta_rotation_rad);
  pred.covariance_local = Ad_inv * P_last_local_ * Ad_inv.transpose() + Q;
  pred.covariance_local = 0.5 * (pred.covariance_local + pred.covariance_local.transpose());
  return pred;
}

InnovationAssessment PoseChainFilter::assessInnovation(const Eigen::Matrix4d & T_pred,
  const Matrix6d & P_pred_local,
  const Eigen::Matrix4d & T_meas,
  const PoseSqrtInformation & L_right)
{
  InnovationAssessment out;
  const Eigen::Index r = L_right.rows();
  if (r <= 0 || L_right.cols() != 6 || !T_pred.allFinite() || !P_pred_local.allFinite() ||
      !T_meas.allFinite() || !L_right.allFinite()) {
    out.invalid_reason = "invalid dimensions or non-finite inputs";
    return out;
  }

  const Vector6d err = se3Log(poseInverse(T_meas) * T_pred);
  if (!err.allFinite()) {
    out.invalid_reason = "non-finite SE(3) innovation tangent";
    return out;
  }

  const Eigen::VectorXd nu = L_right * err;
  Eigen::MatrixXd S = Eigen::MatrixXd::Identity(r, r) + L_right * P_pred_local * L_right.transpose();
  S = 0.5 * (S + S.transpose());
  Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
  if (ldlt.info() != Eigen::Success || (ldlt.vectorD().array() <= 1.0e-12).any()) {
    out.invalid_reason = "innovation covariance is not positive definite";
    return out;
  }
  const Eigen::VectorXd solved = ldlt.solve(nu);
  if (!solved.allFinite()) {
    out.invalid_reason = "failed solving innovation linear system";
    return out;
  }

  out.degrees_of_freedom = static_cast<int>(r);
  out.nis = std::max(0.0, nu.dot(solved));
  try {
    const boost::math::chi_squared dist(static_cast<double>(out.degrees_of_freedom));
    out.upper_tail_probability =
      std::clamp(boost::math::cdf(boost::math::complement(dist, out.nis)), 0.0, 1.0);
  } catch (const std::exception & e) {
    out.invalid_reason = std::string("chi-square evaluation failed: ") + e.what();
    return out;
  }
  out.valid = std::isfinite(out.nis) && std::isfinite(out.upper_tail_probability);
  if (!out.valid) {
    out.invalid_reason = "non-finite NIS statistics";
  }
  return out;
}

FilterUpdateResult PoseChainFilter::update(const FilterPrediction & prediction,
  const Eigen::Matrix4d & T_meas,
  const PoseSqrtInformation & L_right,
  const Eigen::Matrix4d & T_odom_body,
  const double stamp_sec)
{
  FilterUpdateResult result;
  const Eigen::Index r = L_right.rows();
  if (!anchored_ || r <= 0 || L_right.cols() != 6 || !T_meas.allFinite() || !L_right.allFinite()) {
    return result;
  }

  const Vector6d err = se3Log(poseInverse(T_meas) * prediction.T_map_body);
  const Eigen::VectorXd nu = L_right * err;
  Eigen::MatrixXd S =
    Eigen::MatrixXd::Identity(r, r) + L_right * prediction.covariance_local * L_right.transpose();
  S = 0.5 * (S + S.transpose());
  Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
  if (ldlt.info() != Eigen::Success || (ldlt.vectorD().array() <= 1.0e-12).any()) {
    return result;
  }

  // K = P_pred * L^T * S^{-1}  (6 x r)
  const Eigen::MatrixXd K = ldlt.solve(L_right * prediction.covariance_local).transpose();
  const Vector6d delta_xi = -K * nu;
  if (!K.allFinite() || !delta_xi.allFinite()) {
    return result;
  }

  const Eigen::Matrix4d delta_T = se3Exp(delta_xi);
  const Eigen::Matrix4d T_post = prediction.T_map_body * delta_T;
  if (!T_post.allFinite()) {
    return result;
  }

  // Joseph form guarantees symmetric positive definite covariance even under partial-rank updates.
  const Matrix6d A = Matrix6d::Identity() - K * L_right;
  Matrix6d P_post = A * prediction.covariance_local * A.transpose() + K * K.transpose();
  P_post = 0.5 * (P_post + P_post.transpose());
  if (!P_post.allFinite()) {
    return result;
  }

  T_last_map_body_ = T_post;
  T_last_odom_body_ = T_odom_body;
  T_map_odom_ = T_post * poseInverse(T_odom_body);
  P_last_local_ = P_post;
  last_stamp_sec_ = stamp_sec;

  result.updated = true;
  result.T_map_odom = T_map_odom_;
  result.T_map_body = T_post;
  result.covariance_local = P_post;
  result.applied_translation_m = delta_T.block<3, 1>(0, 3).norm();
  result.applied_rotation_rad = rotationAngleFromMatrix(delta_T);
  return result;
}

void PoseChainFilter::propagateOnly(
  const FilterPrediction & prediction, const Eigen::Matrix4d & T_odom_body, const double stamp_sec)
{
  if (!anchored_) {
    return;
  }
  T_last_map_body_ = prediction.T_map_body;
  T_last_odom_body_ = T_odom_body;
  P_last_local_ = prediction.covariance_local;
  last_stamp_sec_ = stamp_sec;
}

}  // namespace icp_relocalization::v2
