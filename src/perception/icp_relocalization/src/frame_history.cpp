#include "icp_relocalization/frame_history.hpp"

#include <algorithm>
#include <cmath>

namespace icp_relocalization::v2 {

OdometryHistory::OdometryHistory(const double max_age_sec) : max_age_sec_(std::max(0.5, max_age_sec))
{
}

void OdometryHistory::clear()
{
  samples_.clear();
}

void OdometryHistory::add(const OdomSample & sample)
{
  if (!std::isfinite(sample.stamp_sec) || !sample.T_odom_body.allFinite()) {
    return;
  }
  if (!samples_.empty() && sample.stamp_sec + 0.5 < samples_.back().stamp_sec) {
    // Clock jumped backward (e.g. bag replay).
    samples_.clear();
  }
  if (!samples_.empty() && sample.stamp_sec < samples_.back().stamp_sec) {
    return;
  }
  samples_.push_back(sample);
  const double cutoff = samples_.back().stamp_sec - max_age_sec_;
  while (samples_.size() > 2U && samples_.front().stamp_sec < cutoff) {
    samples_.pop_front();
  }
}

std::optional<Eigen::Matrix4d> OdometryHistory::poseAt(
  const double stamp_sec, const double max_extrapolation_sec) const
{
  if (samples_.empty() || !std::isfinite(stamp_sec)) {
    return std::nullopt;
  }
  if (stamp_sec <= samples_.front().stamp_sec) {
    if (samples_.front().stamp_sec - stamp_sec <= max_extrapolation_sec) {
      return samples_.front().T_odom_body;
    }
    return std::nullopt;
  }
  if (stamp_sec >= samples_.back().stamp_sec) {
    if (stamp_sec - samples_.back().stamp_sec <= max_extrapolation_sec) {
      return samples_.back().T_odom_body;
    }
    return std::nullopt;
  }

  auto it =
    std::lower_bound(samples_.begin(), samples_.end(), stamp_sec, [](const OdomSample & s, const double t) {
      return s.stamp_sec < t;
    });
  if (it == samples_.end()) {
    return std::nullopt;
  }
  if (std::abs(it->stamp_sec - stamp_sec) < 1.0e-9 || it == samples_.begin()) {
    return it->T_odom_body;
  }
  const auto prev = std::prev(it);
  const double dt = it->stamp_sec - prev->stamp_sec;
  if (dt <= 1.0e-9) {
    return it->T_odom_body;
  }
  const double alpha = (stamp_sec - prev->stamp_sec) / dt;
  return interpolateSE3(prev->T_odom_body, it->T_odom_body, alpha);
}

SyncedFrameHistory::SyncedFrameHistory(const std::size_t max_frames)
: max_frames_(std::max<std::size_t>(5U, max_frames))
{
}

void SyncedFrameHistory::clear()
{
  frames_.clear();
  recovery_min_stamp_ = -1.0;
}

void SyncedFrameHistory::beginRecoveryBoundary()
{
  recovery_min_stamp_ = frames_.empty() ? -1.0 : frames_.back().stamp_sec;
}

void SyncedFrameHistory::append(const SyncedFrame & frame)
{
  if (!frame.cloud_local || frame.cloud_local->empty() || !frame.T_odom_body.allFinite()) {
    return;
  }
  if (!frames_.empty() && frame.epoch != frames_.back().epoch) {
    frames_.clear();
    recovery_min_stamp_ = -1.0;
  }
  frames_.push_back(frame);
  while (frames_.size() > max_frames_) {
    frames_.pop_front();
  }
}

AccumulatedSource SyncedFrameHistory::accumulate(
  const SourceWindowConfig & cfg, const bool recovery_only) const
{
  AccumulatedSource out;
  out.cloud = std::make_shared<Cloud>();
  if (frames_.empty()) {
    return out;
  }

  const SyncedFrame & ref = frames_.back();
  if (recovery_only && recovery_min_stamp_ >= 0.0 && ref.stamp_sec <= recovery_min_stamp_) {
    return out;
  }

  const Eigen::Matrix4d T_ref_inv = poseInverse(ref.T_odom_body);
  const int max_n = std::max(1, cfg.max_frames);
  std::vector<const SyncedFrame *> selected;
  selected.reserve(static_cast<std::size_t>(max_n));

  for (auto it = frames_.rbegin(); it != frames_.rend(); ++it) {
    if (static_cast<int>(selected.size()) >= max_n) {
      break;
    }
    if (it->epoch != ref.epoch) {
      break;
    }
    if (recovery_only && recovery_min_stamp_ >= 0.0 && it->stamp_sec <= recovery_min_stamp_) {
      break;
    }
    const double dt = ref.stamp_sec - it->stamp_sec;
    if (cfg.max_time_sec > 0.0 && dt > cfg.max_time_sec) {
      break;
    }
    const double dtrans = (ref.T_odom_body.block<3, 1>(0, 3) - it->T_odom_body.block<3, 1>(0, 3)).norm();
    if (cfg.max_translation_m > 0.0 && dtrans > cfg.max_translation_m) {
      break;
    }
    selected.push_back(&(*it));
  }

  if (selected.empty()) {
    return out;
  }

  std::size_t total_points = 0;
  for (const auto * f : selected) {
    total_points += f->cloud_local->points.size();
  }
  out.cloud->points.reserve(total_points);

  for (const auto * f : selected) {
    if (f == &ref) {
      out.cloud->points.insert(
        out.cloud->points.end(), f->cloud_local->points.begin(), f->cloud_local->points.end());
    } else {
      const Eigen::Matrix4d T_ref_from_i = T_ref_inv * f->T_odom_body;
      const Eigen::Matrix3d R = T_ref_from_i.block<3, 3>(0, 0);
      const Eigen::Vector3d t = T_ref_from_i.block<3, 1>(0, 3);
      for (const auto & p : f->cloud_local->points) {
        if (!pointIsFinite(p)) {
          continue;
        }
        const Eigen::Vector3d q = R * Eigen::Vector3d(p.x, p.y, p.z) + t;
        out.cloud->points.emplace_back(
          static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()));
      }
    }
  }
  out.cloud->width = static_cast<uint32_t>(out.cloud->points.size());
  out.cloud->height = 1U;
  out.cloud->is_dense = true;
  out.frame_count = static_cast<int>(selected.size());
  out.span_seconds = ref.stamp_sec - selected.back()->stamp_sec;
  return out;
}

}  // namespace icp_relocalization::v2
