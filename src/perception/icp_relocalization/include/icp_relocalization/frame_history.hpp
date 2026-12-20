#pragma once

#include "icp_relocalization/se3_math.hpp"

#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace icp_relocalization::v2 {

struct OdomSample
{
  double stamp_sec{0.0};
  Eigen::Matrix4d T_odom_body{Eigen::Matrix4d::Identity()};
  Eigen::Vector3d linear_velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
};

struct SyncedFrame
{
  uint64_t epoch{0};
  double stamp_sec{0.0};
  Eigen::Matrix4d T_odom_body{Eigen::Matrix4d::Identity()};
  Cloud::ConstPtr cloud_local;
};

struct SourceWindowConfig
{
  int min_frames{1};
  int max_frames{3};
  double max_time_sec{0.5};
  double max_translation_m{1.5};
};

struct AccumulatedSource
{
  Cloud::Ptr cloud;
  int frame_count{0};
  double span_seconds{0.0};
};

class OdometryHistory
{
public:
  explicit OdometryHistory(double max_age_sec = 5.0);

  void clear();
  bool empty() const noexcept { return samples_.empty(); }
  std::size_t size() const noexcept { return samples_.size(); }
  const OdomSample & latest() const { return samples_.back(); }

  void add(const OdomSample & sample);

  // Interpolate exact SE(3) T_odom_body at stamp_sec; allows small boundary extrapolation within
  // max_extrapolation_sec.
  std::optional<Eigen::Matrix4d> poseAt(double stamp_sec, double max_extrapolation_sec = 0.03) const;

private:
  double max_age_sec_{5.0};
  std::deque<OdomSample> samples_;
};

class SyncedFrameHistory
{
public:
  explicit SyncedFrameHistory(std::size_t max_frames = 30);

  void clear();
  void beginRecoveryBoundary();
  bool empty() const noexcept { return frames_.empty(); }
  const SyncedFrame & latest() const { return frames_.back(); }

  void append(const SyncedFrame & frame);

  AccumulatedSource accumulate(const SourceWindowConfig & cfg, bool recovery_only) const;

private:
  std::size_t max_frames_{30};
  std::deque<SyncedFrame> frames_;
  double recovery_min_stamp_{-1.0};
};

}  // namespace icp_relocalization::v2
