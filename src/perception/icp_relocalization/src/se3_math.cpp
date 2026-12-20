#include "icp_relocalization/se3_math.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>

namespace icp_relocalization::v2 {

Eigen::Matrix3d skewMatrix(const Eigen::Vector3d & v)
{
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

Eigen::Matrix3d so3Exp(const Eigen::Vector3d & phi)
{
  const double theta = phi.norm();
  const Eigen::Matrix3d omega = skewMatrix(phi);
  if (theta < 1.0e-8) {
    return Eigen::Matrix3d::Identity() + omega + 0.5 * omega * omega;
  }
  const double theta2 = theta * theta;
  return Eigen::Matrix3d::Identity() + (std::sin(theta) / theta) * omega +
         ((1.0 - std::cos(theta)) / theta2) * (omega * omega);
}

Eigen::Vector3d so3Log(const Eigen::Matrix3d & R)
{
  const Eigen::AngleAxisd aa(R);
  if (!std::isfinite(aa.angle()) || !aa.axis().allFinite()) {
    return Eigen::Vector3d::Zero();
  }
  return aa.axis() * normalizeAngle(aa.angle());
}

Eigen::Matrix4d se3Exp(const Vector6d & tangent)
{
  const Eigen::Vector3d rho = tangent.head<3>();
  const Eigen::Vector3d phi = tangent.tail<3>();
  const double theta = phi.norm();
  const Eigen::Matrix3d omega = skewMatrix(phi);
  const Eigen::Matrix3d omega2 = omega * omega;

  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d J_left = Eigen::Matrix3d::Identity();
  if (theta < 1.0e-8) {
    R += omega + 0.5 * omega2;
    J_left += 0.5 * omega + (1.0 / 6.0) * omega2;
  } else {
    const double theta2 = theta * theta;
    R += (std::sin(theta) / theta) * omega + ((1.0 - std::cos(theta)) / theta2) * omega2;
    J_left +=
      ((1.0 - std::cos(theta)) / theta2) * omega + ((theta - std::sin(theta)) / (theta2 * theta)) * omega2;
  }

  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 3>(0, 0) = R;
  T.block<3, 1>(0, 3) = J_left * rho;
  return T;
}

Vector6d se3Log(const Eigen::Matrix4d & T)
{
  const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
  const Eigen::Vector3d t = T.block<3, 1>(0, 3);
  const Eigen::Vector3d phi = so3Log(R);
  const double theta = phi.norm();
  const Eigen::Matrix3d omega = skewMatrix(phi);
  const Eigen::Matrix3d omega2 = omega * omega;

  Eigen::Matrix3d J_left_inv = Eigen::Matrix3d::Identity();
  if (theta < 1.0e-6) {
    J_left_inv += -0.5 * omega + (1.0 / 12.0) * omega2;
  } else {
    const double half_theta = 0.5 * theta;
    const double cot_half = std::cos(half_theta) / std::sin(half_theta);
    const double coeff = (1.0 - half_theta * cot_half) / (theta * theta);
    J_left_inv += -0.5 * omega + coeff * omega2;
  }

  Vector6d out;
  out.head<3>() = J_left_inv * t;
  out.tail<3>() = phi;
  return out;
}

Eigen::Matrix4d poseInverse(const Eigen::Matrix4d & T)
{
  Eigen::Matrix4d inv = Eigen::Matrix4d::Identity();
  const Eigen::Matrix3d Rt = T.block<3, 3>(0, 0).transpose();
  inv.block<3, 3>(0, 0) = Rt;
  inv.block<3, 1>(0, 3) = -Rt * T.block<3, 1>(0, 3);
  return inv;
}

Matrix6d poseAdjoint(const Eigen::Matrix4d & T)
{
  const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
  const Eigen::Vector3d t = T.block<3, 1>(0, 3);
  Matrix6d Ad = Matrix6d::Zero();
  Ad.topLeftCorner<3, 3>() = R;
  Ad.topRightCorner<3, 3>() = skewMatrix(t) * R;
  Ad.bottomRightCorner<3, 3>() = R;
  return Ad;
}

double yawFromRotation(const Eigen::Matrix3d & R)
{
  return std::atan2(R(1, 0), R(0, 0));
}

double yawFromMatrix(const Eigen::Matrix4d & T)
{
  return yawFromRotation(T.block<3, 3>(0, 0));
}

double rotationAngleFromMatrix(const Eigen::Matrix4d & T)
{
  const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
  const double trace_val = std::clamp((R.trace() - 1.0) * 0.5, -1.0, 1.0);
  return std::acos(trace_val);
}

Eigen::Matrix4d yawGuess(const double yaw_rad, const Eigen::Vector3d & translation)
{
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 3>(0, 0) = Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.block<3, 1>(0, 3) = translation;
  return T;
}

Eigen::Matrix4d poseFromXyzRpy(const std::vector<double> & xyz_rpy)
{
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  if (xyz_rpy.size() != 6) {
    return T;
  }
  const Eigen::Quaterniond q = Eigen::AngleAxisd(xyz_rpy[5], Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(xyz_rpy[4], Eigen::Vector3d::UnitY()) *
                               Eigen::AngleAxisd(xyz_rpy[3], Eigen::Vector3d::UnitX());
  T.block<3, 3>(0, 0) = q.normalized().toRotationMatrix();
  T.block<3, 1>(0, 3) = Eigen::Vector3d(xyz_rpy[0], xyz_rpy[1], xyz_rpy[2]);
  return T;
}

Eigen::Matrix4d levelFromBodyTransform(const Eigen::Matrix4d & T_odom_body)
{
  const Eigen::Matrix3d R = T_odom_body.block<3, 3>(0, 0);
  const double yaw = yawFromRotation(R);
  const Eigen::Matrix3d R_yaw = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Eigen::Matrix4d T_level_body = Eigen::Matrix4d::Identity();
  T_level_body.block<3, 3>(0, 0) = R_yaw.transpose() * R;
  return T_level_body;
}

Eigen::Matrix4d interpolateSE3(const Eigen::Matrix4d & T0, const Eigen::Matrix4d & T1, double alpha)
{
  alpha = std::clamp(alpha, 0.0, 1.0);
  const Eigen::Quaterniond q0(T0.block<3, 3>(0, 0));
  const Eigen::Quaterniond q1(T1.block<3, 3>(0, 0));
  Eigen::Matrix4d out = Eigen::Matrix4d::Identity();
  out.block<3, 3>(0, 0) = q0.normalized().slerp(alpha, q1.normalized()).toRotationMatrix();
  out.block<3, 1>(0, 3) = (1.0 - alpha) * T0.block<3, 1>(0, 3) + alpha * T1.block<3, 1>(0, 3);
  return out;
}

Eigen::Matrix4d projectPlanar(const Eigen::Matrix4d & T)
{
  const double yaw = yawFromMatrix(T);
  Eigen::Matrix4d out = yawGuess(yaw, Eigen::Vector3d(T(0, 3), T(1, 3), 0.0));
  return out;
}

PoseDelta computePoseDelta(
  const Eigen::Matrix4d & reference, const Eigen::Matrix4d & candidate, const bool planar)
{
  if (planar) {
    const double dx = candidate(0, 3) - reference(0, 3);
    const double dy = candidate(1, 3) - reference(1, 3);
    const double dyaw = std::abs(normalizeAngle(yawFromMatrix(candidate) - yawFromMatrix(reference)));
    return {std::hypot(dx, dy), dyaw};
  }
  const double trans = (candidate.block<3, 1>(0, 3) - reference.block<3, 1>(0, 3)).norm();
  const Eigen::Quaterniond q0(reference.block<3, 3>(0, 0));
  const Eigen::Quaterniond q1(candidate.block<3, 3>(0, 0));
  return {trans, q0.normalized().angularDistance(q1.normalized())};
}

namespace {

struct VoxelKey
{
  int32_t x;
  int32_t y;
  int32_t z;
  bool operator==(const VoxelKey & o) const noexcept { return x == o.x && y == o.y && z == o.z; }
};

struct VoxelKeyHash
{
  std::size_t operator()(const VoxelKey & k) const noexcept
  {
    const uint64_t h1 = static_cast<uint64_t>(static_cast<uint32_t>(k.x)) * 73856093ULL;
    const uint64_t h2 = static_cast<uint64_t>(static_cast<uint32_t>(k.y)) * 19349663ULL;
    const uint64_t h3 = static_cast<uint64_t>(static_cast<uint32_t>(k.z)) * 83492791ULL;
    return static_cast<std::size_t>(h1 ^ h2 ^ h3);
  }
};

struct VoxelAccum
{
  double sx{0.0};
  double sy{0.0};
  double sz{0.0};
  uint32_t count{0};
};

}  // namespace

Cloud::Ptr voxelizeCloud(const Cloud & input, const double voxel_size)
{
  auto out = std::make_shared<Cloud>();
  if (input.empty()) {
    return out;
  }
  if (!(std::isfinite(voxel_size) && voxel_size > 1.0e-5)) {
    return finiteCloudCopy(input);
  }

  const double inv_leaf = 1.0 / voxel_size;
  std::unordered_map<VoxelKey, VoxelAccum, VoxelKeyHash> grid;
  grid.reserve(std::min<std::size_t>(input.size(), 262144U));

  for (const auto & p : input.points) {
    if (!pointIsFinite(p)) {
      continue;
    }
    const VoxelKey key{
      static_cast<int32_t>(std::floor(static_cast<double>(p.x) * inv_leaf)),
      static_cast<int32_t>(std::floor(static_cast<double>(p.y) * inv_leaf)),
      static_cast<int32_t>(std::floor(static_cast<double>(p.z) * inv_leaf)),
    };
    auto & acc = grid[key];
    acc.sx += static_cast<double>(p.x);
    acc.sy += static_cast<double>(p.y);
    acc.sz += static_cast<double>(p.z);
    acc.count += 1U;
  }

  out->points.reserve(grid.size());
  for (const auto & kv : grid) {
    const double inv_n = 1.0 / static_cast<double>(kv.second.count);
    out->points.emplace_back(static_cast<float>(kv.second.sx * inv_n),
      static_cast<float>(kv.second.sy * inv_n),
      static_cast<float>(kv.second.sz * inv_n));
  }
  out->width = static_cast<uint32_t>(out->points.size());
  out->height = 1U;
  out->is_dense = true;
  return out;
}

Cloud::Ptr transformCloud(const Cloud & input, const Eigen::Matrix4d & transform)
{
  auto out = std::make_shared<Cloud>();
  out->points.reserve(input.size());
  const Eigen::Matrix3d R = transform.block<3, 3>(0, 0);
  const Eigen::Vector3d t = transform.block<3, 1>(0, 3);
  for (const auto & p : input.points) {
    if (!pointIsFinite(p)) {
      continue;
    }
    const Eigen::Vector3d q = R * Eigen::Vector3d(p.x, p.y, p.z) + t;
    out->points.emplace_back(
      static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()));
  }
  out->width = static_cast<uint32_t>(out->points.size());
  out->height = 1U;
  out->is_dense = true;
  return out;
}

Cloud::Ptr finiteCloudCopy(const Cloud & input)
{
  auto out = std::make_shared<Cloud>();
  out->points.reserve(input.size());
  for (const auto & p : input.points) {
    if (pointIsFinite(p)) {
      out->points.push_back(p);
    }
  }
  out->width = static_cast<uint32_t>(out->points.size());
  out->height = 1U;
  out->is_dense = true;
  return out;
}

UndersideSlabStripResult stripCadUndersideSlab(const Cloud & input)
{
  UndersideSlabStripResult res;
  res.cloud = finiteCloudCopy(input);
  if (res.cloud->size() < 1000U) {
    return res;
  }

  std::vector<double> zs;
  zs.reserve(res.cloud->size());
  for (const auto & p : res.cloud->points) {
    zs.push_back(static_cast<double>(p.z));
  }
  const std::size_t q_idx = zs.size() / 1000U;
  std::nth_element(zs.begin(), zs.begin() + static_cast<std::ptrdiff_t>(q_idx), zs.end());
  const double z_base = zs[q_idx];

  constexpr double kBinWidth = 0.02;
  constexpr int kNumBins = 30;  // 0.60 m vertical window above z_base
  std::array<std::size_t, kNumBins> hist{};
  for (const double z : zs) {
    if (z < z_base) {
      continue;
    }
    const int b = static_cast<int>(std::floor((z - z_base) / kBinWidth));
    if (b >= 0 && b < kNumBins) {
      hist[static_cast<std::size_t>(b)] += 1U;
    }
  }

  const std::size_t bottom_count = hist[0] + hist[1];
  const std::size_t min_bottom = std::max<std::size_t>(500U, zs.size() / 20U);
  if (bottom_count < min_bottom) {
    return res;
  }
  const int bottom_peak_idx = (hist[1] > hist[0]) ? 1 : 0;
  const std::size_t valley_thresh = std::max<std::size_t>(1U, bottom_count / 20U);

  int valley_start = -1;
  int valley_len = 0;
  int best_valley_start = -1;
  int best_floor_idx = -1;
  for (int b = 2; b < kNumBins; ++b) {
    if (hist[static_cast<std::size_t>(b)] < valley_thresh) {
      if (valley_start < 0) {
        valley_start = b;
        valley_len = 1;
      } else {
        valley_len += 1;
      }
    } else {
      if (valley_start >= 0 && valley_len >= 3) {
        const int window_end = std::min(kNumBins, b + 3);
        int peak_idx = b;
        for (int k = b + 1; k < window_end; ++k) {
          if (hist[static_cast<std::size_t>(k)] > hist[static_cast<std::size_t>(peak_idx)]) {
            peak_idx = k;
          }
        }
        std::size_t peak_sum = hist[static_cast<std::size_t>(peak_idx)];
        if (peak_idx > 0) {
          peak_sum += hist[static_cast<std::size_t>(peak_idx - 1)];
        }
        if (peak_idx + 1 < kNumBins) {
          peak_sum += hist[static_cast<std::size_t>(peak_idx + 1)];
        }
        const double sep = static_cast<double>(peak_idx - bottom_peak_idx) * kBinWidth;
        if (peak_sum * 100U >= bottom_count * 40U && sep >= 0.10) {
          best_floor_idx = peak_idx;
          best_valley_start = valley_start;
          break;
        }
      }
      valley_start = -1;
      valley_len = 0;
    }
  }

  if (best_floor_idx < 0) {
    return res;
  }

  auto cellKey = [](const float x, const float y) -> uint64_t {
    const auto cx = static_cast<int32_t>(std::floor(static_cast<double>(x) * 2.0));
    const auto cy = static_cast<int32_t>(std::floor(static_cast<double>(y) * 2.0));
    return (static_cast<uint64_t>(static_cast<uint32_t>(cx)) << 32U) |
           static_cast<uint64_t>(static_cast<uint32_t>(cy));
  };

  const double bot_z_lo = z_base - kBinWidth;
  const double bot_z_hi = z_base + 2.0 * kBinWidth;
  const double flr_z_lo = z_base + static_cast<double>(best_floor_idx - 1) * kBinWidth;
  const double flr_z_hi = z_base + static_cast<double>(best_floor_idx + 2) * kBinWidth;

  std::unordered_set<uint64_t> bot_cells;
  std::unordered_set<uint64_t> flr_cells;
  bot_cells.reserve(8192U);
  flr_cells.reserve(8192U);
  for (const auto & p : res.cloud->points) {
    const double z = static_cast<double>(p.z);
    if (z >= bot_z_lo && z < bot_z_hi) {
      bot_cells.insert(cellKey(p.x, p.y));
    } else if (z >= flr_z_lo && z <= flr_z_hi) {
      flr_cells.insert(cellKey(p.x, p.y));
    }
  }
  if (bot_cells.empty()) {
    return res;
  }

  std::size_t overlap_cells = 0;
  for (const uint64_t key : bot_cells) {
    if (flr_cells.find(key) != flr_cells.end()) {
      overlap_cells += 1U;
    }
  }
  const double xy_overlap = static_cast<double>(overlap_cells) / static_cast<double>(bot_cells.size());
  if (xy_overlap < 0.40) {
    return res;
  }

  const double cutoff_z =
    z_base + static_cast<double>(std::max(best_valley_start + 1, best_floor_idx - 2)) * kBinWidth;
  auto filtered = std::make_shared<Cloud>();
  filtered->points.reserve(res.cloud->size());
  std::size_t stripped = 0;
  for (const auto & p : res.cloud->points) {
    if (static_cast<double>(p.z) >= cutoff_z) {
      filtered->points.push_back(p);
    } else {
      stripped += 1U;
    }
  }
  if (filtered->size() < 500U || stripped == 0U) {
    return res;
  }
  filtered->width = static_cast<uint32_t>(filtered->points.size());
  filtered->height = 1U;
  filtered->is_dense = true;

  res.cloud = std::move(filtered);
  res.stripped = true;
  res.cutoff_z = cutoff_z;
  res.underside_z = z_base + static_cast<double>(bottom_peak_idx) * kBinWidth;
  res.floor_z = z_base + static_cast<double>(best_floor_idx) * kBinWidth;
  res.xy_overlap = xy_overlap;
  res.stripped_points = stripped;
  return res;
}

PoseSqrtInformation leftToRightSqrtInformation(
  const Eigen::Matrix4d & T, const PoseSqrtInformation & left_sqrt_info)
{
  // If left perturbation is exp(xi_L) * T = T * exp(xi_R), then xi_L = Ad(T) * xi_R.
  // Therefore L_left * xi_L = (L_left * Ad(T)) * xi_R.
  return left_sqrt_info * poseAdjoint(T);
}

}  // namespace icp_relocalization::v2
