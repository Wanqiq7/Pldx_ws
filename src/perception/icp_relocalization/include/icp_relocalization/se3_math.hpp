#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <vector>

namespace icp_relocalization::v2 {

using PointXYZ = pcl::PointXYZ;
using Cloud = pcl::PointCloud<PointXYZ>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;
using PoseSqrtInformation = Eigen::Matrix<double, Eigen::Dynamic, 6>;

constexpr double kPi = 3.14159265358979323846;

inline double degreesToRadians(const double deg)
{
  return deg * (kPi / 180.0);
}

inline double radiansToDegrees(const double rad)
{
  return rad * (180.0 / kPi);
}

inline double normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

inline bool pointIsFinite(const PointXYZ & p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

Eigen::Matrix3d skewMatrix(const Eigen::Vector3d & v);
Eigen::Matrix3d so3Exp(const Eigen::Vector3d & phi);
Eigen::Vector3d so3Log(const Eigen::Matrix3d & R);

// Tangent order is [rho (translation 0..2), phi (rotation 3..5)].
Eigen::Matrix4d se3Exp(const Vector6d & tangent);
Vector6d se3Log(const Eigen::Matrix4d & T);

Eigen::Matrix4d poseInverse(const Eigen::Matrix4d & T);

// Adjoint matrix in [translation(0..2), rotation(3..5)] ordering:
//   Ad(T) = [ R, [t]_x R; 0, R ]
Matrix6d poseAdjoint(const Eigen::Matrix4d & T);

double yawFromRotation(const Eigen::Matrix3d & R);
double yawFromMatrix(const Eigen::Matrix4d & T);
double rotationAngleFromMatrix(const Eigen::Matrix4d & T);

Eigen::Matrix4d yawGuess(double yaw_rad, const Eigen::Vector3d & translation);
Eigen::Matrix4d poseFromXyzRpy(const std::vector<double> & xyz_rpy);

// Transform from body frame to gravity-leveled body frame (removes roll/pitch, preserves body yaw=0).
Eigen::Matrix4d levelFromBodyTransform(const Eigen::Matrix4d & T_odom_body);

Eigen::Matrix4d interpolateSE3(const Eigen::Matrix4d & T0, const Eigen::Matrix4d & T1, double alpha);

Eigen::Matrix4d projectPlanar(const Eigen::Matrix4d & T);

struct PoseDelta
{
  double translation{0.0};
  double rotation_rad{0.0};
};

PoseDelta computePoseDelta(
  const Eigen::Matrix4d & reference, const Eigen::Matrix4d & candidate, bool planar);

Cloud::Ptr voxelizeCloud(const Cloud & input, double voxel_size);
Cloud::Ptr transformCloud(const Cloud & input, const Eigen::Matrix4d & transform);
Cloud::Ptr finiteCloudCopy(const Cloud & input);

struct UndersideSlabStripResult
{
  Cloud::Ptr cloud;
  bool stripped{false};
  double cutoff_z{0.0};
  double underside_z{0.0};
  double floor_z{0.0};
  double xy_overlap{0.0};
  std::size_t stripped_points{0};
};

// Detects and removes CAD mesh underside basement slabs (a dense flat bottom sheet separated
// by a low-density valley from an overlying horizontal floor slab sharing >=40% XY footprint).
// Returns the input cloud untouched (stripped=false) on ordinary single-floor maps and real scans.
UndersideSlabStripResult stripCadUndersideSlab(const Cloud & input);

// Convert left-perturbation sqrt information (on delta * T) into right-perturbation (on T * delta).
PoseSqrtInformation leftToRightSqrtInformation(
  const Eigen::Matrix4d & T, const PoseSqrtInformation & left_sqrt_info);

}  // namespace icp_relocalization::v2
