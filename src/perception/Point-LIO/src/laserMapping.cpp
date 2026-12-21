// #include <so3_math.h>
#include <cstdint>
#include <malloc.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <limits>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <thread>
#include <vector>

#include "li_initialization.h"
#include "runtime_statistics.h"
#include "sensor_time_rate_limiter.h"

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <map>
#include <optional>
#include <ros_interfaces/msg/lio_session.hpp>
#include <ros_interfaces/msg/yaw_joint_state.hpp>
#include <ros_interfaces/reset_transaction_cache.hpp>
#include <ros_interfaces/srv/inject_lio_drift.hpp>
#include <ros_interfaces/srv/reset_lio_frontend.hpp>
#include <stdexcept>
#include <tf2_ros/static_transform_broadcaster.h>

namespace point_lio {

// Pose is expressed in the world frame; twist is expressed in the body's axes.
struct RigidBodyState
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d linear{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angular{Eigen::Vector3d::Zero()};
};

struct ChassisGeometry
{
  Eigen::Vector3d pivot{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond axisRotation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d imuTranslation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond imuRotation{Eigen::Quaterniond::Identity()};
  double jointZero{0.0};
  double jointDirection{1.0};

  Eigen::Quaterniond mountRotation(double angle) const;
};

Eigen::Quaterniond rotationFromRpy(const Eigen::Vector3d & rpy);
RigidBodyState recoverChassisState(
  const ChassisGeometry & geometry, const RigidBodyState & imu, double angle, double velocity);

Eigen::Quaterniond rotationFromRpy(const Eigen::Vector3d & rpy)
{
  return Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX());
}

Eigen::Quaterniond ChassisGeometry::mountRotation(double angle) const
{
  return axisRotation * Eigen::AngleAxisd(jointDirection * angle + jointZero, Eigen::Vector3d::UnitZ());
}

RigidBodyState recoverChassisState(
  const ChassisGeometry & geometry, const RigidBodyState & imu, double angle, double velocity)
{
  const auto mount = geometry.mountRotation(angle);
  RigidBodyState chassis;
  chassis.rotation = (imu.rotation * (mount * geometry.imuRotation).conjugate()).normalized();
  const Eigen::Vector3d pivotWorld = chassis.rotation * geometry.pivot;
  const Eigen::Vector3d armWorld = (chassis.rotation * mount) * geometry.imuTranslation;
  const Eigen::Vector3d imuOmega = imu.rotation * imu.angular;
  const Eigen::Vector3d axisWorld = (chassis.rotation * geometry.axisRotation) * Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d omega = imuOmega - axisWorld * geometry.jointDirection * velocity;
  const Eigen::Vector3d speed =
    imu.rotation * imu.linear - omega.cross(pivotWorld) - imuOmega.cross(armWorld);
  chassis.position = imu.position - pivotWorld - armWorld;
  chassis.linear = chassis.rotation.conjugate() * speed;
  chassis.angular = chassis.rotation.conjugate() * omega;
  return chassis;
}

struct JointSample
{
  double angle;
  double velocity;
};

class JointBuffer
{
public:
  void add(int64_t stamp, JointSample sample);
  std::optional<JointSample> at(int64_t stamp, int64_t maxGapNs) const;
  std::optional<int64_t> newestTime() const;
  void clear();

private:
  static constexpr int64_t historyNanoseconds = 5000000000LL;
  std::map<int64_t, JointSample> samples_;
};

void JointBuffer::add(int64_t stamp, JointSample sample)
{
  if (!std::isfinite(sample.angle) || !std::isfinite(sample.velocity)) {
    return;
  }
  if (!samples_.empty() && stamp < samples_.rbegin()->first - historyNanoseconds) {
    clear();
  }
  samples_[stamp] = sample;
  const auto cutoff = samples_.rbegin()->first - historyNanoseconds;
  samples_.erase(samples_.begin(), samples_.lower_bound(cutoff));
}

std::optional<JointSample> JointBuffer::at(int64_t stamp, int64_t maxGapNs) const
{
  const auto right = samples_.lower_bound(stamp);
  if (right != samples_.end() && right->first == stamp) {
    return right->second;
  }
  if (right == samples_.begin() || right == samples_.end()) {
    return std::nullopt;
  }
  const auto left = std::prev(right);
  if (right->first - left->first > maxGapNs) {
    return std::nullopt;
  }
  const double fraction =
    static_cast<double>(stamp - left->first) / static_cast<double>(right->first - left->first);
  const double delta = std::remainder(right->second.angle - left->second.angle, 2.0 * M_PI);
  return JointSample{left->second.angle + fraction * delta,
    left->second.velocity + fraction * (right->second.velocity - left->second.velocity)};
}

std::optional<int64_t> JointBuffer::newestTime() const
{
  return samples_.empty() ? std::nullopt : std::optional<int64_t>(samples_.rbegin()->first);
}

void JointBuffer::clear()
{
  samples_.clear();
}

// Owns only the output adaptation. Call enqueue from the LIO worker with a completed message.
class ChassisOutput
{
public:
  ChassisOutput(rclcpp::Node & node, std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster);
  ~ChassisOutput();
  ChassisOutput(const ChassisOutput &) = delete;
  ChassisOutput & operator=(const ChassisOutput &) = delete;

  void enqueue(const nav_msgs::msg::Odometry & imu);
  void reset();
  bool ownsTf() const;
  Eigen::Vector3d initialArm() const;

private:
  struct Impl;
  std::shared_ptr<Impl> impl_;
};

namespace {

int64_t stampOf(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

template <typename Vector> void setVector(Vector & message, const Eigen::Vector3d & value)
{
  message.x = value.x();
  message.y = value.y();
  message.z = value.z();
}

void setRotation(geometry_msgs::msg::Quaternion & message, const Eigen::Quaterniond & value)
{
  message.x = value.x();
  message.y = value.y();
  message.z = value.z();
  message.w = value.w();
}

geometry_msgs::msg::TransformStamped transform(const builtin_interfaces::msg::Time & stamp,
  const std::string & parent,
  const std::string & child,
  const Eigen::Vector3d & position,
  const Eigen::Quaterniond & rotation)
{
  geometry_msgs::msg::TransformStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = parent;
  message.child_frame_id = child;
  setVector(message.transform.translation, position);
  setRotation(message.transform.rotation, rotation);
  return message;
}

}  // namespace

struct ChassisOutput::Impl : std::enable_shared_from_this<ChassisOutput::Impl>
{
  Impl(rclcpp::Node & node, std::shared_ptr<tf2_ros::TransformBroadcaster> tf)
  : logger(node.get_logger()), clock(node.get_clock())
  {
    enabled = node.declare_parameter("chassis.enabled", false);
    if (!enabled) {
      return;
    }
    const auto maxGapMs = node.declare_parameter<int>("chassis.max_joint_gap_ms", 20);
    if (maxGapMs <= 0 || maxGapMs > 5000) {
      throw std::invalid_argument("chassis.max_joint_gap_ms must be within (0, 5000]");
    }
    maxGapNs = maxGapMs * 1000000LL;
    rotatingStart = node.declare_parameter("chassis.rotating_start", false);
    publishTf = node.declare_parameter("chassis.publish_tf", true);
    world = node.declare_parameter<std::string>("chassis.world_frame", "camera_init");
    base = node.declare_parameter<std::string>("chassis.base_frame", "base_link");
    mount = node.declare_parameter<std::string>("chassis.mount_frame", "lidar_yaw_mount");
    body = node.declare_parameter<std::string>("chassis.body_frame", "body");
    fake = node.declare_parameter<std::string>("chassis.fake_frame", "base_link_fake");
    vision = node.declare_parameter<std::string>("chassis.vision_frame", "vision_gimbal");
    auto vectorParameter = [&](const std::string & name, const std::vector<double> & defaults) {
      const auto values = node.declare_parameter<std::vector<double>>("chassis." + name, defaults);
      if (values.size() != 3) {
        throw std::invalid_argument("chassis." + name + " must contain three values");
      }
      Eigen::Vector3d value(values[0], values[1], values[2]);
      if (!value.allFinite()) {
        throw std::invalid_argument("chassis." + name + " must be finite");
      }
      return value;
    };
    geometry.pivot = vectorParameter("pivot_xyz", {0., 0., 0.});
    geometry.axisRotation = rotationFromRpy(vectorParameter("axis_rpy", {0., 0., 0.}));
    geometry.imuTranslation = vectorParameter("mount_to_imu_xyz", {0., 0., 0.});
    geometry.imuRotation = rotationFromRpy(vectorParameter("mount_to_imu_rpy", {0., 0., 0.}));
    geometry.jointZero = node.declare_parameter("chassis.joint_zero", 0.);
    geometry.jointDirection = node.declare_parameter("chassis.joint_direction", 1.);
    if (!std::isfinite(geometry.jointZero) ||
        (geometry.jointDirection != -1. && geometry.jointDirection != 1.)) {
      throw std::invalid_argument("chassis joint zero must be finite and direction must be +/-1");
    }
    odomPublisher = node.create_publisher<nav_msgs::msg::Odometry>(
      node.declare_parameter<std::string>("chassis.odom_topic", "/chassis/odom"), 20);
    differencePublisher =
      node.create_publisher<geometry_msgs::msg::TwistStamped>("/chassis/pose_difference", 20);
    jointTopic = node.declare_parameter<std::string>("chassis.joint_topic", "/sentry/yaw_joint_state");
    if (publishTf) {
      broadcaster = std::move(tf);
      staticBroadcaster = std::make_unique<tf2_ros::StaticTransformBroadcaster>(node);
      std::vector<geometry_msgs::msg::TransformStamped> transforms{
        transform(clock->now(), mount, body, geometry.imuTranslation, geometry.imuRotation)};
      if (!vision.empty() && vision != "small_pitch") {
        transforms.push_back(transform(
          clock->now(), "small_pitch", vision, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity()));
      }
      staticBroadcaster->sendTransform(transforms);
    }
    group = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  }

  void start(rclcpp::Node & node)
  {
    if (!enabled) {
      return;
    }
    const std::weak_ptr<Impl> weak = shared_from_this();
    rclcpp::SubscriptionOptions options;
    options.callback_group = group;
    subscription = node.create_subscription<ros_interfaces::msg::YawJointState>(
      jointTopic,
      200,
      [weak](ros_interfaces::msg::YawJointState::ConstSharedPtr message) {
        if (auto self = weak.lock(); self && !self->stopped.load()) {
          self->onJoint(*message);
        }
      },
      options);
    if (publishTf && !vision.empty()) {
      visionSubscription = node.create_subscription<sensor_msgs::msg::JointState>(
        node.declare_parameter<std::string>("chassis.vision_joint_topic", "/sentry/gimbal/joint_states"),
        200,
        [weak](sensor_msgs::msg::JointState::ConstSharedPtr message) {
          if (auto self = weak.lock(); self && !self->stopped.load()) {
            self->onVision(*message);
          }
        },
        options);
    }
    timer = node.create_wall_timer(
      std::chrono::milliseconds(1),
      [weak] {
        if (auto self = weak.lock(); self && !self->stopped.load()) {
          self->drain();
        }
      },
      group);
#ifdef POINT_LIO_BUILD_CHASSIS_PROBE
    resetService = node.create_service<std_srvs::srv::Trigger>(
      "/chassis/test/reset",
      [weak](std_srvs::srv::Trigger::Request::ConstSharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (auto self = weak.lock()) {
          self->reset();
          self->synchronizeGeneration();
          response->success = true;
        }
      },
      rmw_qos_profile_services_default,
      group);
#endif
  }

  void stop()
  {
    stopped.store(true);
    if (timer) {
      timer->cancel();
    }
  }

  void reset()
  {
    std::lock_guard<std::mutex> lock(queueMutex);
    pending.clear();
    lastLioStamp.reset();
    ++generation;
  }

  void enqueue(const nav_msgs::msg::Odometry & message)
  {
    if (!enabled || stopped.load()) {
      return;
    }
    const int64_t stamp = stampOf(message.header.stamp);
    std::lock_guard<std::mutex> lock(queueMutex);
    if (lastLioStamp && stamp < *lastLioStamp - 1000000000LL) {
      pending.clear();
      ++generation;
    }
    lastLioStamp = stamp;
    if (pending.size() == maxPending) {
      pending.pop_front();
    }
    pending.push_back(message);
  }

  void synchronizeGeneration()
  {
    std::lock_guard<std::mutex> lock(queueMutex);
    synchronizeGenerationLocked();
  }

  void synchronizeGenerationLocked()
  {
    // Only the output callback group applies this boundary. An in-flight
    // publication completes first; no old history survives into the new epoch.
    if (generation != outputGeneration) {
      joints.clear();
      for (auto & axis : visionJoints) {
        axis.clear();
      }
      lastVisionStamp = 0;
      previous.reset();
      outputGeneration = generation;
    }
  }

  // The MCU sends each axis at its own sample time. MuJoCo sends one
  // JointState with all axes. Publish only a common, bracketed measurement.
  void onVision(const sensor_msgs::msg::JointState & message)
  {
    synchronizeGeneration();
    const auto stamp = stampOf(message.header.stamp);
    if (message.header.frame_id != base || stamp <= 0 || message.name.size() != message.position.size()) {
      return;
    }
    static constexpr std::array<const char *, 3> names{"yaw_joint1", "yaw_joint4", "yaw_joint5"};
    static constexpr std::array<const char *, 3> children{"yaw_link1", "yaw_link4", "small_pitch"};
    // 360_asm.urdf: yaw_base coincides with the rotating lidar mount.
    static const std::array<Eigen::Vector3d, 3> origins{Eigen::Vector3d{.05782073, 0., .059},
      Eigen::Vector3d{0., -.05, .033},
      Eigen::Vector3d{.115, .008, 0.}};
    std::array<std::optional<double>, 3> angles{};
    for (size_t j = 0; j < message.name.size(); ++j) {
      const auto it = std::find(names.begin(), names.end(), message.name[j]);
      if (it != names.end()) {
        auto & angle = angles[it - names.begin()];
        if (angle || !std::isfinite(message.position[j])) {
          return;
        }
        angle = message.position[j];
      }
    }
    int64_t common = std::numeric_limits<int64_t>::max();
    for (size_t i = 0; i < angles.size(); ++i) {
      auto & axis = visionJoints[i];
      if (angles[i] && stamp > axis.newestTime().value_or(0)) {
        axis.add(stamp, {*angles[i], 0.});
      }
      common = std::min(common, axis.newestTime().value_or(0));
    }
    if (common <= lastVisionStamp) {
      return;
    }
    std::vector<geometry_msgs::msg::TransformStamped> edges;
    for (size_t i = 0; i < angles.size(); ++i) {
      const auto joint = visionJoints[i].at(common, maxGapNs);
      if (!joint) {
        return;
      }
      const auto axis = i == 0 ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitY();
      edges.push_back(transform(rclcpp::Time(common),
        i == 0 ? mount : children[i - 1],
        children[i],
        origins[i],
        Eigen::Quaterniond(Eigen::AngleAxisd(joint->angle, axis))));
    }
    broadcaster->sendTransform(edges);
    lastVisionStamp = common;
  }

  void onJoint(const ros_interfaces::msg::YawJointState & message)
  {
    synchronizeGeneration();
    if (message.header.frame_id != base || message.child_frame_id != mount) {
      RCLCPP_ERROR_THROTTLE(logger, *clock, 5000, "YawJointState frames do not match chassis geometry");
      return;
    }
    joints.add(stampOf(message.header.stamp), {message.angle, message.velocity});
    drain();
  }

  void drain()
  {
    for (size_t count = 0; count < maxBatch && !stopped.load(); ++count) {
      nav_msgs::msg::Odometry message;
      std::optional<JointSample> joint;
      {
        std::lock_guard<std::mutex> lock(queueMutex);
        synchronizeGenerationLocked();
        if (pending.empty()) {
          return;
        }
        const auto stamp = stampOf(pending.front().header.stamp);
        joint = joints.at(stamp, maxGapNs);
        if (!joint) {
          const auto newest = joints.newestTime();
          if (newest && stamp < *newest) {
            previous.reset();
            pending.pop_front();
            continue;
          }
          return;
        }
        message = std::move(pending.front());
        pending.pop_front();
      }
      publish(message, *joint);
    }
  }

  void publish(const nav_msgs::msg::Odometry & message, JointSample joint)
  {
    if (message.header.frame_id != world || message.child_frame_id != body) {
      RCLCPP_ERROR_THROTTLE(logger, *clock, 5000, "LIO Odometry frames do not match chassis geometry");
      return;
    }
    const auto & pose = message.pose.pose;
    const auto & twist = message.twist.twist;
    RigidBodyState imu;
    imu.position = {pose.position.x, pose.position.y, pose.position.z};
    imu.rotation = {pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z};
    imu.linear = {twist.linear.x, twist.linear.y, twist.linear.z};
    imu.angular = {twist.angular.x, twist.angular.y, twist.angular.z};
    if (!imu.position.allFinite() || !imu.rotation.coeffs().allFinite() ||
        imu.rotation.squaredNorm() < 1e-12 || !imu.linear.allFinite() || !imu.angular.allFinite()) {
      RCLCPP_ERROR_THROTTLE(logger, *clock, 5000, "Invalid LIO state for chassis output");
      return;
    }
    imu.rotation.normalize();
    const auto state = recoverChassisState(geometry, imu, joint.angle, joint.velocity);
    if (!state.position.allFinite() || !state.linear.allFinite() || !state.angular.allFinite() ||
        stopped.load()) {
      return;
    }
    nav_msgs::msg::Odometry output;
    output.header = message.header;
    output.child_frame_id = base;
    setVector(output.pose.pose.position, state.position);
    setRotation(output.pose.pose.orientation, state.rotation);
    setVector(output.twist.twist.linear, state.linear);
    setVector(output.twist.twist.angular, state.angular);
    odomPublisher->publish(output);
    if (publishTf) {
      broadcaster->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{
        transform(message.header.stamp, world, base, state.position, state.rotation),
        transform(message.header.stamp, base, mount, geometry.pivot, geometry.mountRotation(joint.angle)),
        transform(message.header.stamp, base, fake, Eigen::Vector3d::Zero(), state.rotation.conjugate())});
    }
    const int64_t stamp = stampOf(message.header.stamp);
    if (previous) {
      const double dt = static_cast<double>(stamp - previous->first) * 1e-9;
      if (dt > 0. && dt < 1.) {
        geometry_msgs::msg::TwistStamped difference;
        difference.header.frame_id = world;
        difference.header.stamp = rclcpp::Time(previous->first + (stamp - previous->first) / 2);
        setVector(difference.twist.linear, (state.position - previous->second.position) / dt);
        const Eigen::AngleAxisd delta(state.rotation * previous->second.rotation.conjugate());
        setVector(difference.twist.angular, delta.axis() * delta.angle() / dt);
        differencePublisher->publish(difference);
      }
    }
    if (!previous || stamp > previous->first) {
      previous = std::make_pair(stamp, state);
    }
  }

  static constexpr size_t maxPending = 2000, maxBatch = 64;
  int64_t maxGapNs{};
  bool enabled{false}, publishTf{false}, rotatingStart{false};
  std::atomic<bool> stopped{false};
  rclcpp::Logger logger;
  rclcpp::Clock::SharedPtr clock;
  ChassisGeometry geometry;
  std::string world, base, mount, body, fake, vision, jointTopic;
  rclcpp::CallbackGroup::SharedPtr group;
  rclcpp::TimerBase::SharedPtr timer;
  rclcpp::Subscription<ros_interfaces::msg::YawJointState>::SharedPtr subscription;
#ifdef POINT_LIO_BUILD_CHASSIS_PROBE
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resetService;
#endif
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPublisher;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr differencePublisher;
  std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> staticBroadcaster;
  std::mutex queueMutex;
  std::deque<nav_msgs::msg::Odometry> pending;
  std::optional<int64_t> lastLioStamp;
  // Retained outside the bounded pending queue, so eviction cannot lose a reset.
  uint64_t generation{0};  // Protected by queueMutex; applied by the output group.
  uint64_t outputGeneration{0};
  JointBuffer joints;
  std::array<JointBuffer, 3> visionJoints;
  int64_t lastVisionStamp{0};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr visionSubscription;
  std::optional<std::pair<int64_t, RigidBodyState>> previous;
};

ChassisOutput::ChassisOutput(
  rclcpp::Node & node, std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster)
: impl_(std::make_shared<Impl>(node, std::move(broadcaster)))
{
  impl_->start(node);
}

ChassisOutput::~ChassisOutput()
{
  impl_->stop();
}

void ChassisOutput::enqueue(const nav_msgs::msg::Odometry & imu)
{
  impl_->enqueue(imu);
}

void ChassisOutput::reset()
{
  impl_->reset();
}

Eigen::Vector3d ChassisOutput::initialArm() const
{
  if (!impl_->rotatingStart)
    return Eigen::Vector3d::Zero();
  const auto & g = impl_->geometry;
  return g.imuRotation.conjugate() * g.imuTranslation;
}

bool ChassisOutput::ownsTf() const
{
  return impl_->enabled && impl_->publishTf;
}

}  // namespace point_lio

using namespace std;

#define PUBFRAME_PERIOD (20)

const float MOV_THRESHOLD = 1.5f;

string root_dir = ROOT_DIR;

bool init_map = false, flg_first_scan = true;

bool flg_reset = false, flg_exit = false;

// surf feature in map
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body_space(new PointCloudXYZI());
PointCloudXYZI::Ptr init_feats_world(new PointCloudXYZI());
// Global map for visualization
PointCloudXYZI::Ptr global_map_ptr(new PointCloudXYZI());
pcl::VoxelGrid<PointType> downSizeFilterGlobalMap;

std::deque<PointCloudXYZI::Ptr> depth_feats_world;
pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::PoseStamped msg_body_pose;

int sleep_time = 0;

auto LOGGER = rclcpp::get_logger("laserMapping");

struct FullCloudPoint
{
  PointType point;
  double stamp{0.0};
};

struct StateSnapshot
{
  double stamp{0.0};
  V3D pos{V3D::Zero()};
  M3D rot{M3D::Identity()};
  V3D vel{V3D::Zero()};
  V3D acc{V3D::Zero()};
  V3D omg{V3D::Zero()};
  M3D R_L_I{M3D::Identity()};
  V3D T_L_I{V3D::Zero()};
};

constexpr double kFullCloudMaxQueueAge = 0.20;
constexpr double kFullCloudStampEps = 1.0e-6;

bool fullCloudPointStampLess(const FullCloudPoint & a, const FullCloudPoint & b)
{
  return a.stamp < b.stamp;
}

std::deque<FullCloudPoint> full_cloud_queue;
bool has_full_cloud_anchor = false;
StateSnapshot full_cloud_anchor;
PointCloudXYZI::Ptr full_cloud_world(new PointCloudXYZI());
uint64_t full_cloud_dropped_points_this_scan = 0;
uint64_t last_full_cloud_enqueued_points = 0;
uint64_t last_full_cloud_out_of_order = 0;

void SigHandle(int sig)
{
  flg_exit = true;
  RCLCPP_WARN(LOGGER, "catch sig %d", sig);
  sig_buffer.notify_all();
}

// 读取 PCD 文件,返回点云指针
PointCloudXYZI::Ptr loadPointcloudFromPcd(const std::string & file_path)
{
  auto pcd_ptr = std::make_shared<PointCloudXYZI>();

  if (pcl::io::loadPCDFile(file_path, *pcd_ptr) == -1) {
    RCLCPP_ERROR(LOGGER, "Couldn't read pcd file %s", file_path.c_str());
    return nullptr;
  }

  RCLCPP_INFO(LOGGER, "Loaded %zu points from %s", pcd_ptr->size(), file_path.c_str());
  return pcd_ptr;
}

void pointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
  V3D p_body_lidar(pi->x, pi->y, pi->z);
  V3D p_body_imu;
  if (extrinsic_est_en) {
    if (!use_imu_as_input) {
      p_body_imu = kf_output.x_.offset_R_L_I * p_body_lidar + kf_output.x_.offset_T_L_I;
    } else {
      p_body_imu = kf_input.x_.offset_R_L_I * p_body_lidar + kf_input.x_.offset_T_L_I;
    }
  } else {
    p_body_imu = Lidar_R_wrt_IMU * p_body_lidar + Lidar_T_wrt_IMU;
  }
  po->x = p_body_imu(0);
  po->y = p_body_imu(1);
  po->z = p_body_imu(2);
  po->intensity = pi->intensity;
}

bool isFinitePoint(const PointType & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

void enqueueFullCloud(const PointCloudXYZI::Ptr & cloud, double lidar_beg_time)
{
  last_full_cloud_enqueued_points = 0;
  last_full_cloud_out_of_order = 0;
  if (!cloud) {
    return;
  }

  std::vector<FullCloudPoint> batch;
  batch.reserve(cloud->points.size());

  double prev_stamp = -std::numeric_limits<double>::infinity();
  for (const auto & point : cloud->points) {
    if (!isFinitePoint(point)) {
      continue;
    }

    FullCloudPoint full_point;
    full_point.point = point;
    full_point.stamp = lidar_beg_time + static_cast<double>(point.curvature) / 1000.0;
    if (!std::isfinite(full_point.stamp)) {
      continue;
    }

    if (full_point.stamp < prev_stamp) {
      ++last_full_cloud_out_of_order;
    }
    prev_stamp = full_point.stamp;

    batch.emplace_back(std::move(full_point));
    ++last_full_cloud_enqueued_points;
  }

  if (batch.empty()) {
    return;
  }

  // Sort batch by stamp before appending to queue
  std::stable_sort(batch.begin(), batch.end(), fullCloudPointStampLess);

  // Append sorted batch to queue
  for (auto & fp : batch) {
    full_cloud_queue.push_back(std::move(fp));
  }

  // Ensure full queue is globally sorted (handles residual future points from
  // prior scans interleaved with current-scan points)
  std::stable_sort(full_cloud_queue.begin(), full_cloud_queue.end(), fullCloudPointStampLess);
}

StateSnapshot makeStateSnapshot(double stamp)
{
  StateSnapshot snapshot;
  snapshot.stamp = stamp;

  if (!use_imu_as_input) {
    snapshot.pos = kf_output.x_.pos;
    snapshot.rot = kf_output.x_.rot;
    snapshot.vel = kf_output.x_.vel;
    snapshot.acc = kf_output.x_.rot * kf_output.x_.acc + kf_output.x_.gravity;
    snapshot.omg = kf_output.x_.omg;
    if (extrinsic_est_en) {
      snapshot.R_L_I = kf_output.x_.offset_R_L_I;
      snapshot.T_L_I = kf_output.x_.offset_T_L_I;
    } else {
      snapshot.R_L_I = Lidar_R_wrt_IMU;
      snapshot.T_L_I = Lidar_T_wrt_IMU;
    }
  } else {
    snapshot.pos = kf_input.x_.pos;
    snapshot.rot = kf_input.x_.rot;
    snapshot.vel = kf_input.x_.vel;
    snapshot.acc = kf_input.x_.rot * (input_in.acc - kf_input.x_.ba) + kf_input.x_.gravity;
    snapshot.omg = input_in.gyro - kf_input.x_.bg;
    if (extrinsic_est_en) {
      snapshot.R_L_I = kf_input.x_.offset_R_L_I;
      snapshot.T_L_I = kf_input.x_.offset_T_L_I;
    } else {
      snapshot.R_L_I = Lidar_R_wrt_IMU;
      snapshot.T_L_I = Lidar_T_wrt_IMU;
    }
  }

  return snapshot;
}

PointType transformFullPointForward(const StateSnapshot & anchor, const FullCloudPoint & full_point)
{
  const double dt = full_point.stamp - anchor.stamp;
  const M3D R_pred = anchor.rot * Exp(anchor.omg, dt);
  const V3D p_pred = anchor.pos + anchor.vel * dt + 0.5 * anchor.acc * dt * dt;

  const V3D p_lidar(full_point.point.x, full_point.point.y, full_point.point.z);
  const V3D p_imu = anchor.R_L_I * p_lidar + anchor.T_L_I;
  const V3D p_world = R_pred * p_imu + p_pred;

  PointType output = full_point.point;
  output.x = p_world.x();
  output.y = p_world.y();
  output.z = p_world.z();
  return output;
}

void processFullCloudSegmentWithSnapshot(const StateSnapshot & current_snapshot)
{
  if (!std::isfinite(current_snapshot.stamp)) {
    return;
  }

  if (!has_full_cloud_anchor) {
    full_cloud_anchor = current_snapshot;
    has_full_cloud_anchor = true;
    return;
  }

  if (current_snapshot.stamp <= full_cloud_anchor.stamp + kFullCloudStampEps) {
    full_cloud_anchor = current_snapshot;
    return;
  }

  size_t dropped_old_points = 0;

  while (!full_cloud_queue.empty() &&
         current_snapshot.stamp - full_cloud_queue.front().stamp > kFullCloudMaxQueueAge) {
    full_cloud_queue.pop_front();
    ++dropped_old_points;
  }

  while (!full_cloud_queue.empty()) {
    const FullCloudPoint & full_point = full_cloud_queue.front();
    if (full_point.stamp + kFullCloudStampEps < full_cloud_anchor.stamp) {
      full_cloud_queue.pop_front();
      ++dropped_old_points;
      continue;
    }
    if (full_point.stamp > current_snapshot.stamp + kFullCloudStampEps) {
      break;
    }

    const PointType point_world = transformFullPointForward(full_cloud_anchor, full_point);
    if (isFinitePoint(point_world)) {
      full_cloud_world->push_back(point_world);
    }
    full_cloud_queue.pop_front();
  }

  full_cloud_dropped_points_this_scan += dropped_old_points;
  full_cloud_anchor = current_snapshot;
}

void publishAccumulatedFullCloudWorld(
  const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub, double stamp)
{
  if (!pub || !full_cloud_world || full_cloud_world->empty()) {
    return;
  }

  full_cloud_world->width = static_cast<uint32_t>(full_cloud_world->size());
  full_cloud_world->height = 1;
  full_cloud_world->is_dense = false;

  auto cloud_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(*full_cloud_world, *cloud_msg);
  cloud_msg->header.stamp = get_ros_time(stamp);
  cloud_msg->header.frame_id = "camera_init";
  pub->publish(std::move(cloud_msg));

  if (point_lio::RuntimeStatistics::instance().enabled() && print_cloud_input_fps) {
    RCLCPP_INFO(LOGGER,
      "[Point-LIO][FullCloud] enqueued=%llu published=%zu queue_remaining=%zu "
      "dropped_old=%llu out_of_order=%llu",
      static_cast<unsigned long long>(last_full_cloud_enqueued_points),
      full_cloud_world->size(),
      full_cloud_queue.size(),
      static_cast<unsigned long long>(full_cloud_dropped_points_this_scan),
      static_cast<unsigned long long>(last_full_cloud_out_of_order));
  }

  full_cloud_world->clear();
  full_cloud_dropped_points_this_scan = 0;
}

void MapIncremental()
{
  PointVector points_to_add;
  int cur_pts = feats_down_world->size();
  points_to_add.reserve(cur_pts);

  for (size_t i = 0; i < cur_pts; ++i) {
    /* decide if need add to map */
    PointType & point_world = feats_down_world->points[i];
    if (!Nearest_Points[i].empty()) {
      const PointVector & points_near = Nearest_Points[i];

      Eigen::Vector3f center =
        ((point_world.getVector3fMap() / filter_size_map_min).array().floor() + 0.5) * filter_size_map_min;
      bool need_add = true;
      for (int readd_i = 0; readd_i < points_near.size(); readd_i++) {
        Eigen::Vector3f dis_2_center = points_near[readd_i].getVector3fMap() - center;
        if (fabs(dis_2_center.x()) < 0.5 * filter_size_map_min &&
            fabs(dis_2_center.y()) < 0.5 * filter_size_map_min &&
            fabs(dis_2_center.z()) < 0.5 * filter_size_map_min) {
          need_add = false;
          break;
        }
      }
      if (need_add) {
        points_to_add.emplace_back(point_world);
      }
    } else {
      points_to_add.emplace_back(point_world);
    }
  }
  ivox_->AddPoints(points_to_add);

  if (pcd_save_en && !points_to_add.empty()) {
    global_map_ptr->points.insert(global_map_ptr->points.end(), points_to_add.begin(), points_to_add.end());
    global_map_ptr->width = static_cast<uint32_t>(global_map_ptr->points.size());
    global_map_ptr->height = 1;
    global_map_ptr->is_dense = true;
  }
}

void publish_init_map(
  const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFullRes)
{
  int size_init_map = init_feats_world->size();

  sensor_msgs::msg::PointCloud2 laserCloudmsg;

  pcl::toROSMsg(*init_feats_world, laserCloudmsg);

  laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
  laserCloudmsg.header.frame_id = "camera_init";
  pubLaserCloudFullRes->publish(laserCloudmsg);
}

void publish_accumulated_map(
  const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudMap)
{
  if (!pcd_save_en || accumulated_map_publish_hz <= 0.0 || !global_map_ptr || global_map_ptr->empty()) {
    return;
  }

  static double last_publish_time = -std::numeric_limits<double>::infinity();
  const double publish_period = 1.0 / accumulated_map_publish_hz;
  if (lidar_end_time - last_publish_time < publish_period) {
    return;
  }
  last_publish_time = lidar_end_time;

  sensor_msgs::msg::PointCloud2 map_msg;
  pcl::toROSMsg(*global_map_ptr, map_msg);
  map_msg.header.stamp = get_ros_time(lidar_end_time);
  map_msg.header.frame_id = "camera_init";
  pubLaserCloudMap->publish(map_msg);
}

PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());

point_lio::StateLogRecord makeStateLogRecord()
{
  point_lio::StateLogRecord record;
  record.relative_time = Measures.lidar_beg_time - first_lidar_time;
  record.use_imu_as_input = use_imu_as_input;

  const auto copy_vector = [](const auto & source, std::array<double, 3> & destination) {
    destination = {source(0), source(1), source(2)};
  };

  if (use_imu_as_input) {
    copy_vector(SO3ToEuler(kf_input.x_.rot), record.euler);
    copy_vector(kf_input.x_.pos, record.pos);
    copy_vector(kf_input.x_.vel, record.vel);
    copy_vector(kf_input.x_.gravity, record.gravity);
    copy_vector(kf_input.x_.bg, record.bg);
    copy_vector(kf_input.x_.ba, record.ba);
  } else {
    copy_vector(SO3ToEuler(kf_output.x_.rot), record.euler);
    copy_vector(kf_output.x_.pos, record.pos);
    copy_vector(kf_output.x_.vel, record.vel);
    copy_vector(kf_output.x_.omg, record.omega);
    copy_vector(kf_output.x_.acc, record.acc);
    copy_vector(kf_output.x_.gravity, record.gravity);
    copy_vector(kf_output.x_.bg, record.bg);
    copy_vector(kf_output.x_.ba, record.ba);
  }
  record.point_count = feats_undistort ? feats_undistort->size() : 0;
  return record;
}

void publish_frame_world(
  const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFullRes)
{
  if (scan_pub_en) {
    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*feats_down_world, laserCloudmsg);

    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = "camera_init";
    pubLaserCloudFullRes->publish(laserCloudmsg);

    //--------------------------save map-----------------------------------
    // 1. make sure you have enough memories
    // 2. noted that pcd save will influence the real-time performances
    if (pcd_save_en) {
      *pcl_wait_save += *feats_down_world;

      static int scan_wait_num = 0;
      scan_wait_num++;
      if (!pcl_wait_save->empty() && pcd_save_interval > 0 && scan_wait_num >= pcd_save_interval) {
        pcd_index++;
        string all_points_dir(
          string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
        pcl::PCDWriter pcd_writer;
        std::cout << "current scan saved to /PCD/" << all_points_dir << '\n';
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
        pcl_wait_save->clear();
        scan_wait_num = 0;
      }
    }
  }
}

void publish_frame_body(
  const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFull_body)
{
  int size = feats_undistort->points.size();
  PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

  for (int i = 0; i < size; i++) {
    pointBodyLidarToIMU(&feats_undistort->points[i], &laserCloudIMUBody->points[i]);
  }

  sensor_msgs::msg::PointCloud2 laserCloudmsg;
  pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
  laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
  laserCloudmsg.header.frame_id = "body";
  pubLaserCloudFull_body->publish(laserCloudmsg);
}

template <typename T> void set_posestamp(T & out)
{
  // Static variable, initialized to true, only effective on the first call
  static bool is_first_kf = true;

  auto set_output_from_kf = [&](const auto & kf) {
    out.position.x = kf.x_.pos(0);
    out.position.y = kf.x_.pos(1);
    out.position.z = kf.x_.pos(2);
    Eigen::Quaterniond q(kf.x_.rot);
    out.orientation.x = q.coeffs()[0];
    out.orientation.y = q.coeffs()[1];
    out.orientation.z = q.coeffs()[2];
    out.orientation.w = q.coeffs()[3];
  };

  if (!use_imu_as_input) {
    if (enable_prior_pcd && is_first_kf) {
      // Execute only on the first call
      kf_output.x_.pos(0) = init_pose[0];
      kf_output.x_.pos(1) = init_pose[1];
      kf_output.x_.pos(2) = init_pose[2];
      set_output_from_kf(kf_output);
      is_first_kf = false;  // Set is_first_kf to false after the first call
    } else {
      set_output_from_kf(kf_output);
    }
  } else {
    set_output_from_kf(kf_input);
  }
}

// 发布里程计话题
void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr & pubOdomAftMapped,
  std::shared_ptr<tf2_ros::TransformBroadcaster> & tf_br,
  point_lio::ChassisOutput & chassisOutput,
  point_lio::SensorTimeRateLimiter & odom_rate_limiter)
{
  const double odom_sensor_time = publish_odometry_without_downsample ? time_current : lidar_end_time;
  if (!odom_rate_limiter.should_publish(odom_sensor_time, orig_odom_freq)) {
    return;
  }

  // // -------------------- Odom / Yaw 调试统计 --------------------
  // static bool yaw_initialized = false;
  // static double last_yaw = 0.0;
  // static auto same_yaw_start_time = current_time;
  // static auto last_yaw_change_time = current_time;
  // static auto stats_window_start_time = current_time;
  // static size_t odom_pub_count_in_window = 0;
  // static size_t yaw_update_count_in_window = 0;

  constexpr double kYawDiffEps = 1e-4;  // rad，小于该阈值认为 yaw 未变化

  auto normalize_angle = [](double a) {
    while (a > M_PI) {
      a -= 2.0 * M_PI;
    }
    while (a < -M_PI) {
      a += 2.0 * M_PI;
    }
    return a;
  };
  odomAftMapped.header.frame_id = "camera_init";
  odomAftMapped.child_frame_id = "body";
  odomAftMapped.header.stamp = get_ros_time(odom_sensor_time);
  set_posestamp(odomAftMapped.pose.pose);

  // odom_pub_count_in_window++;
  // if (!yaw_initialized) {
  //   yaw_initialized = true;
  //   last_yaw = yaw_pose;
  //   same_yaw_start_time = current_time;
  //   last_yaw_change_time = current_time;
  // } else {
  //   const double yaw_diff = normalize_angle(yaw_pose - last_yaw);
  //   if (std::fabs(yaw_diff) <= kYawDiffEps) {
  //     // yaw 保持不变，持续时间统计由周期日志打印
  //   } else {
  //     // yaw 发生更新：打印上一段“yaw 不变”的持续时长
  //     const double same_yaw_duration =
  //       std::chrono::duration<double>(current_time - same_yaw_start_time).count();
  //     RCLCPP_INFO(
  //       LOGGER,
  //       "[ODOM DEBUG] Yaw unchanged duration: %.3f s, then updated by %.6f rad",
  //       same_yaw_duration,
  //       std::fabs(yaw_diff));

  //     yaw_update_count_in_window++;
  //     last_yaw_change_time = current_time;
  //     same_yaw_start_time = current_time;
  //     last_yaw = yaw_pose;
  //   }
  // }

  // const double window_dt =
  //   std::chrono::duration<double>(current_time - stats_window_start_time).count();
  // if (window_dt >= 1.0) {
  //   const double odom_pub_hz = static_cast<double>(odom_pub_count_in_window) / window_dt;
  //   const double yaw_update_hz = static_cast<double>(yaw_update_count_in_window) / window_dt;
  //   const double yaw_same_duration_now =
  //     std::chrono::duration<double>(current_time - same_yaw_start_time).count();
  //   const double since_last_yaw_update =
  //     std::chrono::duration<double>(current_time - last_yaw_change_time).count();

  //   RCLCPP_INFO(
  //     LOGGER,
  //     "[ODOM DEBUG] odom_pub: %.2f Hz | yaw_update: %.2f Hz | yaw_same_now: %.3f s | "
  //     "since_last_yaw_update: %.3f s | yaw: %.6f rad",
  //     odom_pub_hz,
  //     yaw_update_hz,
  //     yaw_same_duration_now,
  //     since_last_yaw_update,
  //     yaw_pose);

  //   stats_window_start_time = current_time;
  //   odom_pub_count_in_window = 0;
  //   yaw_update_count_in_window = 0;
  // }

  auto set_twist_linear_from_kf = [&](const auto & kf) {
    Eigen::Vector3d vel_world = kf.x_.vel;
    Eigen::Quaterniond q(kf.x_.rot);
    Eigen::Vector3d vel_body = q.inverse() * vel_world;

    odomAftMapped.twist.twist.linear.x = vel_body(0);
    odomAftMapped.twist.twist.linear.y = vel_body(1);
    odomAftMapped.twist.twist.linear.z = vel_body(2);
  };

  if (!use_imu_as_input) {
    set_twist_linear_from_kf(kf_output);
    odomAftMapped.twist.twist.angular.x = kf_output.x_.omg(0);
    odomAftMapped.twist.twist.angular.y = kf_output.x_.omg(1);
    odomAftMapped.twist.twist.angular.z = kf_output.x_.omg(2);
  } else {
    set_twist_linear_from_kf(kf_input);
    const V3D omega = input_in.gyro - kf_input.x_.bg;
    odomAftMapped.twist.twist.angular.x = omega(0);
    odomAftMapped.twist.twist.angular.y = omega(1);
    odomAftMapped.twist.twist.angular.z = omega(2);
  }

  pubOdomAftMapped->publish(odomAftMapped);
  chassisOutput.enqueue(odomAftMapped);
  const double publish_time =
    std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  point_lio::RuntimeStatistics::instance().recordOdomPublish(odom_sensor_time, publish_time);

  if (tf_send_en && !chassisOutput.ownsTf()) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "camera_init";
    transform.child_frame_id = "body";
    transform.transform.translation.x = odomAftMapped.pose.pose.position.x;
    transform.transform.translation.y = odomAftMapped.pose.pose.position.y;
    transform.transform.translation.z = odomAftMapped.pose.pose.position.z;
    transform.transform.rotation.w = odomAftMapped.pose.pose.orientation.w;
    transform.transform.rotation.x = odomAftMapped.pose.pose.orientation.x;
    transform.transform.rotation.y = odomAftMapped.pose.pose.orientation.y;
    transform.transform.rotation.z = odomAftMapped.pose.pose.orientation.z;
    transform.header.stamp = odomAftMapped.header.stamp;
    tf_br->sendTransform(transform);
  }
}

void publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
  set_posestamp(msg_body_pose.pose);
  // msg_body_pose.header.stamp = ros::Time::now();
  msg_body_pose.header.stamp = get_ros_time(lidar_end_time);
  msg_body_pose.header.frame_id = "camera_init";
  static int jjj = 0;
  jjj++;
  // if (jjj % 2 == 0) // if path is too large, the rvis will crash
  {
    path.poses.emplace_back(msg_body_pose);
    pubPath->publish(path);
  }
}

namespace point_lio {

class LaserMappingNode : public rclcpp::Node
{
public:
  explicit LaserMappingNode(const rclcpp::NodeOptions & options) : rclcpp::Node("laserMapping", options)
  {
    initialize();
    startWorker();
  }

  ~LaserMappingNode() override
  {
    stopWorker();
    chassisOutput_.reset();
    if (!pcl_wait_save->empty() && pcd_save_en) {
      string file_name = string("scans.pcd");
      string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
      pcl::PCDWriter pcd_writer;
      pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }
    RuntimeStatistics::instance().shutdown();
  }

private:
  void initialize()
  {
    icp_client_ = create_client<std_srvs::srv::Trigger>("/gicp_recall");

    readParameters(*this);
    if (blind_center_enable && blind_center.size() == 3U) {
      p_pre->setBlindCenter(blind_center[0], blind_center[1], blind_center[2]);
      RCLCPP_INFO(get_logger(),
        "[Point-LIO] Blind center enabled: [%.3f, %.3f, %.3f]",
        blind_center[0],
        blind_center[1],
        blind_center[2]);
    } else {
      if (blind_center_enable) {
        RCLCPP_WARN(get_logger(),
          "[Point-LIO] Invalid blind_center size (%zu), fallback to LiDAR origin.",
          blind_center.size());
      }
      p_pre->setBlindCenter(0.0, 0.0, 0.0);
      RCLCPP_INFO(get_logger(), "[Point-LIO] Blind center disabled, using LiDAR origin.");
    }
    std::cout << "lidar_type: " << lidar_type << '\n';
    ivox_ = std::make_shared<IVoxType>(ivox_options_);

    path.header.stamp = get_ros_time(lidar_end_time);
    path.header.frame_id = "camera_init";

    memset(point_selected_surf, true, sizeof(point_selected_surf));
    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);

    Lidar_T_wrt_IMU << VEC_FROM_ARRAY(extrinT);
    Lidar_R_wrt_IMU << MAT_FROM_ARRAY(extrinR);

    if (extrinsic_est_en) {
      if (!use_imu_as_input) {
        kf_output.x_.offset_R_L_I = Lidar_R_wrt_IMU;
        kf_output.x_.offset_T_L_I = Lidar_T_wrt_IMU;
      } else {
        kf_input.x_.offset_R_L_I = Lidar_R_wrt_IMU;
        kf_input.x_.offset_T_L_I = Lidar_T_wrt_IMU;
      }
    }

    p_imu->lidar_type = p_pre->lidar_type = lidar_type;
    p_imu->imu_en = imu_en;

    kf_input.init_dyn_share_modified_2h(get_f_input, df_dx_input, h_model_input);
    kf_output.init_dyn_share_modified_3h(get_f_output, df_dx_output, h_model_output, h_model_IMU_output);
    reset_cov(P_init_);
    kf_input.change_P(P_init_);
    reset_cov_output(P_init_output_);
    kf_output.change_P(P_init_output_);
    Q_input_ = process_noise_cov_input();
    Q_output_ = process_noise_cov_output();

    double statistics_print_period =
      cloud_input_fps_print_period > 0.05 ? cloud_input_fps_print_period : 1.0;
    if (debug_pose_update_detail &&
        (!print_cloud_input_fps || debug_pose_update_detail_period < statistics_print_period)) {
      statistics_print_period = debug_pose_update_detail_period;
    }
    const std::filesystem::path log_dir =
      resolveLogDirectory(runtime_log_path, std::filesystem::path(root_dir));
    if (!RuntimeStatistics::instance().initialize(runtime_pos_log,
          log_dir,
          print_cloud_input_fps,
          debug_pose_update_detail,
          statistics_print_period)) {
      RCLCPP_ERROR(get_logger(),
        "[Point-LIO] Failed to initialize runtime statistics under %s. Runtime logging disabled.",
        log_dir.c_str());
      runtime_pos_log = false;
    }

    if (runtime_pos_log && print_cloud_input_fps) {
      RCLCPP_INFO(get_logger(),
        "[Point-LIO] runtime rate print enabled, period: %.2f s, lidar topic: %s",
        cloud_input_fps_print_period > 0.0 ? cloud_input_fps_print_period : 1.0,
        lid_topic.c_str());
    }

    if (p_pre->lidar_type == AVIA) {
      sub_pcl_livox_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        lid_topic, rclcpp::SensorDataQoS(), [](livox_ros_driver2::msg::CustomMsg::UniquePtr msg) {
          RuntimeStatistics::instance().recordRate(RuntimeRateEvent::CloudInput);
          livox_pcl_cbk(std::move(msg));
        });
    } else {
      sub_pcl_pc_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        lid_topic, rclcpp::SensorDataQoS(), [](sensor_msgs::msg::PointCloud2::UniquePtr msg) {
          RuntimeStatistics::instance().recordRate(RuntimeRateEvent::CloudInput);
          standard_pcl_cbk(std::move(msg));
        });
    }
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS(), imu_cbk);
    pub_laser_cloud_full_res_ = create_publisher<sensor_msgs::msg::PointCloud2>("cloud_registered", 20);
    full_cloud_hz_ = declare_parameter("publish.full_cloud_hz", 0.);
    pub_laser_cloud_full_world_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/cloud_registered_full", rclcpp::SensorDataQoS().keep_last(1));
    pub_laser_cloud_full_res_body_ =
      create_publisher<sensor_msgs::msg::PointCloud2>("cloud_registered_body", 20);
    pub_laser_cloud_map_ = create_publisher<sensor_msgs::msg::PointCloud2>("Laser_map", 20);
    pub_odom_aft_mapped_ = create_publisher<nav_msgs::msg::Odometry>("aft_mapped_to_init", 20);
    pub_path_ = create_publisher<nav_msgs::msg::Path>("path", 20);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
    chassisOutput_ = std::make_unique<ChassisOutput>(*this, tf_broadcaster_);

    reset_service_name_ = declare_parameter<std::string>("reset.service_name", "/point_lio/reset");
    session_topic_name_ = declare_parameter<std::string>("reset.session_topic", "/point_lio/session");
    online_reset_imu_init_count_ = declare_parameter<int>("reset.online_imu_init_count", 30);
    if (online_reset_imu_init_count_ < 1) {
      online_reset_imu_init_count_ = 30;
    }
    allow_drift_injection_ = declare_parameter<bool>("debug.allow_drift_injection", false);
    inject_drift_service_name_ =
      declare_parameter<std::string>("debug.inject_drift_service", "/point_lio/inject_drift");

    service_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    pub_session_ = create_publisher<ros_interfaces::msg::LioSession>(
      session_topic_name_, rclcpp::QoS(1).reliable().transient_local());
    reset_srv_ = create_service<ros_interfaces::srv::ResetLioFrontend>(reset_service_name_,
      std::bind(&LaserMappingNode::handleResetRequest, this, std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS(),
      service_cb_group_);
    if (allow_drift_injection_) {
      inject_drift_srv_ = create_service<ros_interfaces::srv::InjectLioDrift>(inject_drift_service_name_,
        std::bind(
          &LaserMappingNode::handleInjectDriftRequest, this, std::placeholders::_1, std::placeholders::_2),
        rclcpp::ServicesQoS(),
        service_cb_group_);
      RCLCPP_WARN(get_logger(),
        "[Point-LIO] Diagnostic drift injection service ENABLED on %s",
        inject_drift_service_name_.c_str());
    }
    publishSession("startup", 0.0);
  }

  void startWorker()
  {
    running_.store(true);
    worker_thread_ = std::thread(&LaserMappingNode::processingLoop, this);
  }

  void stopWorker()
  {
    running_.store(false);
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      control_cv_.notify_all();
    }
    sig_buffer.notify_all();
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }
  }

  void publishSession(const std::string & reason, double boundary_stamp_sec)
  {
    if (!pub_session_) {
      return;
    }
    ros_interfaces::msg::LioSession msg;
    msg.instance_id = reset_cache_.frontendInstanceId();
    msg.epoch = current_epoch_.load();
    msg.reset_generation = reset_cache_.resetGeneration();
    msg.boundary_stamp = get_ros_time(std::max(0.0, boundary_stamp_sec));
    msg.reason = reason;
    pub_session_->publish(msg);
  }

  void handleResetRequest(const std::shared_ptr<ros_interfaces::srv::ResetLioFrontend::Request> request,
    std::shared_ptr<ros_interfaces::srv::ResetLioFrontend::Response> response)
  {
    const auto begin_result = reset_cache_.begin(*request, current_epoch_.load(), response.get());
    if (begin_result == ros_interfaces::ResetTransactionCache::BeginResult::Responded) {
      return;
    }

    std::shared_ptr<PendingReset> pending = std::make_shared<PendingReset>();
    pending->target_epoch = request->target_epoch;
    pending->reason = request->reason.empty() ? "backend_requested_reset" : request->reason;
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      pending_reset_ = pending;
    }
    sig_buffer.notify_all();

    {
      std::unique_lock<std::mutex> lock(control_mutex_);
      control_cv_.wait_for(lock, std::chrono::seconds(3), [&] {
        return pending->done || !running_.load();
      });
    }

    ros_interfaces::srv::ResetLioFrontend::Response terminal;
    if (pending->done && pending->succeeded) {
      terminal.outcome = ros_interfaces::srv::ResetLioFrontend::Response::COMPLETED;
      terminal.message = "Point-LIO online reset completed";
      terminal.current_epoch = current_epoch_.load();
      terminal.boundary_stamp = get_ros_time(std::max(0.0, pending->boundary_stamp));
      reset_cache_.finish(*request, std::move(terminal), response.get());
      publishSession(pending->reason, pending->boundary_stamp);
    } else {
      terminal.outcome = ros_interfaces::srv::ResetLioFrontend::Response::INDETERMINATE;
      terminal.message = "Point-LIO reset timed out or node stopped before completion";
      terminal.current_epoch = current_epoch_.load();
      terminal.boundary_stamp = get_ros_time(std::max(0.0, pending->boundary_stamp));
      reset_cache_.finish(*request, std::move(terminal), response.get());
    }
  }

  void handleInjectDriftRequest(const std::shared_ptr<ros_interfaces::srv::InjectLioDrift::Request> request,
    std::shared_ptr<ros_interfaces::srv::InjectLioDrift::Response> response)
  {
    if (!allow_drift_injection_) {
      response->success = false;
      response->message = "Drift injection disabled";
      return;
    }
    auto pending = std::make_shared<PendingDrift>();
    pending->dx = request->dx;
    pending->dy = request->dy;
    pending->dz = request->dz;
    pending->dyaw = request->dyaw;
    pending->corrupt_map = request->corrupt_map;
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      pending_drift_ = pending;
    }
    sig_buffer.notify_all();

    {
      std::unique_lock<std::mutex> lock(control_mutex_);
      control_cv_.wait_for(lock, std::chrono::seconds(2), [&] {
        return pending->done || !running_.load();
      });
    }
    response->success = pending->done && pending->succeeded;
    response->message = pending->message;
  }

  double performCleanReset(uint64_t new_epoch, const std::string & reason)
  {
    const double sensor_boundary = clear_sensor_buffers_for_reset();
    const double boundary = std::max({sensor_boundary, last_proc_time_, lidar_end_time, time_current, 0.0});
    RCLCPP_WARN(LOGGER,
      "[Point-LIO] Executing online reset -> epoch=%llu, boundary=%.6f, reason=%s",
      static_cast<unsigned long long>(new_epoch),
      boundary,
      reason.c_str());

    chassisOutput_->reset();
    p_imu->Reset(online_reset_imu_init_count_);
    Measures.imu.clear();
    Measures.lidar.reset();
    feats_undistort.reset(new PointCloudXYZI());
    init_feats_world.reset(new PointCloudXYZI());

    state_in = state_input();
    state_in.gravity << VEC_FROM_ARRAY(gravity);
    state_in.offset_R_L_I = Lidar_R_wrt_IMU;
    state_in.offset_T_L_I = Lidar_T_wrt_IMU;
    kf_input.x_ = state_in;
    kf_input.init_dyn_share_modified_2h(get_f_input, df_dx_input, h_model_input);
    kf_input.change_P(P_init_);

    state_out = state_output();
    state_out.gravity << VEC_FROM_ARRAY(gravity);
    state_out.offset_R_L_I = Lidar_R_wrt_IMU;
    state_out.offset_T_L_I = Lidar_T_wrt_IMU;
    kf_output.x_ = state_out;
    kf_output.init_dyn_share_modified_3h(get_f_output, df_dx_output, h_model_output, h_model_IMU_output);
    kf_output.change_P(P_init_output_);
    memset(point_selected_surf, true, sizeof(point_selected_surf));
    Nearest_Points.clear();

    flg_first_scan = true;
    is_first_frame = true;
    flg_reset = false;
    init_map = false;
    sleep_time = 0;
    first_imu_time = 0.0;
    time_current = 0.0;
    time_update_last = 0.0;
    time_predict_last_const = 0.0;
    t_last = 0.0;
    last_proc_time_ = -1.0;
    startup_frame_cnt_ = 0;

    full_cloud_queue.clear();
    has_full_cloud_anchor = false;
    full_cloud_world->clear();
    full_cloud_dropped_points_this_scan = 0;

    ivox_.reset(new IVoxType(ivox_options_));
    global_map_ptr->clear();
    path.poses.clear();
    odom_rate_limiter_.reset();
    cloud_rate_limiter_.reset();
    current_epoch_.store(new_epoch);
    return boundary;
  }

  void processPendingControlRequests()
  {
    std::shared_ptr<PendingReset> reset_req;
    std::shared_ptr<PendingDrift> drift_req;
    {
      std::lock_guard<std::mutex> lock(control_mutex_);
      reset_req.swap(pending_reset_);
      drift_req.swap(pending_drift_);
    }

    if (reset_req) {
      reset_req->boundary_stamp = performCleanReset(reset_req->target_epoch, reset_req->reason);
      reset_req->succeeded = true;
      {
        std::lock_guard<std::mutex> lock(control_mutex_);
        reset_req->done = true;
      }
      control_cv_.notify_all();
    }

    if (drift_req) {
      if (!init_map || !p_imu->after_imu_init_) {
        drift_req->succeeded = false;
        drift_req->message = "Point-LIO not initialized yet";
      } else {
        const Eigen::Matrix3d R_drift =
          Eigen::AngleAxisd(drift_req->dyaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const Eigen::Vector3d t_drift(drift_req->dx, drift_req->dy, drift_req->dz);
        if (!use_imu_as_input) {
          kf_output.x_.pos += t_drift;
          const M3D R_cur = kf_output.x_.rot;
          kf_output.x_.rot = M3D(R_drift * R_cur);
          kf_output.x_.vel = R_drift * kf_output.x_.vel;
        } else {
          kf_input.x_.pos += t_drift;
          const M3D R_cur = kf_input.x_.rot;
          kf_input.x_.rot = M3D(R_drift * R_cur);
          kf_input.x_.vel = R_drift * kf_input.x_.vel;
        }
        has_full_cloud_anchor = false;
        full_cloud_queue.clear();
        if (drift_req->corrupt_map && feats_down_world && !feats_down_world->empty()) {
          // Shift and rotate current world points into ivox to simulate smeared local map drift.
          PointVector drifted_points;
          drifted_points.reserve(feats_down_world->size());
          for (const auto & pt : feats_down_world->points) {
            PointType dp = pt;
            const Eigen::Vector3d p(pt.x, pt.y, pt.z);
            const Eigen::Vector3d p_new = R_drift * p + t_drift;
            dp.x = static_cast<float>(p_new.x());
            dp.y = static_cast<float>(p_new.y());
            dp.z = static_cast<float>(p_new.z());
            drifted_points.push_back(dp);
          }
          ivox_->AddPoints(drifted_points);
        }
        RCLCPP_WARN(LOGGER,
          "[Point-LIO] Injected drift: dx=%.3f dy=%.3f dz=%.3f dyaw=%.3f rad (corrupt_map=%s)",
          drift_req->dx,
          drift_req->dy,
          drift_req->dz,
          drift_req->dyaw,
          drift_req->corrupt_map ? "true" : "false");
        drift_req->succeeded = true;
        drift_req->message = "Drift injected into active Point-LIO state";
      }
      {
        std::lock_guard<std::mutex> lock(control_mutex_);
        drift_req->done = true;
      }
      control_cv_.notify_all();
    }
  }

  void processingLoop();

  struct PendingReset
  {
    uint64_t target_epoch{0};
    std::string reason;
    double boundary_stamp{0.0};
    bool succeeded{false};
    bool done{false};
  };

  struct PendingDrift
  {
    double dx{0.0};
    double dy{0.0};
    double dz{0.0};
    double dyaw{0.0};
    bool corrupt_map{false};
    bool succeeded{false};
    bool done{false};
    std::string message;
  };

  std::atomic_bool running_{false};
  std::thread worker_thread_;
  std::mutex control_mutex_;
  std::condition_variable control_cv_;
  std::shared_ptr<PendingReset> pending_reset_;
  std::shared_ptr<PendingDrift> pending_drift_;
  std::atomic<uint64_t> current_epoch_{0};
  ros_interfaces::ResetTransactionCache reset_cache_{32};
  point_lio::SensorTimeRateLimiter odom_rate_limiter_, cloud_rate_limiter_;
  double full_cloud_hz_{};
  std::string reset_service_name_{"/point_lio/reset"};
  std::string session_topic_name_{"/point_lio/session"};
  std::string inject_drift_service_name_{"/point_lio/inject_drift"};
  int online_reset_imu_init_count_{30};
  bool allow_drift_injection_{false};

  rclcpp::CallbackGroup::SharedPtr service_cb_group_;
  rclcpp::Publisher<ros_interfaces::msg::LioSession>::SharedPtr pub_session_;
  rclcpp::Service<ros_interfaces::srv::ResetLioFrontend>::SharedPtr reset_srv_;
  rclcpp::Service<ros_interfaces::srv::InjectLioDrift>::SharedPtr inject_drift_srv_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr icp_client_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_livox_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_full_res_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_full_world_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_full_res_body_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_map_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_aft_mapped_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<ChassisOutput> chassisOutput_;

  double last_proc_time_{-1.0};
  int startup_frame_cnt_{0};
  static constexpr uint64_t kIvoxStatisticsPeriodFrames = 20;
  uint64_t ivox_statistics_frame_counter_{0};
  Eigen::Matrix<double, 24, 24> P_init_;
  Eigen::Matrix<double, 30, 30> P_init_output_;
  Eigen::Matrix<double, 24, 24> Q_input_;
  Eigen::Matrix<double, 30, 30> Q_output_;
};

void LaserMappingNode::processingLoop()
{
  rclcpp::Rate rate(500);
  while (rclcpp::ok() && running_.load()) {
    if (flg_exit)
      break;
    processPendingControlRequests();
    if (sync_packages(Measures)) {
      const bool statistics_enabled = RuntimeStatistics::instance().enabled();
      const auto process_wall_start =
        statistics_enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
      RuntimeStatistics::instance().recordRate(RuntimeRateEvent::SyncInput);
      RuntimeStatistics::instance().beginFrame(
        Measures.lidar_beg_time, Measures.lidar ? Measures.lidar->size() : 0);
      startup_frame_cnt_++;

      bool trigger_exit = false;
      std::string exit_reason = "";

      // 1. [故障监测] 时间戳乱序 (严重系统错误)
      if (last_proc_time_ > 0 && Measures.lidar_beg_time < last_proc_time_) {
        exit_reason = "Time Disorder Detected (Curr < Last)";
        trigger_exit = true;
      }

      // 2. [故障监测] 网络大延时 (严重丢包/网络拥塞)
      if (!trigger_exit && last_proc_time_ > 0 && (Measures.lidar_beg_time - last_proc_time_) > 1.0 &&
          startup_frame_cnt_ > 2000) {
        exit_reason = "Large Time Gap (>0.5s)";
        trigger_exit = true;
      }

      // [执行] 触发退出，由 ROS launch 的 respawn 机制接管
      if (trigger_exit) {
        RCLCPP_FATAL(LOGGER, "[CRASH MONITOR] %s. Respawning...", exit_reason.c_str());

        if (icp_client_->wait_for_service(std::chrono::seconds(1))) {
          auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
          auto result = icp_client_->async_send_request(request);
          // 简单等待3s，期间维持通信，确保请求发出
          auto start = std::chrono::steady_clock::now();
          while (rclcpp::ok() && (std::chrono::steady_clock::now() - start) < std::chrono::seconds(3)) {
            if (result.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
              break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
          }
        }
        exit(EXIT_FAILURE);
      }

      last_proc_time_ = Measures.lidar_beg_time;
      if (flg_reset) {
        performCleanReset(current_epoch_.load() + 1, "rosbag_loopback");
        publishSession("rosbag_loopback", std::max(0.0, Measures.lidar_beg_time));
        continue;
      }

      if (flg_first_scan) {
        first_lidar_time = Measures.lidar_beg_time;
        flg_first_scan = false;
        if (first_imu_time < 1) {
          first_imu_time = get_time_sec(imu_next.header.stamp);
          printf("first imu time: %f\n", first_imu_time);
        }
        time_current = 0.0;
        if (imu_en) {
          // imu_next = *(imu_deque.front());
          kf_input.x_.gravity << VEC_FROM_ARRAY(gravity);
          kf_output.x_.gravity << VEC_FROM_ARRAY(gravity);
          // kf_output.x_.acc << VEC_FROM_ARRAY(gravity);
          // kf_output.x_.acc *= -1;

          {
            while (Measures.lidar_beg_time >
                   get_time_sec(imu_next.header.stamp))  // if it is needed for the new map?
            {
              imu_deque.pop_front();
              if (imu_deque.empty()) {
                break;
              }
              imu_last = imu_next;
              imu_next = *(imu_deque.front());
              // imu_deque.pop();
            }
          }
        } else {
          kf_input.x_.gravity << VEC_FROM_ARRAY(gravity);   // _init);
          kf_output.x_.gravity << VEC_FROM_ARRAY(gravity);  //_init);
          kf_output.x_.acc << VEC_FROM_ARRAY(gravity);      //_init);
          kf_output.x_.acc *= -1;
          p_imu->imu_need_init_ = false;
          // p_imu->after_imu_init_ = true;
        }
        G_m_s2 = std::sqrt(gravity[0] * gravity[0] + gravity[1] * gravity[1] + gravity[2] * gravity[2]);
      }

      /*** downsample the feature points in a scan ***/
      if (statistics_enabled) {
        const double full_undistort_start = omp_get_wtime();
        p_imu->Process(Measures, feats_undistort);
        RuntimeStatistics::instance().recordFullUndistort(
          (omp_get_wtime() - full_undistort_start) * 1000.0);
      } else {
        p_imu->Process(Measures, feats_undistort);
      }
      enqueueFullCloud(feats_undistort, Measures.lidar_beg_time);
      if (!has_full_cloud_anchor) {
        full_cloud_anchor = makeStateSnapshot(Measures.lidar_beg_time);
        full_cloud_anchor.stamp = Measures.lidar_beg_time;
        has_full_cloud_anchor = true;
      }
      if (space_down_sample) {
        downSizeFilterSurf.setInputCloud(feats_undistort);
        downSizeFilterSurf.filter(*feats_down_body);
        sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
      } else {
        feats_down_body = Measures.lidar;
        sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
      }
      {
        time_seq = time_compressing<int>(feats_down_body, pose_update_time_bin_ms);
        feats_down_size = feats_down_body->points.size();
      }
      if (!p_imu->after_imu_init_)  // !p_imu->UseLIInit &&
      {
        if (!p_imu->imu_need_init_) {
          V3D tmp_gravity;
          // A stationary chassis can carry an already spinning lidar. Both
          // the mean angular rate and the lever arm are in the IMU frame.
          const V3D arm = chassisOutput_->initialArm();
          const V3D arm_acc = p_imu->initialArmAcceleration(arm);
          if (imu_en) {
            const V3D stationary_acc = p_imu->mean_acc - arm_acc;
            const double acc_mag = stationary_acc.norm();
            if (std::isfinite(acc_mag) && acc_mag > 1.0e-3) {
              tmp_gravity = -stationary_acc / acc_mag * G_m_s2;
            } else {
              tmp_gravity << VEC_FROM_ARRAY(gravity_init);
            }
          } else {
            tmp_gravity << VEC_FROM_ARRAY(gravity_init);
            p_imu->after_imu_init_ = true;
          }
          // V3D tmp_gravity << VEC_FROM_ARRAY(gravity_init);
          M3D rot_init;
          p_imu->Set_init(tmp_gravity, rot_init);
          kf_input.x_.rot = rot_init;
          kf_output.x_.rot = rot_init;
          kf_output.x_.acc = arm_acc - rot_init.transpose() * kf_output.x_.gravity;
          if (imu_en && !arm.isZero()) {
            const auto & rate = imu_last.angular_velocity;
            const V3D omega(rate.x, rate.y, rate.z);
            // Start from the measured attitude and tangential speed. The default
            // 0.1 variance lets a sparse first scan tilt the gravity axis by degrees.
            P_init_.block<3, 3>(3, 3).diagonal().setConstant(1.e-4);
            P_init_.block<3, 3>(12, 12).diagonal().setConstant(4.e-4);
            kf_input.change_P(P_init_);
            kf_output.x_.omg = omega;
            kf_input.x_.vel = rot_init * omega.cross(arm);
            kf_output.x_.vel = kf_input.x_.vel;
          }
        } else {
          continue;
        }
      }
      /*** initialize the map ***/
      if (!init_map) {
        feats_down_world->resize(feats_undistort->size());
        for (int i = 0; i < feats_undistort->size(); i++) {
          {
            pointBodyToWorld(&(feats_undistort->points[i]), &(feats_down_world->points[i]));
          }
        }
        for (const auto & point : *feats_down_world) {
          init_feats_world->points.emplace_back(point);
        }

        if (init_feats_world->size() >= init_map_size) {
          if (enable_prior_pcd) {
            auto map_cloud = loadPointcloudFromPcd(prior_pcd_map_path);
            if (map_cloud) {
              ivox_->AddPoints(map_cloud->points);
              if (pcd_save_en) {
                *global_map_ptr += *map_cloud;
              }
            }
          } else {
            ivox_->AddPoints(init_feats_world->points);
            if (pcd_save_en) {
              *global_map_ptr += *init_feats_world;
            }
          }
          if (pcd_save_en) {
            publish_init_map(pub_laser_cloud_map_);
          }
          init_feats_world.reset(new PointCloudXYZI());
          init_map = true;
        } else {
          init_map = false;
        }
        full_cloud_queue.clear();
        has_full_cloud_anchor = false;
        full_cloud_world->clear();
        full_cloud_dropped_points_this_scan = 0;
        continue;
      }

      /*** ICP and Kalman filter update ***/
      normvec->resize(feats_down_size);
      feats_down_world->resize(feats_down_size);

      Nearest_Points.resize(feats_down_size);

      /*** iterated state estimation ***/
      crossmat_list.resize(feats_down_size);
      pbody_list.resize(feats_down_size);

      for (size_t i = 0; i < feats_down_body->size(); i++) {
        V3D point_this(
          feats_down_body->points[i].x, feats_down_body->points[i].y, feats_down_body->points[i].z);
        pbody_list[i] = point_this;
        if (!extrinsic_est_en)
        // {
        //     if (!use_imu_as_input)
        //     {
        //         point_this = kf_output.x_.offset_R_L_I * point_this + kf_output.x_.offset_T_L_I;
        //     }
        //     else
        //     {
        //         point_this = kf_input.x_.offset_R_L_I * point_this + kf_input.x_.offset_T_L_I;
        //     }
        // }
        // else
        {
          point_this = Lidar_R_wrt_IMU * point_this + Lidar_T_wrt_IMU;
          M3D point_crossmat;
          point_crossmat << SKEW_SYM_MATRX(point_this);
          crossmat_list[i] = point_crossmat;
        }
      }
      if (!use_imu_as_input) {
        bool imu_upda_cov = false;
        effct_feat_num = 0;
        /**** point by point update ****/
        if (!time_seq.empty()) {
          double pcl_beg_time = Measures.lidar_beg_time;
          idx = -1;
          for (k = 0; k < time_seq.size(); k++) {
            PointType & point_body = feats_down_body->points[idx + time_seq[k]];

            time_current = point_body.curvature / 1000.0 + pcl_beg_time;

            if (is_first_frame) {
              if (imu_en) {
                while (time_current > get_time_sec(imu_next.header.stamp)) {
                  imu_deque.pop_front();
                  if (imu_deque.empty())
                    break;
                  imu_last = imu_next;
                  imu_next = *(imu_deque.front());
                }
                angvel_avr << imu_last.angular_velocity.x, imu_last.angular_velocity.y,
                  imu_last.angular_velocity.z;
                acc_avr << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y,
                  imu_last.linear_acceleration.z;
              }
              is_first_frame = false;
              imu_upda_cov = true;
              time_update_last = time_current;
              time_predict_last_const = time_current;
            }
            if (imu_en && !imu_deque.empty()) {
              bool last_imu =
                get_time_sec(imu_next.header.stamp) == get_time_sec(imu_deque.front()->header.stamp);
              while (get_time_sec(imu_next.header.stamp) < time_predict_last_const && !imu_deque.empty()) {
                if (!last_imu) {
                  imu_last = imu_next;
                  imu_next = *(imu_deque.front());
                  break;
                } else {
                  imu_deque.pop_front();
                  if (imu_deque.empty())
                    break;
                  imu_last = imu_next;
                  imu_next = *(imu_deque.front());
                }
              }
              bool imu_comes = time_current > get_time_sec(imu_next.header.stamp);
              while (imu_comes) {
                imu_upda_cov = true;
                angvel_avr << imu_next.angular_velocity.x, imu_next.angular_velocity.y,
                  imu_next.angular_velocity.z;
                acc_avr << imu_next.linear_acceleration.x, imu_next.linear_acceleration.y,
                  imu_next.linear_acceleration.z;

                /*** covariance update ***/
                double dt = get_time_sec(imu_next.header.stamp) - time_predict_last_const;
                kf_output.predict(dt, Q_output_, input_in, true, false);
                time_predict_last_const = get_time_sec(imu_next.header.stamp);  // big problem

                {
                  double dt_cov = get_time_sec(imu_next.header.stamp) - time_update_last;

                  if (dt_cov > 0.0) {
                    time_update_last = get_time_sec(imu_next.header.stamp);
                    kf_output.predict(dt_cov, Q_output_, input_in, false, true);
                    kf_output.update_iterated_dyn_share_IMU();
                  }
                }
                imu_deque.pop_front();
                if (imu_deque.empty())
                  break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
                imu_comes = time_current > get_time_sec(imu_next.header.stamp);
              }
            }
            if (flg_reset) {
              break;
            }

            double dt = time_current - time_predict_last_const;
            if (!prop_at_freq_of_imu) {
              double dt_cov = time_current - time_update_last;
              if (dt_cov > 0.0) {
                kf_output.predict(dt_cov, Q_output_, input_in, false, true);
                time_update_last = time_current;
              }
            }
            kf_output.predict(dt, Q_output_, input_in, true, false);
            time_predict_last_const = time_current;

            if (feats_down_size < 1) {
              RCLCPP_WARN(LOGGER, "No point, skip this scan!\n");
              idx += time_seq[k];
              continue;
            }
            const auto update_start = statistics_enabled ? std::chrono::steady_clock::now()
                                                         : std::chrono::steady_clock::time_point{};
            const bool update_success = kf_output.update_iterated_dyn_share_modified();
            if (statistics_enabled) {
              const double update_time_ms =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - update_start)
                  .count();
              RuntimeStatistics::instance().recordPoseUpdate(
                static_cast<uint64_t>(time_seq[k]), time_current, update_time_ms, update_success);
            }
            if (!update_success) {
              idx = idx + time_seq[k];
              continue;
            }
            processFullCloudSegmentWithSnapshot(makeStateSnapshot(time_current));

            if (publish_odometry_without_downsample) {
              /******* Publish odometry *******/

              publish_odometry(pub_odom_aft_mapped_, tf_broadcaster_, *chassisOutput_, odom_rate_limiter_);
              if (RuntimeStatistics::instance().enabled()) {
                RuntimeStatistics::instance().recordMat(makeStateLogRecord());
              }
            }

            for (int j = 0; j < time_seq[k]; j++) {
              PointType & point_body_j = feats_down_body->points[idx + j + 1];
              PointType & point_world_j = feats_down_world->points[idx + j + 1];
              pointBodyToWorld(&point_body_j, &point_world_j);
            }

            idx += time_seq[k];
            // std::cout << "pbp output effect feat num:" << effct_feat_num << '\n';
          }
        } else {
          if (!imu_deque.empty()) {
            imu_last = imu_next;
            imu_next = *(imu_deque.front());

            while (get_time_sec(imu_next.header.stamp) > time_current &&
                   ((get_time_sec(imu_next.header.stamp) <
                     Measures.lidar_beg_time + lidar_time_inte))) {  // >= ?
              if (is_first_frame) {
                {
                  {
                    while (
                      get_time_sec(imu_next.header.stamp) < Measures.lidar_beg_time + lidar_time_inte) {
                      // meas.imu.emplace_back(imu_deque.front()); should add to initialization
                      imu_deque.pop_front();
                      if (imu_deque.empty())
                        break;
                      imu_last = imu_next;
                      imu_next = *(imu_deque.front());
                    }
                  }
                  break;
                }
                angvel_avr << imu_last.angular_velocity.x, imu_last.angular_velocity.y,
                  imu_last.angular_velocity.z;

                acc_avr << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y,
                  imu_last.linear_acceleration.z;

                imu_upda_cov = true;
                time_update_last = time_current;
                time_predict_last_const = time_current;

                is_first_frame = false;
              }
              time_current = get_time_sec(imu_next.header.stamp);

              if (!is_first_frame) {
                double dt = time_current - time_predict_last_const;
                {
                  double dt_cov = time_current - time_update_last;
                  if (dt_cov > 0.0) {
                    kf_output.predict(dt_cov, Q_output_, input_in, false, true);
                    time_update_last = time_current;
                  }
                  kf_output.predict(dt, Q_output_, input_in, true, false);
                }

                time_predict_last_const = time_current;

                angvel_avr << imu_next.angular_velocity.x, imu_next.angular_velocity.y,
                  imu_next.angular_velocity.z;
                acc_avr << imu_next.linear_acceleration.x, imu_next.linear_acceleration.y,
                  imu_next.linear_acceleration.z;
                // acc_avr_norm = acc_avr * G_m_s2 / acc_norm;
                kf_output.update_iterated_dyn_share_IMU();
                imu_deque.pop_front();
                if (imu_deque.empty())
                  break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
              } else {
                imu_deque.pop_front();
                if (imu_deque.empty())
                  break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
              }
            }
          }
        }
      } else {
        bool imu_prop_cov = false;
        effct_feat_num = 0;
        if (!time_seq.empty()) {
          double pcl_beg_time = Measures.lidar_beg_time;
          idx = -1;
          for (k = 0; k < time_seq.size(); k++) {
            PointType & point_body = feats_down_body->points[idx + time_seq[k]];
            time_current = point_body.curvature / 1000.0 + pcl_beg_time;
            if (is_first_frame) {
              while (time_current > get_time_sec(imu_next.header.stamp)) {
                imu_deque.pop_front();
                if (imu_deque.empty())
                  break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
              }
              imu_prop_cov = true;

              is_first_frame = false;
              t_last = time_current;
              time_update_last = time_current;
              {
                input_in.gyro << imu_last.angular_velocity.x, imu_last.angular_velocity.y,
                  imu_last.angular_velocity.z;
                input_in.acc << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y,
                  imu_last.linear_acceleration.z;
                input_in.acc = input_in.acc * G_m_s2 / acc_norm;
              }
            }

            while (time_current > get_time_sec(imu_next.header.stamp))  // && !imu_deque.empty())
            {
              imu_deque.pop_front();

              input_in.gyro << imu_last.angular_velocity.x, imu_last.angular_velocity.y,
                imu_last.angular_velocity.z;
              input_in.acc << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y,
                imu_last.linear_acceleration.z;
              input_in.acc = input_in.acc * G_m_s2 / acc_norm;
              double dt = get_time_sec(imu_last.header.stamp) - t_last;

              double dt_cov = get_time_sec(imu_last.header.stamp) - time_update_last;
              if (dt_cov > 0.0) {
                kf_input.predict(dt_cov, Q_input_, input_in, false, true);
                time_update_last = get_time_sec(imu_last.header.stamp);  // time_current;
              }
              kf_input.predict(dt, Q_input_, input_in, true, false);
              t_last = get_time_sec(imu_last.header.stamp);
              imu_prop_cov = true;

              if (imu_deque.empty())
                break;
              imu_last = imu_next;
              imu_next = *(imu_deque.front());
              // imu_upda_cov = true;
            }
            if (flg_reset) {
              break;
            }
            double dt = time_current - t_last;
            t_last = time_current;

            if (!prop_at_freq_of_imu) {
              double dt_cov = time_current - time_update_last;
              if (dt_cov > 0.0) {
                kf_input.predict(dt_cov, Q_input_, input_in, false, true);
                time_update_last = time_current;
              }
            }
            kf_input.predict(dt, Q_input_, input_in, true, false);

            if (feats_down_size < 1) {
              RCLCPP_WARN(LOGGER, "No point, skip this scan!\n");

              idx += time_seq[k];
              continue;
            }
            const auto update_start = statistics_enabled ? std::chrono::steady_clock::now()
                                                         : std::chrono::steady_clock::time_point{};
            const bool update_success = kf_input.update_iterated_dyn_share_modified();
            if (statistics_enabled) {
              const double update_time_ms =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - update_start)
                  .count();
              RuntimeStatistics::instance().recordPoseUpdate(
                static_cast<uint64_t>(time_seq[k]), time_current, update_time_ms, update_success);
            }
            if (!update_success) {
              idx = idx + time_seq[k];
              continue;
            }
            processFullCloudSegmentWithSnapshot(makeStateSnapshot(time_current));

            if (publish_odometry_without_downsample) {
              /******* Publish odometry *******/

              publish_odometry(pub_odom_aft_mapped_, tf_broadcaster_, *chassisOutput_, odom_rate_limiter_);
              if (RuntimeStatistics::instance().enabled()) {
                RuntimeStatistics::instance().recordMat(makeStateLogRecord());
              }
            }

            for (int j = 0; j < time_seq[k]; j++) {
              PointType & point_body_j = feats_down_body->points[idx + j + 1];
              PointType & point_world_j = feats_down_world->points[idx + j + 1];
              pointBodyToWorld(&point_body_j, &point_world_j);
            }
            idx = idx + time_seq[k];
          }
        } else {
          if (!imu_deque.empty()) {
            imu_last = imu_next;
            imu_next = *(imu_deque.front());
            while (get_time_sec(imu_next.header.stamp) > time_current &&
                   ((get_time_sec(imu_next.header.stamp) <
                     Measures.lidar_beg_time + lidar_time_inte))) {  // >= ?
              if (is_first_frame) {
                {
                  {
                    while (
                      get_time_sec(imu_next.header.stamp) < Measures.lidar_beg_time + lidar_time_inte) {
                      imu_deque.pop_front();
                      if (imu_deque.empty())
                        break;
                      imu_last = imu_next;
                      imu_next = *(imu_deque.front());
                    }
                  }

                  break;
                }
                imu_prop_cov = true;

                t_last = time_current;
                time_update_last = time_current;
                input_in.gyro << imu_last.angular_velocity.x, imu_last.angular_velocity.y,
                  imu_last.angular_velocity.z;
                input_in.acc << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y,
                  imu_last.linear_acceleration.z;
                input_in.acc = input_in.acc * G_m_s2 / acc_norm;

                is_first_frame = false;
              }
              time_current = get_time_sec(imu_next.header.stamp);

              if (!is_first_frame) {
                double dt = time_current - t_last;

                double dt_cov = time_current - time_update_last;
                if (dt_cov > 0.0) {
                  // kf_input.predict(dt_cov, Q_input_, input_in, false, true);
                  time_update_last = get_time_sec(imu_next.header.stamp);  // time_current;
                }
                // kf_input.predict(dt, Q_input_, input_in, true, false);

                t_last = get_time_sec(imu_next.header.stamp);

                input_in.gyro << imu_next.angular_velocity.x, imu_next.angular_velocity.y,
                  imu_next.angular_velocity.z;
                input_in.acc << imu_next.linear_acceleration.x, imu_next.linear_acceleration.y,
                  imu_next.linear_acceleration.z;
                input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                imu_deque.pop_front();
                if (imu_deque.empty())
                  break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
              } else {
                imu_deque.pop_front();
                if (imu_deque.empty())
                  break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
              }
            }
          }
        }
      }
      /******* Publish odometry downsample *******/
      if (!publish_odometry_without_downsample) {
        publish_odometry(pub_odom_aft_mapped_, tf_broadcaster_, *chassisOutput_, odom_rate_limiter_);
      }

      /*** add the feature points to map ***/
      double map_incremental_ms = 0.0;
      bool map_incremental_called = false;
      if (feats_down_size > 4) {
        if (enable_prior_pcd) {
          sleep_time++;
          if (sleep_time > 200) {
            const double map_incremental_start = statistics_enabled ? omp_get_wtime() : 0.0;
            MapIncremental();
            if (statistics_enabled) {
              map_incremental_ms = (omp_get_wtime() - map_incremental_start) * 1000.0;
            }
            map_incremental_called = true;
          }
        } else {
          const double map_incremental_start = statistics_enabled ? omp_get_wtime() : 0.0;
          MapIncremental();
          if (statistics_enabled) {
            map_incremental_ms = (omp_get_wtime() - map_incremental_start) * 1000.0;
          }
          map_incremental_called = true;
        }
      }
      if (statistics_enabled && map_incremental_called) {
        RuntimeStatistics::instance().recordMapIncremental(map_incremental_ms);
      }

      /******* Publish points *******/
      double path_publish_ms = 0.0;
      double cloud_publish_ms = 0.0;
      double full_cloud_publish_ms = 0.0;
      double map_publish_ms = 0.0;
      if (path_en) {
        const double publish_start = statistics_enabled ? omp_get_wtime() : 0.0;
        publish_path(pub_path_);
        if (statistics_enabled) {
          path_publish_ms = (omp_get_wtime() - publish_start) * 1000.0;
        }
      }
      if (scan_pub_en || pcd_save_en) {
        const double publish_start = statistics_enabled ? omp_get_wtime() : 0.0;
        publish_frame_world(pub_laser_cloud_full_res_);
        if (statistics_enabled) {
          cloud_publish_ms += (omp_get_wtime() - publish_start) * 1000.0;
        }
      }
      const double full_cloud_publish_start = statistics_enabled ? omp_get_wtime() : 0.0;
      if (has_full_cloud_anchor && lidar_end_time > full_cloud_anchor.stamp) {
        processFullCloudSegmentWithSnapshot(makeStateSnapshot(lidar_end_time));
      }
      // Keep high-rate odometry independent of the registered scan window.
      // Only publishing clears the accumulated, motion-compensated points.
      if (full_cloud_hz_ <= 0. || cloud_rate_limiter_.should_publish(lidar_end_time, full_cloud_hz_))
        publishAccumulatedFullCloudWorld(pub_laser_cloud_full_world_, lidar_end_time);
      if (statistics_enabled) {
        full_cloud_publish_ms = (omp_get_wtime() - full_cloud_publish_start) * 1000.0;
      }
      if (scan_pub_en && scan_body_pub_en) {
        const double publish_start = statistics_enabled ? omp_get_wtime() : 0.0;
        publish_frame_body(pub_laser_cloud_full_res_body_);
        if (statistics_enabled) {
          cloud_publish_ms += (omp_get_wtime() - publish_start) * 1000.0;
        }
      }
      if (scan_pub_en) {
        const double publish_start = statistics_enabled ? omp_get_wtime() : 0.0;
        publish_accumulated_map(pub_laser_cloud_map_);
        if (statistics_enabled) {
          map_publish_ms = (omp_get_wtime() - publish_start) * 1000.0;
        }
      }

      if (statistics_enabled) {
        const StateLogRecord state_log = makeStateLogRecord();
        if (!publish_odometry_without_downsample) {
          RuntimeStatistics::instance().recordMat(state_log);
        }
        RuntimeStatistics::instance().recordPos(state_log);

        const auto process_wall_end = std::chrono::steady_clock::now();
        FramePerformanceRecord performance;
        performance.lidar_beg_stamp = Measures.lidar_beg_time;
        performance.lidar_end_stamp = lidar_end_time;
        performance.process_ms =
          std::chrono::duration<double, std::milli>(process_wall_end - process_wall_start).count();
        performance.path_publish_ms = path_publish_ms;
        performance.cloud_publish_ms = cloud_publish_ms;
        performance.full_cloud_publish_ms = full_cloud_publish_ms;
        performance.map_publish_ms = map_publish_ms;
        performance.input_points = Measures.lidar ? Measures.lidar->size() : 0;
        performance.downsample_points = feats_down_size;
        performance.full_cloud_queue_points = full_cloud_queue.size();
        performance.global_map_points = global_map_ptr ? global_map_ptr->size() : 0;
        performance.pcd_wait_points = pcl_wait_save ? pcl_wait_save->size() : 0;
        performance.path_pose_count = path.poses.size();
        performance.effective_feature_points =
          effct_feat_num > 0 ? static_cast<std::size_t>(effct_feat_num) : 0;
        ++ivox_statistics_frame_counter_;
        if (ivox_ && ivox_statistics_frame_counter_ >= kIvoxStatisticsPeriodFrames) {
          const auto ivox_statistics_start = std::chrono::steady_clock::now();
          const std::vector<float> grid_statistics = ivox_->StatGridPoints();
          performance.ivox.collection_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - ivox_statistics_start)
                                             .count();
          performance.ivox.sampled = true;
          if (grid_statistics.size() >= 5) {
            performance.ivox.valid_grids = static_cast<std::size_t>(std::max(0.0F, grid_statistics[0]));
            performance.ivox.points_per_grid_avg = grid_statistics[1];
            performance.ivox.points_per_grid_max =
              static_cast<std::size_t>(std::max(0.0F, grid_statistics[2]));
            performance.ivox.points_per_grid_stddev = grid_statistics[4];
          }
          ivox_statistics_frame_counter_ = 0;
        }
        RuntimeStatistics::instance().recordFrame(performance);
      }
    }
    rate.sleep();
  }
}

}  // namespace point_lio

#if !defined(POINT_LIO_BUILD_MAIN) && !defined(POINT_LIO_BUILD_CHASSIS_PROBE)
RCLCPP_COMPONENTS_REGISTER_NODE(point_lio::LaserMappingNode)
#endif

#ifdef POINT_LIO_BUILD_CHASSIS_PROBE
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("point_lio_chassis_probe");
  auto broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*node);
  point_lio::ChassisOutput output(*node, broadcaster);
  auto raw = node->create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init", 20);
  auto input = node->create_subscription<nav_msgs::msg::Odometry>(
    "/chassis/test/imu", rclcpp::SensorDataQoS(), [&](nav_msgs::msg::Odometry::ConstSharedPtr message) {
      raw->publish(*message);
      output.enqueue(*message);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
#endif

#ifdef POINT_LIO_BUILD_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  signal(SIGINT, SigHandle);
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(false);
  auto node = std::make_shared<point_lio::LaserMappingNode>(options);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
#endif
