#include "minco_controller/minco_mpc_controller.hpp"
#include "color_text.hpp"
#include "log.hpp"
#include "ros_interfaces/chassis_odometry.hpp"
#include <iostream>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <random>

#include <Eigen/Geometry>

#ifdef MINCO_DEBUG
#include <chrono>
#include <iostream>
#endif

#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace custom_log {
void log_info_line(std::string_view text)
{
  std::cout << text;
}
}  // namespace custom_log

namespace minco_controller {

namespace {

template <typename NodePtrT>
void declareParameterIfNotDeclared(
  const NodePtrT & node, const std::string & param_name, const rclcpp::ParameterValue & default_value)
{
  if (!node->has_parameter(param_name)) {
    node->declare_parameter(param_name, default_value);
  }
}

}  // namespace

MincoMpcController::~MincoMpcController()
{
  mpc_perf_monitor_.close();
}

double MincoMpcController::normalizeYaw(double yaw)
{
  return std::atan2(std::sin(yaw), std::cos(yaw));
}

void MincoMpcController::configureMpcPerfLogging(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
{
  const std::string default_mpc_csv_path = "/tmp/mpc_perf_detailed.csv";

  declareParameterIfNotDeclared(
    node, name_ + ".performance.enable", rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(
    node, name_ + ".performance.print_enable", rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(
    node, name_ + ".performance.detailed_csv_enable", rclcpp::ParameterValue(false));
  declareParameterIfNotDeclared(
    node, name_ + ".performance.odom_sub_debug_enable", rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(
    node, name_ + ".performance.print_period_sec", rclcpp::ParameterValue(1.0));
  declareParameterIfNotDeclared(
    node, name_ + ".performance.csv_flush_every_n", rclcpp::ParameterValue(30));
  declareParameterIfNotDeclared(
    node, name_ + ".performance.mpc_csv_path", rclcpp::ParameterValue(default_mpc_csv_path));
  declareParameterIfNotDeclared(
    node, name_ + ".performance.run_id", rclcpp::ParameterValue(""));
  declareParameterIfNotDeclared(
    node, name_ + ".performance.scenario", rclcpp::ParameterValue(""));
  declareParameterIfNotDeclared(
    node, name_ + ".performance.variant", rclcpp::ParameterValue(""));

  bool performance_enable = true;
  bool print_enable = true;
  bool detailed_csv_enable = false;
  bool odom_sub_debug_enable = true;
  double print_period_sec = 1.0;
  int csv_flush_every_n = 30;
  std::string mpc_csv_path = default_mpc_csv_path;
  std::string run_id;
  std::string scenario;
  std::string variant;
  node->get_parameter(name_ + ".performance.enable", performance_enable);
  node->get_parameter(name_ + ".performance.print_enable", print_enable);
  node->get_parameter(name_ + ".performance.detailed_csv_enable", detailed_csv_enable);
  node->get_parameter(name_ + ".performance.odom_sub_debug_enable", odom_sub_debug_enable);
  node->get_parameter(name_ + ".performance.print_period_sec", print_period_sec);
  node->get_parameter(name_ + ".performance.csv_flush_every_n", csv_flush_every_n);
  node->get_parameter(name_ + ".performance.mpc_csv_path", mpc_csv_path);
  node->get_parameter(name_ + ".performance.run_id", run_id);
  node->get_parameter(name_ + ".performance.scenario", scenario);
  node->get_parameter(name_ + ".performance.variant", variant);

  MpcPerformanceConfig perf_cfg;
  perf_cfg.enable = performance_enable;
  perf_cfg.print_enable = print_enable;
  perf_cfg.detailed_csv_enable = detailed_csv_enable;
  perf_cfg.odom_sub_debug_enable = odom_sub_debug_enable;
  perf_cfg.detailed_csv_path = mpc_csv_path;
  perf_cfg.run_id = run_id;
  perf_cfg.scenario = scenario;
  perf_cfg.variant = variant;
  perf_cfg.print_period_sec = print_period_sec;
  perf_cfg.csv_flush_every_n = csv_flush_every_n;

  mpc_perf_monitor_.configure(perf_cfg, logger_);
}

void MincoMpcController::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::string global_frame,
  std::string base_frame)
{
  node_ = parent;
  name_ = name;
  tf_ = tf;

  auto node = parent.lock();
  logger_ = node->get_logger();
  guard_ = ros_interfaces::DynamicExecution::forNode(node, false);
  if (guard_) {
    std::string prefix;
    node->get_parameter_or("planner_prefix", prefix, std::string("planner"));
    node->get_parameter_or(prefix + ".dynamic_avoidance.trace", guardTrace_, false);
    // A missing pose can prevent the executor from invoking the control loop.
    guardWatchdog_ = node->create_wall_timer(std::chrono::milliseconds(20), [this] {
      auto owner = node_.lock();
      std::lock_guard<std::mutex> lock(data_mtx_);
      if (!owner || !execution_enabled_)
        return;
      const double gap = owner->now().seconds() - lastControlStamp_;
      if (gap < 0. || gap > .06) {
        if (guardTrace_)
          RCLCPP_WARN(logger_,"[GuardState] watchdog gap=%.4f",gap);
        guard_->revoke();
        publishZeroCommand();
      }
    });
  }

  global_frame_ = global_frame.empty() ? "camera_init" : std::move(global_frame);
  base_frame_ = base_frame.empty() ? "base_link" : std::move(base_frame);
  configureMpcPerfLogging(node);

  // 声明/读取参数
  declareParameterIfNotDeclared(node, name + ".dt", rclcpp::ParameterValue(0.05));
  declareParameterIfNotDeclared(node, name + ".horizon", rclcpp::ParameterValue(10));
  declareParameterIfNotDeclared(node, name + ".lookahead_time", rclcpp::ParameterValue(0.5));

  declareParameterIfNotDeclared(
    node, name + ".Q", rclcpp::ParameterValue(std::vector<double>{5.0, 5.0, 2.0}));
  declareParameterIfNotDeclared(
    node, name + ".R", rclcpp::ParameterValue(std::vector<double>{1.0, 1.0, 0.5}));

  declareParameterIfNotDeclared(node, name + ".vx_min", rclcpp::ParameterValue(-1.0));
  declareParameterIfNotDeclared(node, name + ".vx_max", rclcpp::ParameterValue(1.0));
  declareParameterIfNotDeclared(node, name + ".vy_min", rclcpp::ParameterValue(-1.0));
  declareParameterIfNotDeclared(node, name + ".vy_max", rclcpp::ParameterValue(1.0));
  declareParameterIfNotDeclared(node, name + ".omega_min", rclcpp::ParameterValue(-2.0));
  declareParameterIfNotDeclared(node, name + ".omega_max", rclcpp::ParameterValue(2.0));
  declareParameterIfNotDeclared(node, name + ".fixed_wz", rclcpp::ParameterValue(0.0));
  declareParameterIfNotDeclared(
    node, name + ".deadzone_speed_threshold", rclcpp::ParameterValue(0.02));
  declareParameterIfNotDeclared(
    node, name + ".control_delay_compensation", rclcpp::ParameterValue(0.25));
  declareParameterIfNotDeclared(
    node, name + ".use_small_gyro_mode", rclcpp::ParameterValue(true));

  declareParameterIfNotDeclared(
    node, name + ".use_acc_constraints", rclcpp::ParameterValue(false));
  declareParameterIfNotDeclared(node, name + ".ax_min", rclcpp::ParameterValue(-2.0));
  declareParameterIfNotDeclared(node, name + ".ax_max", rclcpp::ParameterValue(2.0));
  declareParameterIfNotDeclared(node, name + ".ay_min", rclcpp::ParameterValue(-2.0));
  declareParameterIfNotDeclared(node, name + ".ay_max", rclcpp::ParameterValue(2.0));
  declareParameterIfNotDeclared(node, name + ".alpha_min", rclcpp::ParameterValue(-4.0));
  declareParameterIfNotDeclared(node, name + ".alpha_max", rclcpp::ParameterValue(4.0));

  declareParameterIfNotDeclared(
    node, name + ".odom_frame", rclcpp::ParameterValue("camera_init"));
  declareParameterIfNotDeclared(node, name + ".map_frame", rclcpp::ParameterValue("map"));
  declareParameterIfNotDeclared(
    node, name + ".odom_topic", rclcpp::ParameterValue("/chassis/odom"));

  double dt = 0.05;
  double lookahead_time = 0.5;
  node->get_parameter(name + ".dt", dt);
  node->get_parameter(name + ".lookahead_time", lookahead_time);
  if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(lookahead_time) || lookahead_time <= 0.0) {
    throw std::invalid_argument("MPC dt and lookahead_time must be finite and positive");
  }

  std::vector<double> Qv;
  std::vector<double> Rv;
  node->get_parameter(name + ".Q", Qv);
  node->get_parameter(name + ".R", Rv);

  mpc_config_.dt = dt;
  mpc_config_.lookahead_time = lookahead_time;
  mpc_config_.horizon = static_cast<int>(std::ceil(lookahead_time / dt));
  if (Qv.size() == 3) {
    mpc_config_.Q = Eigen::Vector3d(Qv[0], Qv[1], Qv[2]);
  }
  if (Rv.size() == 3) {
    mpc_config_.R = Eigen::Vector3d(Rv[0], Rv[1], Rv[2]);
  }

  node->get_parameter(name + ".vx_min", mpc_config_.vx_min);
  node->get_parameter(name + ".vx_max", mpc_config_.vx_max);
  node->get_parameter(name + ".vy_min", mpc_config_.vy_min);
  node->get_parameter(name + ".vy_max", mpc_config_.vy_max);
  node->get_parameter(name + ".omega_min", mpc_config_.omega_min);
  node->get_parameter(name + ".omega_max", mpc_config_.omega_max);
  node->get_parameter(name + ".fixed_wz", fixed_wz_);
  node->get_parameter(name + ".deadzone_speed_threshold", deadzone_speed_threshold_);
  node->get_parameter(name + ".control_delay_compensation", control_delay_compensation_);
  node->get_parameter(name + ".use_small_gyro_mode", use_small_gyro_mode_);

  node->get_parameter(name + ".use_acc_constraints", mpc_config_.use_acc_constraints);
  node->get_parameter(name + ".ax_min", mpc_config_.ax_min);
  node->get_parameter(name + ".ax_max", mpc_config_.ax_max);
  node->get_parameter(name + ".ay_min", mpc_config_.ay_min);
  node->get_parameter(name + ".ay_max", mpc_config_.ay_max);
  node->get_parameter(name + ".alpha_min", mpc_config_.alpha_min);
  node->get_parameter(name + ".alpha_max", mpc_config_.alpha_max);

  node->get_parameter(name + ".odom_frame", odom_frame_);
  node->get_parameter(name + ".map_frame", map_frame_);
  std::string odom_topic;
  node->get_parameter(name + ".odom_topic", odom_topic);

  declareParameterIfNotDeclared(
    node, name + ".reference_timeout_sec", rclcpp::ParameterValue(2.0));
  declareParameterIfNotDeclared(
    node, name + ".odom_timeout_sec", rclcpp::ParameterValue(0.3));
  node->get_parameter(name + ".reference_timeout_sec", reference_timeout_sec_);
  node->get_parameter(name + ".odom_timeout_sec", odom_timeout_sec_);
  if (!std::isfinite(reference_timeout_sec_) || reference_timeout_sec_ <= 0.0 ||
      !std::isfinite(odom_timeout_sec_) || odom_timeout_sec_ <= 0.0) {
    throw std::invalid_argument("Controller input timeouts must be finite and positive");
  }

  solver_ = std::make_unique<MpcSolver>(mpc_config_);

  // 订阅优化轨迹：/opt_path
  opt_path_sub_ = node->create_subscription<ros_interfaces::msg::MpcPositionCommand>("/opt_path",
    rclcpp::SystemDefaultsQoS(),
    std::bind(&MincoMpcController::onOptPath, this, std::placeholders::_1));

  // 订阅里程计：用于延迟补偿和mpc输入状态
  auto odom_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
  odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic, odom_qos, std::bind(&MincoMpcController::onOdom, this, std::placeholders::_1));
  behavior_sub_ = node->create_subscription<ros_interfaces::msg::Behavior>("/sentry/behaivor_send",
    rclcpp::QoS(10),
    std::bind(&MincoMpcController::onBehavior, this, std::placeholders::_1));

  mpc_predict_path_pub_ = node->create_publisher<nav_msgs::msg::Path>("/mpc_predict_path", 1);
  mpc_real_path_pub_ = node->create_publisher<nav_msgs::msg::Path>("/mpc_real_path", 1);
  execution_pub_ =
    node->create_publisher<std_msgs::msg::Bool>("/minco/execution_enabled", rclcpp::QoS(10).reliable());
  cmd_vel_mpc_pub_ = node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_mpc", 1);
  if (guard_) {
    using Event = ros_interfaces::DynamicExecution::Event;
    rclcpp::Publisher<Event>::SharedPtr writer = node->create_publisher<Event>(
      "/minco/guarded_command", rclcpp::QoS(512).reliable().transient_local());
    std::random_device random;
    const uint64_t stream = (uint64_t(random()) << 32) | random();
    // The planner can revoke from its own worker. Capture no controller
    // state, and never acquire data_mtx_ from inside the execution gate.
    guard_->setSink(
      [writer, stream, clock = node->get_clock(), logger = logger_, trace = guardTrace_](Event & e) {
        e.stream = stream;
        if (e.kind == Event::STOP || e.kind == Event::REVOKE)
          e.stamp_ns = clock->now().nanoseconds();
        e.mono_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
        writer->publish(e);
        if (trace)
          RCLCPP_INFO(logger,
            "[GuardWire] stream=%lu sequence=%lu kind=%u permit=%lu instance=%lu epoch=%lu "
            "generation=%lu trajectory_id=%u reference_ns=%ld issued_ns=%ld until_ns=%ld "
            "stamp_ns=%ld mono_ns=%ld progress=%.17g x=%.17g y=%.17g yaw=%.17g "
            "rejected_id=%u rejected_reference_ns=%ld",
            e.stream,
            e.sequence,
            e.kind,
            e.permit,
            e.instance,
            e.epoch,
            e.generation,
            e.trajectory_id,
            e.reference_ns,
            e.issued_ns,
            e.until_ns,
            e.stamp_ns,
            e.mono_ns,
            e.progress,
            e.x,
            e.y,
            e.yaw,
            e.rejected_id,
            e.rejected_reference_ns);
      });
  }
  real_path_history_.clear();
  last_real_path_pub_time_ = node->now();

  RCLCPP_INFO(logger_,
    "%s: MincoMpcController configured (dt=%.3f, lookahead_time=%.3f, deadzone=%.3f, delay_comp=%.3f, "
    "small_gyro=%s, fixed_wz=%.3f, odom=%s)",
    name_.c_str(),
    dt,
    lookahead_time,
    deadzone_speed_threshold_,
    control_delay_compensation_,
    use_small_gyro_mode_ ? "true" : "false",
    fixed_wz_,
    odom_topic.c_str());
}

void MincoMpcController::cleanup()
{
  reset();
  guardWatchdog_.reset();
  execution_pub_.reset();
  mpc_perf_monitor_.close();
  opt_path_sub_.reset();
  odom_sub_.reset();
  behavior_sub_.reset();
  mpc_predict_path_pub_.reset();
  mpc_real_path_pub_.reset();
  cmd_vel_mpc_pub_.reset();
  solver_.reset();

  std::lock_guard<std::mutex> lk(data_mtx_);
  latest_opt_path_.reset();
  if (guard_)
    guard_->setSink({});
  guard_.reset();
  latest_odom_.reset();
  odom_jump_handler_.reset();
  odom_clock_.reset();
  odom_epoch_.reset();
  tunnel_prepare_active_ = false;
  tunnel_ready_ = false;
  tunnel_escape_active_ = false;
  tunnel_escape_vx_ = 0.0;
  tunnel_escape_vy_ = 0.0;
}

void MincoMpcController::activate()
{
}

void MincoMpcController::deactivate()
{
  reset();
}

bool MincoMpcController::cancel()
{
  reset();
  return true;
}

bool MincoMpcController::getLatestOdom(nav_msgs::msg::Odometry & out) const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  const auto node = node_.lock();
  if (!node) {
    return false;
  }
  const auto now = node->now();
  const bool simulated = execution_enabled_ && node->get_clock()->ros_time_is_active();
  const auto sample = selectOdomLocked(now, simulated);
  const auto & odom = sample.message;
  if (!odom || odom->header.stamp.sec < 0 || odom->header.stamp.nanosec >= 1000000000u) {
    return false;
  }
  const double age = (now - rclcpp::Time(odom->header.stamp, now.get_clock_type())).seconds();
  const double receivedAge =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - sample.received).count();
  if (age < 0. || age > odom_timeout_sec_ || (!simulated && receivedAge > odom_timeout_sec_)) {
    if (guardTrace_ && execution_enabled_) {
      RCLCPP_WARN(logger_, "[GuardState] odom rejected age=%.4f", age);
    }
    return false;
  }
  out = *odom;
  return true;
}

void MincoMpcController::stopForMissingState()
{
  std::lock_guard<std::mutex> lock(data_mtx_);
  if (guard_) {
    guard_->revoke();
  }
  publishZeroCommand();
}

void MincoMpcController::reset()
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  if (guard_)
    guard_->revoke();
  execution_enabled_ = false;
  latest_odom_epoch_ = 0;
  previous_odom_ = {};
  planning_failed_ = false;
  ++reference_version_;
  latest_opt_path_.reset();
  has_tracked_ref_ = false;
  if (execution_pub_) {
    std_msgs::msg::Bool enabled;
    enabled.data = false;
    execution_pub_->publish(enabled);
  }
  publishZeroCommand();
}

void MincoMpcController::publishZeroCommand()
{
  if (guard_)
    guard_->stop([this] {
      writeZeroTwist();
    });
  else
    writeZeroTwist();
}

void MincoMpcController::writeZeroTwist()
{
  last_qp_control_.setZero();
  applied_control_.setZero();
  if (cmd_vel_mpc_pub_) {
    cmd_vel_mpc_pub_->publish(geometry_msgs::msg::Twist{});
  }
}

void MincoMpcController::onBehavior(const ros_interfaces::msg::Behavior::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mtx_);
  tunnel_prepare_active_ = msg->tunnel_prepare_active;
  tunnel_ready_ = msg->tunnel_ready;
  tunnel_escape_active_ = msg->tunnel_escape_active;
  tunnel_escape_vx_ = msg->tunnel_escape_vx;
  tunnel_escape_vy_ = msg->tunnel_escape_vy;
}

void MincoMpcController::applyTunnelCommandPolicy(geometry_msgs::msg::Twist & command) const
{
  if (!std::isfinite(command.linear.x) || !std::isfinite(command.linear.y) ||
      !std::isfinite(command.angular.z)) {
    command = geometry_msgs::msg::Twist{};
    return;
  }
  if (tunnel_escape_active_) {
    if (!std::isfinite(tunnel_escape_vx_) || !std::isfinite(tunnel_escape_vy_)) {
      command = geometry_msgs::msg::Twist{};
      return;
    }
    command.linear.x = tunnel_escape_vx_;
    command.linear.y = tunnel_escape_vy_;
  }
  if (tunnel_prepare_active_ && !tunnel_ready_) {
    command.linear.x *= 0.15;
    command.linear.y *= 0.15;
  }
}

void MincoMpcController::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lk(plan_mtx_);
  global_plan_ = path;
  std::lock_guard<std::mutex> data_lock(data_mtx_);
  if (!execution_enabled_ && !path.poses.empty()) {
    latest_opt_path_.reset();
    planning_failed_ = false;
    has_tracked_ref_ = false;
    execution_start_ = node_.lock()->now();
    execution_enabled_ = true;
    ++reference_version_;
    std_msgs::msg::Bool enabled;
    enabled.data = true;
    execution_pub_->publish(enabled);
  }
}

void MincoMpcController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (!std::isfinite(speed_limit) || speed_limit < 0.0) {
    throw std::invalid_argument("Speed limit must be finite and nonnegative");
  }
  std::lock_guard<std::mutex> lk(data_mtx_);
  if (speed_limit_ != speed_limit || speed_limit_percentage_ != percentage) {
    speed_limit_ = speed_limit;
    speed_limit_percentage_ = percentage;
    ++reference_version_;
  }
}

void MincoMpcController::onOptPath(const ros_interfaces::msg::MpcPositionCommand::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(data_mtx_);

  // Ignore references queued before the new FollowPath execution began.
  if (!execution_enabled_ || !msg ||
      rclcpp::Time(msg->header.stamp, execution_start_.get_clock_type()) < execution_start_) {
    return;
  }
  ++reference_version_;
  planning_failed_ = msg->command_flag == ros_interfaces::msg::MpcPositionCommand::PLANNING_FAILED_COMMAND;
  if (planning_failed_ || msg->command_flag == ros_interfaces::msg::MpcPositionCommand::BLOCK_COMMAND ||
      msg->cmds.empty()) {
    latest_opt_path_.reset();
    has_tracked_ref_ = false;
    publishZeroCommand();
    return;
  }

  const uint32_t new_traj_id = (msg && !msg->cmds.empty()) ? msg->cmds.front().trajectory_id : 0u;
  const uint32_t old_traj_id = (latest_opt_path_ && !latest_opt_path_->cmds.empty())
                                 ? latest_opt_path_->cmds.front().trajectory_id
                                 : 0u;

  // 仅在轨迹 ID 切换时重置跟踪状态；同一轨迹重复发布（更新时间戳）不重置
  if (new_traj_id != old_traj_id) {
    has_tracked_ref_ = false;
  }

  latest_opt_path_ = msg;
  reference_received_at_ = std::chrono::steady_clock::now();
}

void MincoMpcController::onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  auto node = node_.lock();
  if (node && msg) {
    mpc_perf_monitor_.recordOdomCallback(node->now(), msg->header.stamp);
  }

  std::lock_guard<std::mutex> lk(data_mtx_);
  const auto received = std::chrono::steady_clock::now();
  previous_odom_ = {};
  if (guard_ && execution_enabled_ && node && node->get_clock()->ros_time_is_active() && msg) {
    if (!odom_jump_handler_) {
      // A rewind can occur entirely between reads. Never take data_mtx_ in the clock callback.
      odom_clock_ = node->get_clock();
      odom_epoch_ = std::make_shared<std::atomic<uint64_t>>(1);
      odom_jump_handler_ = odom_clock_->create_jump_callback(
        [epoch = odom_epoch_]() noexcept {
          ++*epoch;
        },
        nullptr,
        {true, {0}, {-1}});
    }
    auto epoch = odom_epoch_->load();
    const auto & stamp = msg->header.stamp;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) {
      epoch = 0;
    } else if (latest_odom_ && latest_odom_epoch_ == epoch) {
      const auto old_stamp = rclcpp::Time(latest_odom_->header.stamp);
      const auto new_stamp = rclcpp::Time(stamp);
      if (latest_odom_->header.frame_id != msg->header.frame_id ||
          latest_odom_->child_frame_id != msg->child_frame_id || new_stamp < old_stamp) {
        // Invalidate even a fallback snapshot still in the solver.
        epoch = ++*odom_epoch_;
        if (new_stamp < old_stamp)
          epoch = 0;
      } else if (old_stamp < new_stamp) {
        previous_odom_ = {latest_odom_, odom_received_at_, epoch};
      }
    }
    latest_odom_epoch_ = epoch;
  } else {
    latest_odom_epoch_ = 0;
  }
  latest_odom_ = msg;
  odom_received_at_ = received;
}

MincoMpcController::OdomSample MincoMpcController::selectOdomLocked(
  const rclcpp::Time & now, bool simulated) const
{
  const OdomSample latest{latest_odom_, odom_received_at_};
  if (!guard_ || !execution_enabled_ || !simulated || !latest_odom_)
    return latest;
  const auto & stamp = latest_odom_->header.stamp;
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000u)
    return {};
  const auto lead = rclcpp::Time(stamp).nanoseconds() - now.nanoseconds();
  if (lead <= 0)
    return latest;
  if (lead > 10000000 || !previous_odom_.message || previous_odom_.fallback_epoch != odom_epoch_->load() ||
      rclcpp::Time(previous_odom_.message->header.stamp).nanoseconds() != now.nanoseconds())
    return {};

  const auto valid = [](const nav_msgs::msg::Odometry & odom) {
    const auto & pose = odom.pose.pose;
    const auto & q = pose.orientation;
    const auto & twist = odom.twist.twist;
    const auto finite = [](const auto & v) {
      return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return std::isfinite(norm) && norm > 0. && finite(pose.position) && finite(twist.linear) &&
           finite(twist.angular);
  };
  if (!valid(*latest_odom_) || !valid(*previous_odom_.message))
    return {};
  return previous_odom_;
}

bool MincoMpcController::inputsFreshLocked(
  const rclcpp::Time & ros_now, bool simulated, const OdomSample & odom) const
{
  if (!execution_enabled_ || !latest_opt_path_ || latest_opt_path_->cmds.empty() || !odom.message) {
    return false;
  }
  const auto steady_now = std::chrono::steady_clock::now();
  const auto fresh = [&](const auto & stamp, const auto & received, double timeout) {
    const double age = (ros_now - rclcpp::Time(stamp, ros_now.get_clock_type())).seconds();
    const double receive_age = std::chrono::duration<double>(steady_now - received).count();
    return std::isfinite(age) && age >= 0.0 && age <= timeout && receive_age >= 0.0 &&
           (simulated || receive_age <= timeout);
  };
  return fresh(latest_opt_path_->header.stamp, reference_received_at_, reference_timeout_sec_) &&
         fresh(odom.message->header.stamp, odom.received, odom_timeout_sec_);
}

bool MincoMpcController::goalInPoseFrame(const geometry_msgs::msg::PoseStamped & goal,
  const std::string & pose_frame,
  geometry_msgs::msg::PoseStamped & out) const
{
  const std::string target = pose_frame.empty() ? global_frame_ : pose_frame;
  if (goal.header.frame_id.empty() || goal.header.frame_id == target) {
    out = goal;
    out.header.frame_id = target;
    return true;
  }
  if (!tf_) {
    return false;
  }
  try {
    const auto transform = tf_->lookupTransform(target, goal.header.frame_id, tf2::TimePointZero);
    tf2::doTransform(goal, out, transform);
    return true;
  } catch (const tf2::TransformException & ex) {
    if (const auto node = node_.lock()) {
      RCLCPP_WARN_THROTTLE(logger_,
        *node->get_clock(),
        5000,
        "Cannot transform goal from '%s' to '%s': %s",
        goal.header.frame_id.c_str(),
        target.c_str(),
        ex.what());
    }
    return false;
  }
}

bool MincoMpcController::transformPathToOdom(const ros_interfaces::msg::MpcPositionCommand::SharedPtr & opt,
  std::vector<ros_interfaces::msg::PositionCommand> & out_cmds) const
{
  std::string source_frame = opt->header.frame_id;
  if (source_frame.empty()) {
    source_frame = map_frame_;
    auto node_ptr = node_.lock();
    if (node_ptr) {
      RCLCPP_WARN_THROTTLE(logger_,
        *node_ptr->get_clock(),
        10000,
        "Received opt_path with empty frame_id, defaulting to '%s'",
        source_frame.c_str());
    }
  }

  // 从costmap获取全局坐标系，优先使用global_frame_，如果未设置则退回到odom_frame_
  std::string target_frame = global_frame_;
  if (target_frame.empty()) {
    target_frame = odom_frame_;
  }

  if (source_frame == target_frame) {
    out_cmds = opt->cmds;
    return true;
  }

  // 如果坐标系不同，尝试进行转换
  try {
    geometry_msgs::msg::TransformStamped transform =
      tf_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);

    out_cmds = opt->cmds;
    for (auto & cmd : out_cmds) {
      // Transform position
      geometry_msgs::msg::PointStamped p_in, p_out;
      p_in.header.frame_id = source_frame;
      p_in.point = cmd.position;
      tf2::doTransform(p_in, p_out, transform);
      cmd.position = p_out.point;

      // Transform velocity (vector)
      geometry_msgs::msg::Vector3Stamped v_in, v_out;
      v_in.header.frame_id = source_frame;
      v_in.vector = cmd.velocity;
      tf2::doTransform(v_in, v_out, transform);
      cmd.velocity = v_out.vector;

      // Transform acceleration (vector)
      geometry_msgs::msg::Vector3Stamped a_in, a_out;
      a_in.header.frame_id = source_frame;
      a_in.vector = cmd.acceleration;
      tf2::doTransform(a_in, a_out, transform);
      cmd.acceleration = a_out.vector;

      // Transform jerk (vector)
      geometry_msgs::msg::Vector3Stamped j_in, j_out;
      j_in.header.frame_id = source_frame;
      j_in.vector = cmd.jerk;
      tf2::doTransform(j_in, j_out, transform);
      cmd.jerk = j_out.vector;

      // Transform yaw
      double yaw_diff = tf2::getYaw(transform.transform.rotation);
      cmd.yaw = normalizeYaw(cmd.yaw + yaw_diff);
    }

  } catch (tf2::TransformException & ex) {
    return false;
  }
  return true;
}

bool MincoMpcController::buildReferenceFromOptPath(
  const State & curr, std::vector<ReferencePoint> & out_ref) const
{
  auto node = node_.lock();
  if (!node) {
    return false;
  }
  const rclcpp::Time now = node->now();

  // 获取最新的优化轨迹和里程计数据，以及当前跟踪状态（索引、时间戳、轨迹ID）
  ros_interfaces::msg::MpcPositionCommand::SharedPtr opt;
  double tracked_ref_idx = 0.0;
  rclcpp::Time tracked_ref_time;
  uint32_t tracked_opt_traj_id = 0u;
  bool has_tracked_ref = false;
  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    const auto sample_now = node->now();
    const bool simulated = node->get_clock()->ros_time_is_active();
    if (!inputsFreshLocked(sample_now, simulated, selectOdomLocked(sample_now, simulated))) {
      return false;
    }
    opt = latest_opt_path_;
    tracked_ref_idx = tracked_ref_idx_;
    tracked_ref_time = tracked_ref_time_;
    tracked_opt_traj_id = tracked_opt_traj_id_;
    has_tracked_ref = has_tracked_ref_;
  }

  if (!opt || opt->cmds.empty()) {
    return false;
  }

  // 坐标系转换处理
  std::vector<ros_interfaces::msg::PositionCommand> cmds;
  if (!transformPathToOdom(opt, cmds)) {
    return false;
  }

  const size_t n_cmds = cmds.size();
  const double planner_dt = 1.0 / mpc_config_.planner_freq;
  if (planner_dt <= 1.0e-6) {
    return false;
  }

  // 最近点搜索（基于最小欧式距离），并计算更精确的最近点投影索引
  size_t best_idx = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < n_cmds; ++i) {
    const double dx = cmds[i].position.x - curr.x;
    const double dy = cmds[i].position.y - curr.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best_idx = i;
    }
  }

  double nearest_idx_float = static_cast<double>(best_idx);

  if (best_idx < n_cmds - 1) {
    const auto & p_curr = cmds[best_idx];
    const auto & p_next = cmds[best_idx + 1];

    Eigen::Vector2d a_vec(p_next.position.x - p_curr.position.x, p_next.position.y - p_curr.position.y);
    Eigen::Vector2d b_vec(curr.x - p_curr.position.x, curr.y - p_curr.position.y);

    double len_sq = a_vec.squaredNorm();
    if (len_sq > 1e-6) {
      double projection = a_vec.dot(b_vec) / len_sq;
      if (projection > -0.5 && projection < 1.0) {
        nearest_idx_float += projection;
      }
    }
  }

  nearest_idx_float = std::max(0.0, nearest_idx_float);

  const uint32_t current_traj_id = (!opt->cmds.empty()) ? opt->cmds.front().trajectory_id : 0u;

  double current_idx_float = nearest_idx_float;
  // A position-only nearest point cannot advance a stationary yaw trajectory.
  // Keep spatial tracking for translation; advance pure rotations by elapsed
  // controller time, scoped to the same reference ID and freshness checks.
  const auto & first = cmds.front().position;
  const bool stationary = std::all_of(cmds.begin(), cmds.end(), [&](const auto & cmd) {
    return std::hypot(cmd.position.x - first.x, cmd.position.y - first.y) < 1e-3;
  });
  // A cold start at rest can repeatedly select sample zero, whose MPC
  // command lies inside the configured deadzone. Advance only the first
  // 100 ms, within the guard's checked timing slack. Keep the deadzone.
  if (guard_ && !stationary && !opt->terminal_pose && std::hypot(curr.vx, curr.vy) <= .05 &&
      std::hypot(curr.x - first.x, curr.y - first.y) < .03) {
    const double elapsed = (now - rclcpp::Time(opt->header.stamp, now.get_clock_type())).seconds();
    current_idx_float = std::max(current_idx_float, std::clamp(elapsed, 0., .1) / planner_dt);
  }
  if (opt->terminal_pose) {
    current_idx_float = 0.0;
  }
  if ((stationary || opt->terminal_pose) && has_tracked_ref && tracked_opt_traj_id == current_traj_id) {
    const double elapsed = (now - tracked_ref_time).seconds();
    if (elapsed >= 0.0) {
      current_idx_float = std::max(current_idx_float, tracked_ref_idx + elapsed / planner_dt);
    }
  }
  // Spatial nearest points can jump across a slow shoulder or back toward
  // sample zero. Keep guarded translation progress continuous so each issued
  // command stays within the existing permit's checked timing window.
  if (guard_ && !stationary && !opt->terminal_pose) {
    if (has_tracked_ref && tracked_opt_traj_id == current_traj_id)
      current_idx_float = std::clamp(current_idx_float, tracked_ref_idx, tracked_ref_idx + 1.0);
    else
      current_idx_float = std::min(current_idx_float, 2.0);
  }
  current_idx_float = std::min(current_idx_float, static_cast<double>(n_cmds - 1));

  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    tracked_ref_idx_ = current_idx_float;
    tracked_ref_time_ = now;
    tracked_opt_traj_id_ = current_traj_id;
    has_tracked_ref_ = true;
  }

  double current_traj_time = current_idx_float * planner_dt;

  // 让 MPC 始终去追踪未来一段时间的参考点，用于控制延迟补偿
  double control_delay = control_delay_compensation_;

  current_traj_time += control_delay;

  const int N = mpc_config_.horizon;
  const double mpc_dt = mpc_config_.dt;
  out_ref.clear();
  out_ref.reserve(static_cast<size_t>(N));

  for (int k = 0; k < N; ++k) {
    double target_time = current_traj_time + k * mpc_dt;
    double target_idx_float = target_time / planner_dt;

    if (target_idx_float < 0.0)
      target_idx_float = 0.0;
    if (target_idx_float > static_cast<double>(n_cmds - 1)) {
      target_idx_float = static_cast<double>(n_cmds - 1);
    }

    size_t target_idx = static_cast<size_t>(std::floor(target_idx_float));
    size_t next_idx = target_idx + 1;
    double alpha = target_idx_float - static_cast<double>(target_idx);

    ReferencePoint rp;
    if (next_idx < n_cmds) {
      // 二次前馈插值（泰勒展开），使用 P/V/A/J 进行插值，补偿控制延迟带来的误差。
      const double dt = std::max(0.0, std::min(planner_dt, alpha * planner_dt));
      const double dt2 = dt * dt;
      const double dt3 = dt2 * dt;

      const Eigen::Vector2d p_i(cmds[target_idx].position.x, cmds[target_idx].position.y);
      const Eigen::Vector2d v_i(cmds[target_idx].velocity.x, cmds[target_idx].velocity.y);
      const Eigen::Vector2d a_i(cmds[target_idx].acceleration.x, cmds[target_idx].acceleration.y);
      const Eigen::Vector2d j_i(cmds[target_idx].jerk.x, cmds[target_idx].jerk.y);

      rp.pos = p_i + v_i * dt + 0.5 * a_i * dt2 + (1.0 / 6.0) * j_i * dt3;
      rp.vel = v_i + a_i * dt + 0.5 * j_i * dt2;

      // 线性角度插值
      rp.yaw = interpolateYaw(cmds[target_idx].yaw, cmds[next_idx].yaw, alpha);
      rp.yaw_rate = interpolate(cmds[target_idx].yaw_dot, cmds[next_idx].yaw_dot, alpha);
    } else {
      const auto & p_end = cmds.back();
      rp.pos = Eigen::Vector2d(p_end.position.x, p_end.position.y);
      rp.vel = Eigen::Vector2d(0.0, 0.0);
      rp.yaw = p_end.yaw;
      rp.yaw_rate = 0.0;
    }
    out_ref.push_back(rp);
  }

  // 对参考序列的 yaw 进行连续性处理
  if (!out_ref.empty()) {
    double diff = out_ref[0].yaw - curr.yaw;
    // 将 diff 限制在 [-PI, PI]
    diff = std::atan2(std::sin(diff), std::cos(diff));
    out_ref[0].yaw = curr.yaw + diff;

    for (size_t i = 1; i < out_ref.size(); ++i) {
      double d_yaw = out_ref[i].yaw - out_ref[i - 1].yaw;
      d_yaw = std::atan2(std::sin(d_yaw), std::cos(d_yaw));
      out_ref[i].yaw = out_ref[i - 1].yaw + d_yaw;
    }
  }
  return true;
}

void MincoMpcController::applyGravityCompensation(
  const nav_msgs::msg::Odometry::SharedPtr & odom, double & vx, double & vy)
{
  if (!odom) {
    return;
  }

  tf2::Quaternion q;
  tf2::fromMsg(odom->pose.pose.orientation, q);

  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  // std::cout << "Original roll: " << roll << ", pitch: " << pitch << ", yaw: " << yaw << std::endl;
  const double true_roll = roll;
  constexpr double angle_threshold = 0.05;
  constexpr double k_gravity_x = 1.0;
  constexpr double k_gravity_y = 20.0;

  double body_comp_x = 0.0;
  double body_comp_y = 0.0;
  if (std::abs(pitch) > angle_threshold) {
    body_comp_x = k_gravity_x * std::sin(-pitch);
  }
  if (std::abs(true_roll) > angle_threshold) {
    body_comp_y = k_gravity_y * std::sin(std::abs(true_roll));
  }

  if (body_comp_x == 0.0 && body_comp_y == 0.0) {
    return;
  }

  const double global_comp_x = body_comp_x * std::cos(yaw) - body_comp_y * std::sin(yaw);
  const double global_comp_y = body_comp_x * std::sin(yaw) + body_comp_y * std::cos(yaw);

  vx += global_comp_x;
  vy += global_comp_y;

  vx = std::clamp(vx, mpc_config_.vx_min, mpc_config_.vx_max);
  vy = std::clamp(vy, mpc_config_.vy_min, mpc_config_.vy_max);
}

geometry_msgs::msg::TwistStamped MincoMpcController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  GoalChecker * goal_checker)
{
  const bool record_perf = mpc_perf_monitor_.detailedCsvEnabled();
  const auto cycle_start =
    record_perf ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
  auto node = node_.lock();

  const rclcpp::Time now = node->now();
  std::optional<MpcPerfSample> perf;
  if (record_perf) {
    perf.emplace();
    perf->stamp_ros = now.seconds();
    perf->stamp_steady_ns = MpcPerformanceMonitor::steadyNowNs();
  }
  OdomSample sampled;
  const auto & latest_odom = sampled.message;
  uint64_t reference_version;
  bool inputs_fresh;
  bool planning_failed;
  bool terminal_pose;
  double speed_limit;
  bool speed_limit_percentage;
  Eigen::Vector3d last_qp_control;
  Eigen::Vector3d qp_control = Eigen::Vector3d::Zero();
  Eigen::Vector3d applied_control;
  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    const auto sample_now = node->now();
    const bool simulated = node->get_clock()->ros_time_is_active();
    sampled = selectOdomLocked(sample_now, simulated);
    reference_version = reference_version_;
    inputs_fresh = inputsFreshLocked(sample_now, simulated, sampled);
    planning_failed = planning_failed_;
    terminal_pose = latest_opt_path_ && latest_opt_path_->terminal_pose;
    speed_limit = speed_limit_;
    speed_limit_percentage = speed_limit_percentage_;
    last_qp_control = last_qp_control_;
    applied_control = applied_control_;
  }
  if (planning_failed) {
    std::lock_guard<std::mutex> data_lock(data_mtx_);
    publishZeroCommand();
    throw NoValidControl("MincoPlanner gave up on the current goal");
  }
  auto finish = [&](geometry_msgs::msg::TwistStamped out_cmd, bool success, const std::string &) {
    uint32_t publishedId{};
    double publishedReference{}, publishedTime{}, publishedProgress{};
    // Serialize the final output with cancel()/BLOCK and reference replacement.
    // A cancellation during solve cannot be followed by an old nonzero command.
    {
      std::lock_guard<std::mutex> data_lock(data_mtx_);
      const auto finish_now = node->now();
      const bool simulated = node->get_clock()->ros_time_is_active();
      const double sampled_odom_age =
        latest_odom
          ? (finish_now - rclcpp::Time(latest_odom->header.stamp, finish_now.get_clock_type())).seconds()
          : std::numeric_limits<double>::infinity();
      if (!inputs_fresh || reference_version != reference_version_ ||
          !inputsFreshLocked(finish_now, simulated, selectOdomLocked(finish_now, simulated)) ||
          (sampled.fallback_epoch && (!simulated || sampled.fallback_epoch != odom_epoch_->load())) ||
          sampled_odom_age < 0.0 || sampled_odom_age > odom_timeout_sec_ ||
          (!simulated &&
            std::chrono::duration<double>(std::chrono::steady_clock::now() - sampled.received).count() >
              odom_timeout_sec_)) {
        out_cmd.twist = geometry_msgs::msg::Twist{};
        success = false;
      }
      if (success)
        applyTunnelCommandPolicy(out_cmd.twist);
      lastControlStamp_ = finish_now.seconds();
      const auto publish = [&](bool permitted) {
        if (!permitted) {
          success = false;
          out_cmd.twist = geometry_msgs::msg::Twist{};
          // A denied command already emits its own zero under the gate lock.
          writeZeroTwist();
          return;
        }
        last_qp_control_ = qp_control;
        applied_control_ =
          Eigen::Vector3d(out_cmd.twist.linear.x, out_cmd.twist.linear.y, out_cmd.twist.angular.z);
        if (cmd_vel_mpc_pub_)
          cmd_vel_mpc_pub_->publish(out_cmd.twist);
      };
      if (guard_ && success && latest_opt_path_ && !latest_opt_path_->cmds.empty()) {
        const auto id = latest_opt_path_->cmds.front().trajectory_id;
        guard_->publish(id,
          rclcpp::Time(latest_opt_path_->header.stamp).seconds(),
          lastControlStamp_,
          tracked_ref_idx_ / mpc_config_.planner_freq,
          out_cmd.twist.linear.x,
          out_cmd.twist.linear.y,
          publish,
          out_cmd.twist.angular.z);
        if (guardTrace_ && !success)
          RCLCPP_WARN(logger_,"[GuardState] permit denied t=%.4f id=%u",lastControlStamp_,id);
        if (guardTrace_ && success) {
          publishedId = id;
          publishedReference = rclcpp::Time(latest_opt_path_->header.stamp).seconds();
          publishedTime = lastControlStamp_;
          publishedProgress = tracked_ref_idx_ / mpc_config_.planner_freq;
        }
      } else {
        if (guard_)
          guard_->stop([&] {
            publish(false);
          });
        else
          publish(success);
      }
    }
    if (publishedId)
      RCLCPP_INFO(logger_,
        "[GuardCommand] t=%.6f id=%u reference=%.6f progress=%.6f vx=%.8f vy=%.8f wz=%.8f",
        publishedTime,
        publishedId,
        publishedReference,
        publishedProgress,
        out_cmd.twist.linear.x,
        out_cmd.twist.linear.y,
        out_cmd.twist.angular.z);
    if (perf) {
      perf->success = success;
      perf->cycle_time_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - cycle_start).count();
      if (last_mpc_perf_stamp_ns_ > 0 && perf->stamp_steady_ns > last_mpc_perf_stamp_ns_) {
        const double dt_sec = static_cast<double>(perf->stamp_steady_ns - last_mpc_perf_stamp_ns_) * 1.0e-9;
        if (dt_sec > 1.0e-9) {
          perf->controller_hz = 1.0 / dt_sec;
        }
      }
      last_mpc_perf_stamp_ns_ = perf->stamp_steady_ns;
      perf->cmd_vx = out_cmd.twist.linear.x;
      perf->cmd_vy = out_cmd.twist.linear.y;
      perf->cmd_wz = out_cmd.twist.angular.z;
      mpc_perf_monitor_.recordMpcSample(*perf);
    }
    return out_cmd;
  };

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = now;
  cmd.header.frame_id = global_frame_;

  // Evaluate the goal and the SE(2) model with the same physical chassis pose.
  auto chassisPose = pose.pose;
  State curr;
  curr.x = pose.pose.position.x;
  curr.y = pose.pose.position.y;
  curr.yaw = normalizeYaw(tf2::getYaw(pose.pose.orientation));
  if (latest_odom) {
    ros_interfaces::ChassisWorldState chassis;
    if (!latest_odom->header.frame_id.empty() && latest_odom->header.frame_id != global_frame_) {
      if (!tf_) {
        return finish(cmd, false, "ODOM_TRANSFORM_UNAVAILABLE");
      }
      try {
        const auto transform = tf_->lookupTransform(
          global_frame_, latest_odom->header.frame_id, rclcpp::Time(latest_odom->header.stamp));
        chassis = ros_interfaces::chassisStateInWorld(*latest_odom, transform);
      } catch (const tf2::TransformException &) {
        return finish(cmd, false, "ODOM_TRANSFORM_UNAVAILABLE");
      }
    } else {
      chassis = ros_interfaces::chassisStateInWorld(*latest_odom);
    }
    chassisPose = chassis.pose.pose;
    curr.x = chassis.pose.pose.position.x;
    curr.y = chassis.pose.pose.position.y;
    curr.yaw = normalizeYaw(chassis.yaw);
    curr.vx = chassis.linear.x;
    curr.vy = chassis.linear.y;
    curr.omega = chassis.yawRate;

    const double noise_threshold = 0.03;
    if (std::abs(curr.vx) < noise_threshold) {
      curr.vx = 0.0;
    }
    if (std::abs(curr.vy) < noise_threshold) {
      curr.vy = 0.0;
    }
    if (std::abs(curr.omega) < noise_threshold) {
      curr.omega = 0.0;
    }
  } else {
    curr.vx = 0.0;
    curr.vy = 0.0;
    curr.omega = 0.0;
  }

  if (!inputs_fresh) {
    return finish(cmd, false, "STALE_INPUT");
  }

  // Sync Nav2 success semantics: if GoalChecker says reached, output zero command immediately.
  if (goal_checker != nullptr) {
    geometry_msgs::msg::PoseStamped goal_pose;
    bool has_goal_pose = false;
    {
      std::lock_guard<std::mutex> lk(plan_mtx_);
      if (!global_plan_.poses.empty()) {
        goal_pose = global_plan_.poses.back();
        has_goal_pose = true;
      }
    }

    geometry_msgs::msg::PoseStamped transformed_goal;
    if (has_goal_pose && goalInPoseFrame(goal_pose, global_frame_, transformed_goal) &&
        goal_checker->isGoalReached(chassisPose, transformed_goal.pose, velocity)) {
      {
        std::lock_guard<std::mutex> lk(data_mtx_);
        has_tracked_ref_ = false;
        latest_opt_path_.reset();
        ++reference_version_;
      }
      cmd.twist.linear.x = 0.0;
      cmd.twist.linear.y = 0.0;
      cmd.twist.angular.z = 0.0;
      return finish(cmd, true, "NONE");
    }
  }

  if (control_delay_compensation_ > 1e-3) {
    curr.x += curr.vx * control_delay_compensation_;
    curr.y += curr.vy * control_delay_compensation_;
    curr.yaw += curr.omega * control_delay_compensation_;
    curr.yaw = normalizeYaw(curr.yaw);
  }

  // 2) 构造参考序列：优先 /opt_path
  std::vector<ReferencePoint> ref;
  bool ok_ref = buildReferenceFromOptPath(curr, ref);

  if (!ok_ref || !solver_) {
    // 无参考则输出 0
    cmd.twist.linear.x = 0.0;
    cmd.twist.linear.y = 0.0;
    cmd.twist.angular.z = 0.0;
    return finish(cmd, false, ok_ref ? "SOLVER_UNAVAILABLE" : "NO_REFERENCE");
  }
  if (perf && !ref.empty()) {
    perf->ref_vx = ref.front().vel.x();
    perf->ref_vy = ref.front().vel.y();
    perf->ref_wz = ref.front().yaw_rate;
  }

  // 3) 调用 MPC 求解（输出 global_frame_ 系速度，此处为 camera_init）
  Control u_global;
  std::vector<State> pred_states;
  const auto solve_start =
    record_perf ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
#ifdef MINCO_DEBUG
  auto t_start = std::chrono::high_resolution_clock::now();
#endif
  solver_->setLastControl(last_qp_control);
  bool success = solver_->solve(curr, ref, u_global, &pred_states);
  if (success) {
    qp_control = Eigen::Vector3d(u_global.vx, u_global.vy, u_global.omega);
  }
  if (perf) {
    perf->solve_time_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - solve_start).count();
  }

  publishVisualization(pred_states, curr);

#ifdef MINCO_DEBUG
  auto t_end = std::chrono::high_resolution_clock::now();
  if (success && !ref.empty()) {
    double dt_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();

    double plan_vx = u_global.vx;
    double plan_vy = u_global.vy;
    double ref_vx = ref[0].vel.x();
    double ref_vy = ref[0].vel.y();
    double v_err_x = plan_vx - ref_vx;
    double v_err_y = plan_vy - ref_vy;

    double curr_x = curr.x;
    double curr_y = curr.y;
    double ref_x = ref[0].pos.x();
    double ref_y = ref[0].pos.y();
    double p_err_x = curr_x - ref_x;
    double p_err_y = curr_y - ref_y;

    custom_log::log_block(std::string("\033[34m[MincoMpc] "),
      NV(plan_vx),
      NV(plan_vy),
      NV(ref_vx),
      NV(ref_vy),
      NV(v_err_x),
      NV(v_err_y),
      NV(curr_x),
      NV(curr_y),
      NV(ref_x),
      NV(ref_y),
      NV(p_err_x),
      NV(p_err_y),
      NV(dt_ms));
  }
#endif

  if (!success) {
    std::cout << color_text::RED << "[MincoMpc] Solver Failed!" << color_text::RESET << std::endl;
    // Debug info for failure
    if (!ref.empty()) {
      std::cout << "[MincoMpc] Ref Size: " << ref.size() << std::endl;
      std::cout << "[MincoMpc] Curr: " << curr.x << ", " << curr.y << ", " << curr.yaw << std::endl;
      std::cout << "[MincoMpc] Ref[0]: " << ref[0].pos.x() << ", " << ref[0].pos.y() << ", " << ref[0].yaw
                << std::endl;
    }

    cmd.twist.linear.x = 0.0;
    cmd.twist.linear.y = 0.0;
    cmd.twist.angular.z = 0.0;
    return finish(cmd, false, "QP_FAILED");
  }

  // 5) 直接下发全局坐标系速度
  double vx_mpc = u_global.vx;
  double vy_mpc = u_global.vy;
  double wz = fixed_wz_;

  // 小陀螺模式：当启用时，始终输出固定的旋转速度，而不使用 MPC 输出的角速度。
  if (!use_small_gyro_mode_) {
    wz = std::min(mpc_config_.omega_max, std::max(mpc_config_.omega_min, u_global.omega));
  }

  if (terminal_pose && !use_small_gyro_mode_) {
    // Heading feedback must settle without the high-rate path-tracking turns
    // that are appropriate in transit. Keep the configured limits as bounds.
    wz = std::clamp(wz, std::max(-1.0, mpc_config_.omega_min), std::min(1.0, mpc_config_.omega_max));
    if (mpc_config_.use_acc_constraints) {
      // Enter the terminal speed envelope gradually when transit left us
      // spinning faster. A post-solve hard clamp must not bypass QP slew limits.
      wz = std::clamp(wz,
        applied_control.z() + mpc_config_.alpha_min * mpc_config_.dt,
        applied_control.z() + mpc_config_.alpha_max * mpc_config_.dt);
      wz = std::clamp(wz, mpc_config_.omega_min, mpc_config_.omega_max);
    }
  }

  double output_delay = 0.025;
  double phase_delay = curr.omega * output_delay;
  double cos_phase = std::cos(phase_delay);
  double sin_phase = std::sin(phase_delay);
  double vx = cos_phase * vx_mpc + sin_phase * vy_mpc;
  double vy = -sin_phase * vx_mpc + cos_phase * vy_mpc;
  // 5) 处理 Nav2 setSpeedLimit
  if (speed_limit > 1e-6) {
    const double v_norm = std::hypot(vx, vy);
    if (v_norm > 1e-6) {
      double scale = 1.0;
      if (speed_limit_percentage) {
        scale = std::clamp(speed_limit / 100.0, 0.0, 1.0);
      } else {
        scale = std::min(1.0, speed_limit / v_norm);
      }
      vx *= scale;
      vy *= scale;
    }
  }

  // 6) 死区截断
  const double deadzone = deadzone_speed_threshold_;
  if (std::hypot(vx, vy) < deadzone) {
    vx = 0.0;
    vy = 0.0;
  }
  // Terminal braking comes from the reference; only GoalChecker may declare arrival.
  cmd.twist.linear.x = vx;
  cmd.twist.linear.y = vy;
  cmd.twist.angular.z = wz;
  return finish(cmd, true, "NONE");
}

void MincoMpcController::publishVisualization(
  const std::vector<State> & pred_path, const State & curr_state)
{
  auto node = node_.lock();
  if (!node)
    return;

  rclcpp::Time now = node->now();

  // 1. 发布预测路径
  if (mpc_predict_path_pub_ && mpc_predict_path_pub_->get_subscription_count() > 0 && !pred_path.empty()) {
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = now;
    path_msg.header.frame_id = global_frame_;

    for (const auto & s : pred_path) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path_msg.header;
      ps.pose.position.x = s.x;
      ps.pose.position.y = s.y;
      ps.pose.position.z = 0.0;

      tf2::Quaternion q;
      q.setRPY(0, 0, s.yaw);
      ps.pose.orientation = tf2::toMsg(q);
      path_msg.poses.push_back(ps);
    }
    mpc_predict_path_pub_->publish(path_msg);
  }

  // 2. 发布实际路径
  geometry_msgs::msg::PoseStamped ps;
  ps.header.stamp = now;
  ps.header.frame_id = global_frame_;
  ps.pose.position.x = curr_state.x;
  ps.pose.position.y = curr_state.y;
  ps.pose.position.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0, 0, curr_state.yaw);
  ps.pose.orientation = tf2::toMsg(q);

  if (real_path_history_.empty()) {
    real_path_history_.push_back(ps);
  } else {
    const auto & last = real_path_history_.back();
    double dist =
      std::hypot(last.pose.position.x - ps.pose.position.x, last.pose.position.y - ps.pose.position.y);
    // 简单的距离过滤，避免原地不动时数据堆积
    if (dist > 0.02) {
      real_path_history_.push_back(ps);
    }
  }

  // 保持历史长度
  if (real_path_history_.size() > 5000) {
    size_t remove_count = real_path_history_.size() - 5000;
    real_path_history_.erase(real_path_history_.begin(), real_path_history_.begin() + remove_count);
  }

  if (mpc_real_path_pub_ && mpc_real_path_pub_->get_subscription_count() > 0) {
    // 降频发布：1.0 Hz
    if ((now - last_real_path_pub_time_).seconds() > 1.0) {
      nav_msgs::msg::Path path_msg;
      path_msg.header.stamp = now;
      path_msg.header.frame_id = global_frame_;
      // 如果历史太长，可以只发布最近的一部分，或者对历史进行下采样（本例直接发布全部，但频率低）
      path_msg.poses = real_path_history_;
      mpc_real_path_pub_->publish(path_msg);
      last_real_path_pub_time_ = now;
    }
  }
}

}  // namespace minco_controller
