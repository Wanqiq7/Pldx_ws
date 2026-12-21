#include "navi2/nav_executor_node.hpp"

#include "lifecycle_msgs/msg/state.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>

namespace navi2 {

namespace {

template <typename NodePtrT, typename T>
T declareOrGet(const NodePtrT & node, const std::string & name, const T & default_value)
{
  if (!node->has_parameter(name)) {
    node->declare_parameter(name, rclcpp::ParameterValue(default_value));
  }
  T value = default_value;
  node->get_parameter(name, value);
  return value;
}

bool parseFootprintMinRadius(const std::string & footprint_str, double & radius_out)
{
  // Parse simple JSON polygon [[x, y], [x, y], ...] and compute min vertex distance.
  std::vector<double> coords;
  std::string cleaned = footprint_str;
  for (char & c : cleaned) {
    if (c == '[' || c == ']' || c == ',') {
      c = ' ';
    }
  }
  std::istringstream ss(cleaned);
  double val = 0.0;
  while (ss >> val) {
    coords.push_back(val);
  }
  if (coords.size() < 6u || (coords.size() % 2u) != 0u) {
    return false;
  }
  double min_r = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < coords.size(); i += 2u) {
    min_r = std::min(min_r, std::hypot(coords[i], coords[i + 1u]));
  }
  if (!std::isfinite(min_r) || min_r <= 0.0) {
    return false;
  }
  radius_out = min_r;
  return true;
}

bool parseLocalizationStateString(const std::string & data,
  std::string & status_out,
  bool & pose_trusted_out,
  bool & reset_pending_out,
  uint64_t & epoch_out)
{
  bool found_pose_trusted = false;
  status_out = "UNKNOWN";
  pose_trusted_out = true;
  reset_pending_out = false;
  epoch_out = 0u;

  std::istringstream ss(data);
  std::string token;
  while (std::getline(ss, token, ';')) {
    const auto eq = token.find('=');
    if (eq == std::string::npos) {
      continue;
    }
    const std::string key = token.substr(0, eq);
    const std::string val = token.substr(eq + 1);
    if (key == "status") {
      status_out = val;
    } else if (key == "pose_trusted") {
      found_pose_trusted = true;
      pose_trusted_out = (val == "true" || val == "1");
    } else if (key == "reset_pending") {
      reset_pending_out = (val == "true" || val == "1");
    } else if (key == "epoch") {
      try {
        epoch_out = std::stoull(val);
      } catch (...) {
      }
    }
  }
  return found_pose_trusted;
}

}  // namespace

NavExecutorNode::NavExecutorNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("nav_executor", options)
{
  autostart_ = declareOrGet(this, "autostart", true);
}

NavExecutorNode::~NavExecutorNode()
{
  active_.store(false);
  if (control_timer_) {
    control_timer_->cancel();
  }
  if (controller_) {
    controller_->cleanup();
  }
  if (planner_) {
    planner_->cleanup();
  }
}

double NavExecutorNode::computeInscribedRadiusFromParams()
{
  const double robot_radius = declareOrGet(this, "prior_map.robot_radius", 0.20);
  const double footprint_padding = declareOrGet(this, "prior_map.footprint_padding", 0.0);
  const std::string footprint = declareOrGet(this, "prior_map.footprint", std::string{});
  double footprint_radius = 0.0;
  if (!footprint.empty() && parseFootprintMinRadius(footprint, footprint_radius)) {
    return std::max(0.0, footprint_radius + footprint_padding);
  }
  return std::max(0.0, robot_radius + footprint_padding);
}

NavExecutorNode::CallbackReturn NavExecutorNode::on_configure(const rclcpp_lifecycle::State &)
{
  global_frame_ = declareOrGet(this, "global_frame", std::string{"map"});
  odom_frame_ = declareOrGet(this, "odom_frame", std::string{"camera_init"});
  robot_base_frame_ = declareOrGet(this, "robot_base_frame", std::string{"base_link"});
  controller_frequency_ = declareOrGet(this, "controller_frequency", 100.0);
  waypoint_pass_radius_ = declareOrGet(this, "waypoint_pass_radius", 0.50);
  transform_tolerance_ = declareOrGet(this, "transform_tolerance", 0.2);
  publish_cmd_vel_nav_ = declareOrGet(this, "publish_cmd_vel_nav", true);
  goal_pose_topic_ = declareOrGet(this, "goal_pose_topic", std::string{"/goal_pose"});
  goal_update_topic_ = declareOrGet(this, "goal_update_topic", std::string{"goal_update"});
  speed_limit_topic_ = declareOrGet(this, "speed_limit_topic", std::string{"/speed_limit"});
  localization_guard_enabled_ = declareOrGet(this, "localization_guard.enable", true);
  localization_state_topic_ = declareOrGet(
    this, "localization_guard.state_topic", std::string{"/gicp_relocalization_node/localization_state"});
  localization_resume_delay_sec_ =
    std::max(0.0, declareOrGet(this, "localization_guard.resume_delay_sec", 0.4));
  planner_prefix_ = declareOrGet(this, "planner_prefix", std::string{"planner"});
  controller_prefix_ = declareOrGet(this, "controller_prefix", std::string{"controller"});

  prior_map_yaml_ = declareOrGet(this, "prior_map.yaml_filename", std::string{});
  prior_map_robot_radius_ = computeInscribedRadiusFromParams();
  prior_map_inflation_radius_ = declareOrGet(this, "prior_map.inflation_radius", 0.80);
  prior_map_cost_scaling_factor_ = declareOrGet(this, "prior_map.cost_scaling_factor", 6.0);
  prior_map_track_unknown_ = declareOrGet(this, "prior_map.track_unknown_space", true);

  minco_controller::StoppedGoalCheckerConfig gc_cfg;
  gc_cfg.xy_goal_tolerance = declareOrGet(this, "goal_checker.xy_goal_tolerance", 0.1);
  gc_cfg.yaw_goal_tolerance = declareOrGet(this, "goal_checker.yaw_goal_tolerance", 0.1);
  gc_cfg.trans_stopped_velocity = declareOrGet(this, "goal_checker.trans_stopped_velocity", 0.1);
  gc_cfg.rot_stopped_velocity = declareOrGet(this, "goal_checker.rot_stopped_velocity", 0.1);
  gc_cfg.stateful = declareOrGet(this, "goal_checker.stateful", false);
  goal_checker_.setConfig(gc_cfg);

  ProgressCheckerConfig pc_cfg;
  pc_cfg.required_movement_radius = declareOrGet(this, "progress_checker.required_movement_radius", 0.1);
  pc_cfg.movement_time_allowance = declareOrGet(this, "progress_checker.movement_time_allowance", 1000.0);
  progress_checker_.configure(get_clock(), pc_cfg);

  if (!std::isfinite(controller_frequency_) || controller_frequency_ <= 0.0) {
    RCLCPP_ERROR(get_logger(), "Invalid controller_frequency=%.3f", controller_frequency_);
    return CallbackReturn::FAILURE;
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", map_qos);
  inflated_map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/global_costmap/costmap", map_qos);
  cmd_vel_nav_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_nav", 1);

  if (!prior_map_yaml_.empty()) {
    if (!loadPriorMap(prior_map_yaml_)) {
      return CallbackReturn::FAILURE;
    }
    publishPriorMaps();
  } else {
    RCLCPP_WARN(
      get_logger(), "[NavExecutor] prior_map.yaml_filename is empty; running without static prior map.");
  }

  load_map_srv_ = create_service<ros_interfaces::srv::LoadMap>("map_server/load_map",
    std::bind(&NavExecutorNode::handleLoadMap, this, std::placeholders::_1, std::placeholders::_2));

  auto self = shared_from_this();
  planner_ = std::make_unique<minco_planner::MincoPlanner>();
  planner_->configure(self, planner_prefix_, tf_buffer_, static_costmap_);

  controller_ = std::make_unique<minco_controller::MincoMpcController>();
  controller_->configure(self, controller_prefix_, tf_buffer_, odom_frame_, robot_base_frame_);

  goal_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(goal_pose_topic_,
    rclcpp::QoS(10),
    std::bind(&NavExecutorNode::onGoalPose, this, std::placeholders::_1));

  goal_update_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(goal_update_topic_,
    rclcpp::SystemDefaultsQoS(),
    std::bind(&NavExecutorNode::onGoalUpdate, this, std::placeholders::_1));

  speed_limit_sub_ = create_subscription<ros_interfaces::msg::SpeedLimit>(speed_limit_topic_,
    rclcpp::QoS(10),
    std::bind(&NavExecutorNode::onSpeedLimit, this, std::placeholders::_1));

  if (localization_guard_enabled_ && !localization_state_topic_.empty()) {
    auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    localization_state_sub_ = create_subscription<std_msgs::msg::String>(localization_state_topic_,
      state_qos,
      std::bind(&NavExecutorNode::onLocalizationState, this, std::placeholders::_1));
  }

  to_pose_server_ = rclcpp_action::create_server<NavigateToPose>(this,
    "navigate_to_pose",
    std::bind(&NavExecutorNode::handleToPoseGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&NavExecutorNode::handleToPoseCancel, this, std::placeholders::_1),
    std::bind(&NavExecutorNode::handleToPoseAccepted, this, std::placeholders::_1));

  through_poses_server_ = rclcpp_action::create_server<NavigateThroughPoses>(this,
    "navigate_through_poses",
    std::bind(&NavExecutorNode::handleThroughPosesGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&NavExecutorNode::handleThroughPosesCancel, this, std::placeholders::_1),
    std::bind(&NavExecutorNode::handleThroughPosesAccepted, this, std::placeholders::_1));

  follow_waypoints_server_ = rclcpp_action::create_server<FollowWaypoints>(this,
    "follow_waypoints",
    std::bind(
      &NavExecutorNode::handleFollowWaypointsGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&NavExecutorNode::handleFollowWaypointsCancel, this, std::placeholders::_1),
    std::bind(&NavExecutorNode::handleFollowWaypointsAccepted, this, std::placeholders::_1));

  control_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  const auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / controller_frequency_));
  control_timer_ =
    create_wall_timer(period_ns, std::bind(&NavExecutorNode::controlLoopTick, this), control_cb_group_);
  control_timer_->cancel();

  RCLCPP_INFO(get_logger(),
    "[NavExecutor] Configured standalone navigation (global_frame=%s, odom_frame=%s, base_frame=%s, "
    "freq=%.1f Hz, map=%s)",
    global_frame_.c_str(),
    odom_frame_.c_str(),
    robot_base_frame_.c_str(),
    controller_frequency_,
    prior_map_yaml_.empty() ? "<none>" : prior_map_yaml_.c_str());
  return CallbackReturn::SUCCESS;
}

NavExecutorNode::CallbackReturn NavExecutorNode::on_activate(const rclcpp_lifecycle::State &)
{
  if (planner_) {
    planner_->activate();
  }
  if (controller_) {
    controller_->activate();
  }
  publishPriorMaps();
  active_.store(true);
  if (control_timer_) {
    control_timer_->reset();
  }
  RCLCPP_INFO(get_logger(), "[NavExecutor] Activated");
  return CallbackReturn::SUCCESS;
}

NavExecutorNode::CallbackReturn NavExecutorNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_.store(false);
  if (control_timer_) {
    control_timer_->cancel();
  }
  {
    std::lock_guard<std::mutex> lock(task_mutex_);
    if (active_task_) {
      finishTaskLocked(false, true, NavigateToPose::Result::CANCELED, "NavExecutor deactivated");
    } else {
      stopMotionLocked();
    }
  }
  if (controller_) {
    controller_->deactivate();
  }
  if (planner_) {
    planner_->deactivate();
  }
  RCLCPP_INFO(get_logger(), "[NavExecutor] Deactivated");
  return CallbackReturn::SUCCESS;
}

NavExecutorNode::CallbackReturn NavExecutorNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  active_.store(false);
  if (control_timer_) {
    control_timer_->cancel();
    control_timer_.reset();
  }
  {
    std::lock_guard<std::mutex> lock(task_mutex_);
    active_task_.reset();
    has_localization_state_ = false;
    localization_pose_trusted_ = true;
    localization_reset_pending_ = false;
    localization_epoch_ = 0u;
    localization_status_ = "UNKNOWN";
    localization_paused_ = false;
    localization_resume_pending_ = false;
  }
  to_pose_server_.reset();
  through_poses_server_.reset();
  follow_waypoints_server_.reset();
  goal_pose_sub_.reset();
  goal_update_sub_.reset();
  speed_limit_sub_.reset();
  localization_state_sub_.reset();
  load_map_srv_.reset();
  if (controller_) {
    controller_->cleanup();
    controller_.reset();
  }
  if (planner_) {
    planner_->cleanup();
    planner_.reset();
  }
  cmd_vel_nav_pub_.reset();
  inflated_map_pub_.reset();
  map_pub_.reset();
  static_costmap_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  return CallbackReturn::SUCCESS;
}

NavExecutorNode::CallbackReturn NavExecutorNode::on_shutdown(const rclcpp_lifecycle::State & state)
{
  if (state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    on_deactivate(state);
  }
  return on_cleanup(state);
}

bool NavExecutorNode::loadPriorMap(const std::string & yaml_path)
{
  try {
    auto loaded = minco_planner::StaticPriorCostmap::loadFromYaml(yaml_path,
      prior_map_robot_radius_,
      prior_map_inflation_radius_,
      prior_map_cost_scaling_factor_,
      prior_map_track_unknown_);
    const auto prefix = planner_prefix_ + ".rog_map.projection.prior_map.";
    declareOrGet(this, prefix + "yaml_path", std::string{});
    declareOrGet(this, prefix + "pgm_path", std::string{});
    std::lock_guard<std::mutex> lock(task_mutex_);
    const auto result = set_parameters_atomically({rclcpp::Parameter("prior_map.yaml_filename", yaml_path),
      rclcpp::Parameter(prefix + "yaml_path", yaml_path),
      rclcpp::Parameter(prefix + "pgm_path", std::string{})});
    if (!result.successful) {
      throw std::runtime_error(result.reason);
    }
    if (planner_) {
      // A goal from the previous map may have a different physical meaning.
      if (active_task_) {
        finishTaskLocked(false, false, NavigateToPose::Result::PREEMPTED, "Prior map replaced");
      }
      planner_->setStaticGlobalMap(loaded);
    }
    static_costmap_ = std::move(loaded);
    prior_map_yaml_ = yaml_path;
    RCLCPP_INFO(get_logger(),
      "[NavExecutor] Loaded static prior map '%s' (%ux%u @ %.3fm, inscribed=%.3fm, inflation=%.3fm)",
      yaml_path.c_str(),
      static_costmap_->sizeX(),
      static_costmap_->sizeY(),
      static_costmap_->resolution(),
      prior_map_robot_radius_,
      prior_map_inflation_radius_);
    return true;
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      get_logger(), "[NavExecutor] Failed to load prior map '%s': %s", yaml_path.c_str(), ex.what());
    return false;
  }
}

void NavExecutorNode::publishPriorMaps()
{
  if (!static_costmap_) {
    return;
  }
  const auto stamp = now();
  if (map_pub_) {
    map_pub_->publish(static_costmap_->toRawOccupancyGrid(stamp, global_frame_));
  }
  if (inflated_map_pub_) {
    inflated_map_pub_->publish(static_costmap_->toInflatedOccupancyGrid(stamp, global_frame_));
  }
}

void NavExecutorNode::handleLoadMap(const std::shared_ptr<ros_interfaces::srv::LoadMap::Request> request,
  std::shared_ptr<ros_interfaces::srv::LoadMap::Response> response)
{
  if (!request || request->map_url.empty()) {
    response->result = ros_interfaces::srv::LoadMap::Response::RESULT_INVALID_MAP_METADATA;
    return;
  }
  if (!loadPriorMap(request->map_url)) {
    response->result = ros_interfaces::srv::LoadMap::Response::RESULT_MAP_DOES_NOT_EXIST;
    return;
  }
  publishPriorMaps();
  response->map = static_costmap_->toRawOccupancyGrid(now(), global_frame_);
  response->result = ros_interfaces::srv::LoadMap::Response::RESULT_SUCCESS;
}

void NavExecutorNode::onSpeedLimit(const ros_interfaces::msg::SpeedLimit::SharedPtr msg)
{
  if (!msg || !controller_) {
    return;
  }
  try {
    controller_->setSpeedLimit(msg->speed_limit, msg->percentage);
  } catch (const std::exception & ex) {
    RCLCPP_WARN(get_logger(), "[NavExecutor] Ignoring invalid speed limit: %s", ex.what());
  }
}

bool NavExecutorNode::isLocalizationUnsafeLocked() const
{
  if (!localization_guard_enabled_ || !has_localization_state_) {
    return false;
  }
  return !localization_pose_trusted_ || localization_reset_pending_ || localization_paused_;
}

void NavExecutorNode::onLocalizationState(const std_msgs::msg::String::SharedPtr msg)
{
  if (!msg || !localization_guard_enabled_) {
    return;
  }
  std::string status;
  bool pose_trusted = true;
  bool reset_pending = false;
  uint64_t epoch = 0u;
  if (!parseLocalizationStateString(msg->data, status, pose_trusted, reset_pending, epoch)) {
    return;
  }

  std::lock_guard<std::mutex> lock(task_mutex_);
  const bool prev_safe = !has_localization_state_ || (localization_pose_trusted_ && !localization_reset_pending_);
  const bool epoch_changed = has_localization_state_ && (epoch != localization_epoch_);
  has_localization_state_ = true;
  localization_status_ = status;
  localization_pose_trusted_ = pose_trusted;
  localization_reset_pending_ = reset_pending;
  localization_epoch_ = epoch;

  const bool now_safe = localization_pose_trusted_ && !localization_reset_pending_;
  if (!now_safe) {
    const bool first_pause = !localization_paused_ || prev_safe;
    localization_paused_ = true;
    localization_resume_pending_ = false;
    if (first_pause) {
      stopMotionLocked();
      RCLCPP_WARN(get_logger(),
        "[NavExecutor] Localization untrusted (status=%s, pose_trusted=%s, reset_pending=%s, epoch=%llu); "
        "braking%s",
        localization_status_.c_str(),
        localization_pose_trusted_ ? "true" : "false",
        localization_reset_pending_ ? "true" : "false",
        static_cast<unsigned long long>(localization_epoch_),
        active_task_ ? " and pausing active navigation task" : "");
    }
    return;
  }

  if (localization_paused_ || (epoch_changed && active_task_)) {
    if (!active_task_) {
      localization_paused_ = false;
      localization_resume_pending_ = false;
      return;
    }
    if (!localization_paused_) {
      stopMotionLocked();
    }
    const bool start_timer = !localization_resume_pending_ || epoch_changed;
    localization_paused_ = true;
    localization_resume_pending_ = true;
    if (start_timer) {
      localization_trusted_since_ = now();
      RCLCPP_INFO(get_logger(),
        "[NavExecutor] Localization trusted (status=%s, epoch=%llu); scheduling clean resume in %.2fs",
        localization_status_.c_str(),
        static_cast<unsigned long long>(localization_epoch_),
        localization_resume_delay_sec_);
    }
  }
}

void NavExecutorNode::onGoalPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!msg || !active_.load()) {
    return;
  }
  geometry_msgs::msg::PoseStamped normalized;
  if (!normalizePoseToGlobalFrame(*msg, normalized)) {
    return;
  }
  std::lock_guard<std::mutex> lock(task_mutex_);
  preemptExistingTaskLocked();
  ActiveTask task;
  task.type = TaskType::TOPIC_GOAL;
  task.waypoints = {normalized};
  task.current_index = 0u;
  task.start_time = now();
  task.last_feedback_time = task.start_time;
  active_task_ = std::move(task);
  goal_checker_.reset();
  progress_checker_.reset();
  if (isLocalizationUnsafeLocked()) {
    localization_paused_ = true;
    stopMotionLocked();
    RCLCPP_WARN(get_logger(),
      "[NavExecutor] Accepted /goal_pose (%.2f, %.2f) while localization=%s; holding until trusted",
      normalized.pose.position.x,
      normalized.pose.position.y,
      localization_status_.c_str());
  } else {
    submitWaypointToPlannerAndControllerLocked(active_task_->waypoints.front(), true);
    RCLCPP_INFO(get_logger(),
      "[NavExecutor] Accepted /goal_pose (%.2f, %.2f)",
      normalized.pose.position.x,
      normalized.pose.position.y);
  }
}

void NavExecutorNode::onGoalUpdate(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!msg || !active_.load()) {
    return;
  }
  // Match MincoGoalUpdater contract: ignore zero-timestamp updates.
  if (rclcpp::Time(msg->header.stamp).nanoseconds() == 0) {
    return;
  }
  geometry_msgs::msg::PoseStamped normalized;
  if (!normalizePoseToGlobalFrame(*msg, normalized)) {
    return;
  }
  std::lock_guard<std::mutex> lock(task_mutex_);
  if (!active_task_ ||
      (active_task_->type != TaskType::NAVIGATE_TO_POSE && active_task_->type != TaskType::TOPIC_GOAL)) {
    return;
  }
  active_task_->waypoints = {normalized};
  active_task_->current_index = 0u;
  goal_checker_.reset();
  if (!isLocalizationUnsafeLocked()) {
    submitWaypointToPlannerAndControllerLocked(normalized, false);
  }
}

rclcpp_action::GoalResponse NavExecutorNode::handleToPoseGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal> goal)
{
  if (!active_.load() || !goal) {
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse NavExecutorNode::handleToPoseCancel(
  std::shared_ptr<GoalHandleToPose> goal_handle)
{
  std::lock_guard<std::mutex> lock(task_mutex_);
  if (active_task_ && active_task_->to_pose_handle == goal_handle) {
    active_task_->cancel_requested = true;
    stopMotionLocked();
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

void NavExecutorNode::handleToPoseAccepted(std::shared_ptr<GoalHandleToPose> goal_handle)
{
  geometry_msgs::msg::PoseStamped normalized;
  if (!normalizePoseToGlobalFrame(goal_handle->get_goal()->pose, normalized)) {
    auto result = std::make_shared<NavigateToPose::Result>();
    result->error_code = NavigateToPose::Result::INVALID_GOAL;
    result->error_msg = "Failed to transform goal pose into global frame";
    goal_handle->abort(result);
    return;
  }
  std::lock_guard<std::mutex> lock(task_mutex_);
  preemptExistingTaskLocked();
  ActiveTask task;
  task.type = TaskType::NAVIGATE_TO_POSE;
  task.waypoints = {normalized};
  task.current_index = 0u;
  task.start_time = now();
  task.last_feedback_time = task.start_time;
  task.to_pose_handle = std::move(goal_handle);
  active_task_ = std::move(task);
  goal_checker_.reset();
  progress_checker_.reset();
  if (isLocalizationUnsafeLocked()) {
    localization_paused_ = true;
    stopMotionLocked();
  } else {
    submitWaypointToPlannerAndControllerLocked(active_task_->waypoints.front(), true);
  }
}

rclcpp_action::GoalResponse NavExecutorNode::handleThroughPosesGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateThroughPoses::Goal> goal)
{
  if (!active_.load() || !goal || goal->poses.empty()) {
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse NavExecutorNode::handleThroughPosesCancel(
  std::shared_ptr<GoalHandleThroughPoses> goal_handle)
{
  std::lock_guard<std::mutex> lock(task_mutex_);
  if (active_task_ && active_task_->through_poses_handle == goal_handle) {
    active_task_->cancel_requested = true;
    stopMotionLocked();
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

void NavExecutorNode::handleThroughPosesAccepted(std::shared_ptr<GoalHandleThroughPoses> goal_handle)
{
  std::vector<geometry_msgs::msg::PoseStamped> normalized_poses;
  normalized_poses.reserve(goal_handle->get_goal()->poses.size());
  for (const auto & pose : goal_handle->get_goal()->poses) {
    geometry_msgs::msg::PoseStamped normalized;
    if (!normalizePoseToGlobalFrame(pose, normalized)) {
      auto result = std::make_shared<NavigateThroughPoses::Result>();
      result->error_code = NavigateThroughPoses::Result::INVALID_GOAL;
      result->error_msg = "Failed to transform waypoint pose into global frame";
      goal_handle->abort(result);
      return;
    }
    normalized_poses.push_back(std::move(normalized));
  }
  std::lock_guard<std::mutex> lock(task_mutex_);
  preemptExistingTaskLocked();
  ActiveTask task;
  task.type = TaskType::NAVIGATE_THROUGH_POSES;
  task.waypoints = std::move(normalized_poses);
  task.current_index = 0u;
  task.start_time = now();
  task.last_feedback_time = task.start_time;
  task.through_poses_handle = std::move(goal_handle);
  active_task_ = std::move(task);
  goal_checker_.reset();
  progress_checker_.reset();
  if (isLocalizationUnsafeLocked()) {
    localization_paused_ = true;
    stopMotionLocked();
  } else {
    submitWaypointToPlannerAndControllerLocked(active_task_->waypoints.front(), true);
  }
}

rclcpp_action::GoalResponse NavExecutorNode::handleFollowWaypointsGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowWaypoints::Goal> goal)
{
  if (!active_.load() || !goal || goal->poses.empty()) {
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse NavExecutorNode::handleFollowWaypointsCancel(
  std::shared_ptr<GoalHandleFollowWaypoints> goal_handle)
{
  std::lock_guard<std::mutex> lock(task_mutex_);
  if (active_task_ && active_task_->follow_waypoints_handle == goal_handle) {
    active_task_->cancel_requested = true;
    stopMotionLocked();
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

void NavExecutorNode::handleFollowWaypointsAccepted(std::shared_ptr<GoalHandleFollowWaypoints> goal_handle)
{
  std::vector<geometry_msgs::msg::PoseStamped> normalized_poses;
  normalized_poses.reserve(goal_handle->get_goal()->poses.size());
  for (const auto & pose : goal_handle->get_goal()->poses) {
    geometry_msgs::msg::PoseStamped normalized;
    if (!normalizePoseToGlobalFrame(pose, normalized)) {
      auto result = std::make_shared<FollowWaypoints::Result>();
      result->error_code = FollowWaypoints::Result::INVALID_GOAL;
      result->error_msg = "Failed to transform waypoint pose into global frame";
      goal_handle->abort(result);
      return;
    }
    normalized_poses.push_back(std::move(normalized));
  }
  std::lock_guard<std::mutex> lock(task_mutex_);
  preemptExistingTaskLocked();
  ActiveTask task;
  task.type = TaskType::FOLLOW_WAYPOINTS;
  task.waypoints = std::move(normalized_poses);
  task.current_index = 0u;
  task.start_time = now();
  task.last_feedback_time = task.start_time;
  task.follow_waypoints_handle = std::move(goal_handle);
  active_task_ = std::move(task);
  goal_checker_.reset();
  progress_checker_.reset();
  if (isLocalizationUnsafeLocked()) {
    localization_paused_ = true;
    stopMotionLocked();
  } else {
    submitWaypointToPlannerAndControllerLocked(active_task_->waypoints.front(), true);
  }
}

bool NavExecutorNode::lookupRobotPose(geometry_msgs::msg::PoseStamped & pose_out) const
{
  if (!tf_buffer_) {
    return false;
  }
  try {
    const auto tf = tf_buffer_->lookupTransform(global_frame_, robot_base_frame_, tf2::TimePointZero);
    const auto now = get_clock()->now();
    const double age = (now - rclcpp::Time(tf.header.stamp, now.get_clock_type())).seconds();
    if (std::abs(age) > transform_tolerance_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "[NavExecutor] Rejecting chassis TF with age %.3f s", age);
      return false;
    }
    pose_out.header.stamp = tf.header.stamp;
    pose_out.header.frame_id = global_frame_;
    pose_out.pose.position.x = tf.transform.translation.x;
    pose_out.pose.position.y = tf.transform.translation.y;
    pose_out.pose.position.z = tf.transform.translation.z;
    pose_out.pose.orientation = tf.transform.rotation;
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(get_logger(),
      *get_clock(),
      2000,
      "[NavExecutor] Failed to lookup TF %s -> %s: %s",
      global_frame_.c_str(),
      robot_base_frame_.c_str(),
      ex.what());
    return false;
  }
}

bool NavExecutorNode::normalizePoseToGlobalFrame(
  const geometry_msgs::msg::PoseStamped & in, geometry_msgs::msg::PoseStamped & out) const
{
  out = in;
  if (out.header.frame_id.empty()) {
    out.header.frame_id = global_frame_;
    return true;
  }
  if (out.header.frame_id == global_frame_) {
    return true;
  }
  if (!tf_buffer_) {
    RCLCPP_ERROR(get_logger(),
      "[NavExecutor] Cannot transform goal from '%s' to '%s': TF buffer unavailable",
      in.header.frame_id.c_str(),
      global_frame_.c_str());
    return false;
  }
  try {
    geometry_msgs::msg::PoseStamped latest_in = in;
    latest_in.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    out = tf_buffer_->transform(latest_in, global_frame_, tf2::durationFromSec(transform_tolerance_));
    out.header.frame_id = global_frame_;
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(get_logger(),
      "[NavExecutor] Failed to transform goal from '%s' to '%s': %s",
      in.header.frame_id.c_str(),
      global_frame_.c_str(),
      ex.what());
    return false;
  }
}

void NavExecutorNode::submitWaypointToPlannerAndControllerLocked(
  const geometry_msgs::msg::PoseStamped & target_pose, bool reset_controller)
{
  if (!planner_ || !controller_) {
    return;
  }
  geometry_msgs::msg::PoseStamped start_pose;
  if (!lookupRobotPose(start_pose)) {
    start_pose = target_pose;
  }

  if (reset_controller) {
    planner_->setExecutionEnabled(false);
    controller_->reset();
  }

  nav_msgs::msg::Path plan = planner_->createPlan(start_pose, target_pose);
  if (plan.poses.empty()) {
    plan.header.stamp = now();
    plan.header.frame_id = global_frame_;
    plan.poses.push_back(start_pose);
    plan.poses.push_back(target_pose);
  }
  controller_->setPlan(plan);
  planner_->setExecutionEnabled(true);
}

void NavExecutorNode::preemptExistingTaskLocked()
{
  if (!active_task_) {
    return;
  }
  finishTaskLocked(false, true, NavigateToPose::Result::PREEMPTED, "Preempted by new goal");
}

void NavExecutorNode::stopMotionLocked()
{
  if (controller_) {
    controller_->reset();
  }
  if (planner_) {
    planner_->setExecutionEnabled(false);
    planner_->cancelGoal();
  }
  if (publish_cmd_vel_nav_ && cmd_vel_nav_pub_) {
    cmd_vel_nav_pub_->publish(geometry_msgs::msg::Twist{});
  }
}

void NavExecutorNode::finishTaskLocked(
  bool succeeded, bool canceled, uint16_t error_code, const std::string & reason)
{
  stopMotionLocked();
  if (!active_task_) {
    return;
  }
  ActiveTask finished = std::move(*active_task_);
  active_task_.reset();

  if (finished.type == TaskType::NAVIGATE_TO_POSE && finished.to_pose_handle) {
    auto result = std::make_shared<NavigateToPose::Result>();
    result->error_code = succeeded ? NavigateToPose::Result::NONE : error_code;
    result->error_msg = succeeded ? "" : reason;
    if (finished.to_pose_handle->is_active()) {
      if (succeeded) {
        finished.to_pose_handle->succeed(result);
      } else if (canceled && finished.to_pose_handle->is_canceling()) {
        finished.to_pose_handle->canceled(result);
      } else {
        finished.to_pose_handle->abort(result);
      }
    }
  } else if (finished.type == TaskType::NAVIGATE_THROUGH_POSES && finished.through_poses_handle) {
    auto result = std::make_shared<NavigateThroughPoses::Result>();
    result->error_code = succeeded ? NavigateThroughPoses::Result::NONE : error_code;
    result->error_msg = succeeded ? "" : reason;
    if (finished.through_poses_handle->is_active()) {
      if (succeeded) {
        finished.through_poses_handle->succeed(result);
      } else if (canceled && finished.through_poses_handle->is_canceling()) {
        finished.through_poses_handle->canceled(result);
      } else {
        finished.through_poses_handle->abort(result);
      }
    }
  } else if (finished.type == TaskType::FOLLOW_WAYPOINTS && finished.follow_waypoints_handle) {
    auto result = std::make_shared<FollowWaypoints::Result>();
    result->missed_waypoints = finished.missed_waypoints;
    result->error_code = succeeded ? FollowWaypoints::Result::NONE : error_code;
    result->error_msg = succeeded ? "" : reason;
    if (finished.follow_waypoints_handle->is_active()) {
      if (succeeded) {
        finished.follow_waypoints_handle->succeed(result);
      } else if (canceled && finished.follow_waypoints_handle->is_canceling()) {
        finished.follow_waypoints_handle->canceled(result);
      } else {
        finished.follow_waypoints_handle->abort(result);
      }
    }
  }

  RCLCPP_INFO(get_logger(),
    "[NavExecutor] Task finished (succeeded=%s, canceled=%s, error_code=%u): %s",
    succeeded ? "true" : "false",
    canceled ? "true" : "false",
    static_cast<unsigned int>(succeeded ? 0u : error_code),
    reason.c_str());
}

void NavExecutorNode::publishFeedbackLocked(
  const geometry_msgs::msg::PoseStamped & robot_pose, const geometry_msgs::msg::PoseStamped & final_goal)
{
  if (!active_task_) {
    return;
  }
  const auto current_time = now();
  if ((current_time - active_task_->last_feedback_time).seconds() < 0.2) {
    return;
  }
  active_task_->last_feedback_time = current_time;
  const double dist = std::hypot(robot_pose.pose.position.x - final_goal.pose.position.x,
    robot_pose.pose.position.y - final_goal.pose.position.y);
  const auto elapsed = current_time - active_task_->start_time;

  if (active_task_->type == TaskType::NAVIGATE_TO_POSE && active_task_->to_pose_handle &&
      active_task_->to_pose_handle->is_active()) {
    auto feedback = std::make_shared<NavigateToPose::Feedback>();
    feedback->current_pose = robot_pose;
    feedback->distance_remaining = static_cast<float>(dist);
    feedback->navigation_time = elapsed;
    active_task_->to_pose_handle->publish_feedback(feedback);
  } else if (active_task_->type == TaskType::NAVIGATE_THROUGH_POSES && active_task_->through_poses_handle &&
             active_task_->through_poses_handle->is_active()) {
    auto feedback = std::make_shared<NavigateThroughPoses::Feedback>();
    feedback->current_pose = robot_pose;
    feedback->distance_remaining = static_cast<float>(dist);
    feedback->navigation_time = elapsed;
    feedback->number_of_poses_remaining =
      static_cast<int16_t>(active_task_->waypoints.size() - active_task_->current_index);
    active_task_->through_poses_handle->publish_feedback(feedback);
  } else if (active_task_->type == TaskType::FOLLOW_WAYPOINTS && active_task_->follow_waypoints_handle &&
             active_task_->follow_waypoints_handle->is_active()) {
    auto feedback = std::make_shared<FollowWaypoints::Feedback>();
    feedback->current_waypoint = static_cast<uint32_t>(active_task_->current_index);
    active_task_->follow_waypoints_handle->publish_feedback(feedback);
  }
}

void NavExecutorNode::controlLoopTick()
{
  if (!active_.load()) {
    return;
  }
  std::lock_guard<std::mutex> lock(task_mutex_);
  if (!active_task_ || !controller_ || !planner_) {
    return;
  }

  if (active_task_->cancel_requested) {
    finishTaskLocked(false, true, NavigateToPose::Result::CANCELED, "Canceled");
    return;
  }

  if (localization_guard_enabled_ && has_localization_state_) {
    if (!localization_pose_trusted_ || localization_reset_pending_) {
      if (!localization_paused_) {
        localization_paused_ = true;
        localization_resume_pending_ = false;
        stopMotionLocked();
      } else if (publish_cmd_vel_nav_ && cmd_vel_nav_pub_) {
        cmd_vel_nav_pub_->publish(geometry_msgs::msg::Twist{});
      }
      return;
    }

    if (localization_paused_) {
      if (!localization_resume_pending_) {
        localization_resume_pending_ = true;
        localization_trusted_since_ = now();
      }
      if ((now() - localization_trusted_since_).seconds() < localization_resume_delay_sec_) {
        if (publish_cmd_vel_nav_ && cmd_vel_nav_pub_) {
          cmd_vel_nav_pub_->publish(geometry_msgs::msg::Twist{});
        }
        return;
      }
      geometry_msgs::msg::PoseStamped resumed_pose;
      if (!lookupRobotPose(resumed_pose)) {
        return;
      }
      localization_paused_ = false;
      localization_resume_pending_ = false;
      goal_checker_.reset();
      progress_checker_.reset();
      submitWaypointToPlannerAndControllerLocked(
        active_task_->waypoints[active_task_->current_index], true);
      RCLCPP_INFO(get_logger(),
        "[NavExecutor] Resumed active navigation after localization recovery (status=%s, epoch=%llu)",
        localization_status_.c_str(),
        static_cast<unsigned long long>(localization_epoch_));
      return;
    }
  }

  if (planner_->guarding() && planner_->hasGoalFailed()) {
    finishTaskLocked(false, false, NavigateToPose::Result::NO_VALID_CONTROL, "Dynamic guard timeout");
    return;
  }
  geometry_msgs::msg::PoseStamped robot_pose;
  nav_msgs::msg::Odometry odom;
  if (!lookupRobotPose(robot_pose) || !controller_->getLatestOdom(odom)) {
    controller_->stopForMissingState();
    if (publish_cmd_vel_nav_ && cmd_vel_nav_pub_) {
      cmd_vel_nav_pub_->publish(geometry_msgs::msg::Twist{});
    }
    return;
  }

  const auto & chassis_twist = odom.twist.twist;
  const bool advance = planner_->mayAdvanceWaypoint();

  // Advance intermediate waypoints for ordered waypoint navigation (NavigateThroughPoses).
  if (advance && active_task_->type == TaskType::NAVIGATE_THROUGH_POSES &&
      active_task_->current_index + 1u < active_task_->waypoints.size()) {
    bool advanced = false;
    while (active_task_->current_index + 1u < active_task_->waypoints.size()) {
      const auto & wp = active_task_->waypoints[active_task_->current_index];
      const double dist = std::hypot(
        robot_pose.pose.position.x - wp.pose.position.x, robot_pose.pose.position.y - wp.pose.position.y);
      if (dist <= waypoint_pass_radius_) {
        ++active_task_->current_index;
        advanced = true;
      } else {
        break;
      }
    }
    if (advanced) {
      submitWaypointToPlannerAndControllerLocked(
        active_task_->waypoints[active_task_->current_index], false);
    }
  }

  const bool is_final_waypoint = (active_task_->current_index + 1u >= active_task_->waypoints.size());
  const auto & active_goal = active_task_->waypoints[active_task_->current_index];

  // For FollowWaypoints, require goal arrival at each waypoint before advancing.
  if (advance && active_task_->type == TaskType::FOLLOW_WAYPOINTS && !is_final_waypoint &&
      goal_checker_.isGoalReached(robot_pose.pose, active_goal.pose, chassis_twist)) {
    ++active_task_->current_index;
    goal_checker_.reset();
    progress_checker_.reset();
    submitWaypointToPlannerAndControllerLocked(active_task_->waypoints[active_task_->current_index], false);
  }

  const bool on_last = (active_task_->current_index + 1u >= active_task_->waypoints.size());
  const auto & current_target = active_task_->waypoints[active_task_->current_index];

  if (advance && on_last &&
      goal_checker_.isGoalReached(robot_pose.pose, current_target.pose, chassis_twist)) {
    finishTaskLocked(true, false, NavigateToPose::Result::NONE, "Goal reached");
    return;
  }

  if (!advance) {
    progress_checker_.reset();
  } else if (!progress_checker_.check(robot_pose)) {
    finishTaskLocked(
      false, false, NavigateToPose::Result::FAILED_TO_MAKE_PROGRESS, "Failed to make progress");
    return;
  }

  try {
    // This action owns arrival. A second check against newer MPC odometry
    // could clear the reference before the action sees the same pose.
    const auto cmd = controller_->computeVelocityCommands(robot_pose, chassis_twist, nullptr);
    if (publish_cmd_vel_nav_ && cmd_vel_nav_pub_) {
      cmd_vel_nav_pub_->publish(cmd.twist);
    }
  } catch (const minco_controller::NoValidControl & ex) {
    finishTaskLocked(false, false, NavigateToPose::Result::NO_VALID_CONTROL, ex.what());
    return;
  } catch (const std::exception & ex) {
    finishTaskLocked(false, false, NavigateToPose::Result::UNKNOWN, ex.what());
    return;
  }

  publishFeedbackLocked(robot_pose, active_task_->waypoints.back());
}

}  // namespace navi2
