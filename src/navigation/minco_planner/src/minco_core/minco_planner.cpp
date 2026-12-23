#include "minco_core/components/velocity_field.hpp"
// Corresponding header
#include "components/grid_line.hpp"
#include "minco_core/components/dynamic_guard.hpp"
#include "minco_core/minco_planner.hpp"
#include "minco_core/planning_deadline.hpp"

// Project
#include "rog_map/map_registry.hpp"
#include "rog_map_ros/rog_map_ros2.hpp"
#include "traj_opt/dynamic_risk.hpp"
#include "velocity_field_visualizer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <optional>

namespace minco_planner {

namespace {

double headOnClosingSpeed(const DBSCANCluster::Track & track,
  const Eigen::Vector2d & target_pos,
  const Eigen::Vector2d & ego_pos_field,
  const Eigen::Vector2d & ego_vel_field)
{
  const double speed = track.velocity.norm();
  const Eigen::Vector2d to_ego = ego_pos_field - target_pos;
  const double dist = to_ego.norm();
  if (!track.confirmed || speed <= 0.15 || dist <= 1e-3) {
    return 0.0;
  }
  const Eigen::Vector2d forward = track.velocity / speed;
  const double head_on_proj = -ego_vel_field.dot(forward);
  const bool head_on = (to_ego / dist).dot(forward) > 0.50 && head_on_proj > 0.25;
  return head_on ? head_on_proj : 0.0;
}

// Build both maps from one decoded image. Static inflation must never be
// projected into the distance field as an additional physical obstacle.
rog_map::PriorMapData projectionPrior(const std::shared_ptr<rog_map::MapQueryInterface> & map)
{
  const auto grid = std::dynamic_pointer_cast<StaticPriorCostmap>(map);
  if (!grid) {
    throw std::invalid_argument("Prior fusion requires a static occupancy grid");
  }
  const auto raw = grid->toRawOccupancyGrid(builtin_interfaces::msg::Time{}, "map");
  rog_map::PriorMapData prior;
  prior.width = grid->sizeX();
  prior.height = grid->sizeY();
  prior.resolution = grid->resolution();
  prior.origin_x = grid->originX();
  prior.origin_y = grid->originY();
  prior.origin_yaw = grid->originYaw();
  prior.occupied.resize(raw.data.size());
  for (int y = 0; y < prior.height; ++y) {
    const auto row = raw.data.begin() + y * prior.width;
    std::transform(row,
      row + prior.width,
      prior.occupied.begin() + (prior.height - 1 - y) * prior.width,
      [](int8_t cell) {
        return cell == 100;
      });
  }
  prior.loaded = true;
  return prior;
}

template <typename NodePtrT>
void declareParameterIfNotDeclared(
  const NodePtrT & node, const std::string & param_name, const rclcpp::ParameterValue & default_value)
{
  if (!node->has_parameter(param_name)) {
    node->declare_parameter(param_name, default_value);
  }
}

}  // namespace

using namespace color_text;

MincoPlanner::MincoPlanner() : tf_(nullptr)
{
}

MincoPlanner::~MincoPlanner()
{
  cleanup();
}

void MincoPlanner::configureMincoPerfLogging(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & prefix)
{
  const std::string default_minco_csv_path = "/tmp/minco_perf_detailed.csv";

  declareParameterIfNotDeclared(
    node, prefix + "performance.enable", rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(
    node, prefix + "performance.print_enable", rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(
    node, prefix + "performance.detailed_csv_enable", rclcpp::ParameterValue(false));
  declareParameterIfNotDeclared(
    node, prefix + "performance.odom_sub_debug_enable", rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(
    node, prefix + "performance.print_period_sec", rclcpp::ParameterValue(1.0));
  declareParameterIfNotDeclared(
    node, prefix + "performance.csv_flush_every_n", rclcpp::ParameterValue(30));
  declareParameterIfNotDeclared(
    node, prefix + "performance.minco_csv_path", rclcpp::ParameterValue(default_minco_csv_path));
  declareParameterIfNotDeclared(
    node, prefix + "performance.run_id", rclcpp::ParameterValue(""));
  declareParameterIfNotDeclared(
    node, prefix + "performance.scenario", rclcpp::ParameterValue(""));
  declareParameterIfNotDeclared(
    node, prefix + "performance.variant", rclcpp::ParameterValue(""));
  declareParameterIfNotDeclared(
    node, prefix + "rog_map.performance.enable", rclcpp::ParameterValue(true));
  declareParameterIfNotDeclared(
    node, prefix + "rog_map.performance.detailed_csv_enable", rclcpp::ParameterValue(false));
  declareParameterIfNotDeclared(
    node, prefix + "rog_map.performance.minco_csv_path", rclcpp::ParameterValue(default_minco_csv_path));
  declareParameterIfNotDeclared(
    node, prefix + "rog_map.performance.run_id", rclcpp::ParameterValue(""));
  declareParameterIfNotDeclared(
    node, prefix + "rog_map.performance.scenario", rclcpp::ParameterValue(""));
  declareParameterIfNotDeclared(
    node, prefix + "rog_map.performance.variant", rclcpp::ParameterValue(""));

  bool performance_enable = true;
  bool print_enable = true;
  bool detailed_csv_enable = false;
  bool odom_sub_debug_enable = true;
  double print_period_sec = 1.0;
  int csv_flush_every_n = 30;
  std::string minco_csv_path = default_minco_csv_path;
  std::string run_id;
  std::string scenario;
  std::string variant;
  node->get_parameter(prefix + "performance.enable", performance_enable);
  node->get_parameter(prefix + "performance.print_enable", print_enable);
  node->get_parameter(prefix + "performance.detailed_csv_enable", detailed_csv_enable);
  node->get_parameter(prefix + "performance.odom_sub_debug_enable", odom_sub_debug_enable);
  node->get_parameter(prefix + "performance.print_period_sec", print_period_sec);
  node->get_parameter(prefix + "performance.csv_flush_every_n", csv_flush_every_n);
  node->get_parameter(prefix + "performance.minco_csv_path", minco_csv_path);
  node->get_parameter(prefix + "performance.run_id", run_id);
  node->get_parameter(prefix + "performance.scenario", scenario);
  node->get_parameter(prefix + "performance.variant", variant);
  if (!detailed_csv_enable) {
    node->get_parameter(prefix + "rog_map.performance.detailed_csv_enable", detailed_csv_enable);
  }
  if (performance_enable) {
    node->get_parameter(prefix + "rog_map.performance.enable", performance_enable);
  }
  if (minco_csv_path == default_minco_csv_path) {
    node->get_parameter(prefix + "rog_map.performance.minco_csv_path", minco_csv_path);
  }
  if (run_id.empty()) {
    node->get_parameter(prefix + "rog_map.performance.run_id", run_id);
  }
  if (scenario.empty()) {
    node->get_parameter(prefix + "rog_map.performance.scenario", scenario);
  }
  if (variant.empty()) {
    node->get_parameter(prefix + "rog_map.performance.variant", variant);
  }

  PlannerPerformanceConfig perf_cfg;
  perf_cfg.enable = performance_enable;
  perf_cfg.print_enable = print_enable;
  perf_cfg.detailed_csv_enable = detailed_csv_enable;
  perf_cfg.odom_sub_debug_enable = odom_sub_debug_enable;
  perf_cfg.detailed_csv_path = minco_csv_path;
  perf_cfg.run_id = run_id;
  perf_cfg.scenario = scenario;
  perf_cfg.variant = variant;
  perf_cfg.print_period_sec = print_period_sec;
  perf_cfg.csv_flush_every_n = csv_flush_every_n;

  planner_perf_monitor_.configure(perf_cfg, logger_);
}

bool MincoPlanner::configureRogMap(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & plugin_prefix)
{
  if (!node) {
    RCLCPP_ERROR(logger_, "[MincoPlanner] Cannot configure ROGMap without planner_server LifecycleNode.");
    return false;
  }

  rog_map::Config rog_cfg;
  try {
    rog_cfg.loadFromRosNode(node, plugin_prefix + "rog_map");
    auto prior = rog_cfg.prior_map_enable && static_global_map_ ? projectionPrior(static_global_map_)
                                                                : rog_map::PriorMapData{};
    rog_map_ros_ = std::make_shared<rog_map::ROGMapROS>(node, rog_cfg, tf_, std::move(prior));
    rog_query_raw_ = rog_map_ros_->queryInterface();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "[MincoPlanner] Failed to configure ROGMap: %s", e.what());
    rog_map_ros_.reset();
    rog_query_raw_.reset();
    map_.reset();
    if (rog_cfg.prior_map_enable) {
      throw;
    }
    return false;
  }

  if (!rog_query_raw_) {
    RCLCPP_ERROR(logger_, "[MincoPlanner] ROGMap queryInterface is null.");
    rog_map_ros_.reset();
    return false;
  }

  rog_map::MapRegistry::set(rog_query_raw_);
  RCLCPP_INFO(
    logger_, "[MincoPlanner] ROGMap is created inside MincoPlanner plugin and shared by pointer.");
  return true;
}

bool MincoPlanner::ensureMapAvailable()
{
  if (rog_query_raw_ || map_) {
    return true;
  }

  auto map = rog_map::MapRegistry::get();
  if (map) {
    rog_query_raw_ = map;
    if (!map_) {
      map_ = map;
    }
    return true;
  }

  auto node = node_.lock();
  if (node) {
    RCLCPP_ERROR_THROTTLE(logger_,
      *node->get_clock(),
      1000,
      "[MincoPlanner] MapQueryInterface unavailable: ROGMap was not created and MapRegistry is empty.");
  } else {
    RCLCPP_ERROR(logger_, "[MincoPlanner] MapQueryInterface unavailable.");
  }
  return false;
}

void MincoPlanner::rebuildModeDependentQueries()
{
  if (!mode_context_) {
    return;
  }

  mode_context_->rebuildQueries(rog_query_raw_, static_global_map_, tf_, logger_);
  map_ = mode_context_->dynamicQuery();

  if (global_path_searcher_) {
    global_path_searcher_->setQuery(mode_context_->globalQuery());
  }
  if (astar_planner_) {
    astar_planner_->setMap(mode_context_->globalQuery());
    astar_planner_->setESDFQuery(mode_context_->dynamicQuery());
  }
  if (smac_planner_) {
    smac_planner_->setMap(mode_context_->globalQuery());
    smac_planner_->setESDFQuery(mode_context_->dynamicQuery());
  }
  if (minco_optimizer_) {
    minco_optimizer_->setMap(mode_context_->dynamicQuery());
  }
  if (corridor_gen_) {
    corridor_gen_->setMap(mode_context_->dynamicQuery());
  }
  if (safety_checker_) {
    safety_checker_->setQuery(mode_context_->dynamicQuery());
    safety_checker_->setStaticQuery(
      std::dynamic_pointer_cast<StaticPriorCostmap>(mode_context_->globalQuery()));
  }

  RCLCPP_INFO(logger_, "[MincoPlanner] Rebuilt mode-dependent map queries after raw ROGMap update.");
}

void MincoPlanner::initPlannerMode(
  const std::string & planner_mode_param, const std::string & map_frame, const std::string & rog_frame)
{
  mode_params_.planner_mode = planner_mode_param;
  mode_params_.map_frame = map_frame.empty() ? "map" : map_frame;
  mode_params_.rog_frame = rog_frame.empty() ? "camera_init" : rog_frame;
  mode_params_.priormap_use_static_global_search = priormap_use_static_global_search_;
  mode_params_.priormap_clip_seed_by_rog_boundary = priormap_clip_seed_by_rog_boundary_;
  mode_params_.priormap_rog_boundary_margin = priormap_rog_boundary_margin_;
  mode_params_.priormap_rog_boundary_sample_step = priormap_rog_boundary_sample_step_;
  mode_params_.exploration_boundary_margin = exploration_boundary_margin_;
  mode_params_.exploration_boundary_sample_step = exploration_boundary_sample_step_;
  mode_params_.exploration_unknown_as_occupied = exploration_unknown_as_occupied_;
  mode_params_.exploration_prefer_goal_direction = exploration_prefer_goal_direction_;

  mode_context_ = std::make_unique<PlannerModeContext>();
  mode_context_->configure(mode_params_, rog_query_raw_, static_global_map_, tf_, logger_);

  planning_frame_ = mode_context_->planningFrame();
  output_frame_ = mode_context_->outputFrame();
  map_frame_ = mode_context_->mapFrame();
  rog_frame_ = mode_context_->rogFrame();
  global_frame_ = output_frame_;
  map_ = mode_context_->dynamicQuery();

  RCLCPP_INFO(logger_,
    "[MincoPlanner] planner_mode=%s",
    mode_context_->mode() == PlannerMode::PRIORMAP ? "PRIORMAP" : "EXPLORATION");
  RCLCPP_INFO(logger_,
    "[MincoPlanner] planning_frame=%s output_frame=%s rog_frame=%s",
    planning_frame_.c_str(),
    output_frame_.c_str(),
    rog_frame_.c_str());
  RCLCPP_INFO(logger_,
    "[MincoPlanner] global_search=%s dynamic_query=%s",
    mode_context_->mode() == PlannerMode::PRIORMAP ? "StaticPriorCostmap" : "ROGMapBoundaryAstar",
    mode_context_->mode() == PlannerMode::PRIORMAP ? "FrameAwareRogQuery" : "DirectRogQuery");
}

// -----------------------------------------------------------------------------
// 2) Lifecycle management
// -----------------------------------------------------------------------------

void MincoPlanner::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<rog_map::MapQueryInterface> static_global_map)
{
  node_ = parent;
  name_ = name;
  tf_ = tf;
  static_global_map_ = std::move(static_global_map);

  auto node = parent.lock();
  logger_ = node->get_logger();

  const std::string prefix = name_ + ".";
  configureMincoPerfLogging(node, prefix);

  // --- General config --------------------------------------------------------

  std::string planner_mode_param = "PRIORMAP";
  declareParameterIfNotDeclared(
    node, prefix + "planner_mode", rclcpp::ParameterValue(planner_mode_param));
  node->get_parameter(prefix + "planner_mode", planner_mode_param);

  std::string configured_map_frame = "map";
  std::string configured_rog_frame = "camera_init";
  declareParameterIfNotDeclared(
    node, prefix + "frames.map_frame", rclcpp::ParameterValue(configured_map_frame));
  declareParameterIfNotDeclared(
    node, prefix + "frames.rog_frame", rclcpp::ParameterValue(configured_rog_frame));
  node->get_parameter(prefix + "frames.map_frame", configured_map_frame);
  node->get_parameter(prefix + "frames.rog_frame", configured_rog_frame);

  declareParameterIfNotDeclared(
    node, prefix + "priormap.use_static_global_search", rclcpp::ParameterValue(true));
  node->get_parameter(prefix + "priormap.use_static_global_search", priormap_use_static_global_search_);

  declareParameterIfNotDeclared(
    node, prefix + "priormap.clip_seed_by_rog_boundary", rclcpp::ParameterValue(true));
  node->get_parameter(prefix + "priormap.clip_seed_by_rog_boundary", priormap_clip_seed_by_rog_boundary_);

  declareParameterIfNotDeclared(
    node, prefix + "priormap.rog_boundary_margin", rclcpp::ParameterValue(0.8));
  node->get_parameter(prefix + "priormap.rog_boundary_margin", priormap_rog_boundary_margin_);

  declareParameterIfNotDeclared(
    node, prefix + "priormap.rog_boundary_sample_step", rclcpp::ParameterValue(0.1));
  node->get_parameter(prefix + "priormap.rog_boundary_sample_step", priormap_rog_boundary_sample_step_);

  declareParameterIfNotDeclared(
    node, prefix + "exploration.boundary_margin", rclcpp::ParameterValue(0.8));
  node->get_parameter(prefix + "exploration.boundary_margin", exploration_boundary_margin_);

  declareParameterIfNotDeclared(
    node, prefix + "exploration.boundary_sample_step", rclcpp::ParameterValue(0.1));
  node->get_parameter(prefix + "exploration.boundary_sample_step", exploration_boundary_sample_step_);

  declareParameterIfNotDeclared(
    node, prefix + "exploration.unknown_as_occupied", rclcpp::ParameterValue(true));
  node->get_parameter(prefix + "exploration.unknown_as_occupied", exploration_unknown_as_occupied_);

  declareParameterIfNotDeclared(
    node, prefix + "exploration.prefer_goal_direction", rclcpp::ParameterValue(true));
  node->get_parameter(prefix + "exploration.prefer_goal_direction", exploration_prefer_goal_direction_);

  std::string configured_global_frame = "map";
  declareParameterIfNotDeclared(
    node, prefix + "global_frame", rclcpp::ParameterValue(configured_global_frame));
  node->get_parameter(prefix + "global_frame", configured_global_frame);
  global_frame_ = configured_global_frame;
  if (!configureRogMap(node, prefix)) {
    ensureMapAvailable();
  }

  declareParameterIfNotDeclared(node, prefix + "tolerance", rclcpp::ParameterValue(0.5));
  node->get_parameter(prefix + "tolerance", tolerance_);

  declareParameterIfNotDeclared(node, prefix + "use_smac", rclcpp::ParameterValue(false));
  node->get_parameter(prefix + "use_smac", use_smac_);

  declareParameterIfNotDeclared(
    node, prefix + "allow_unknown", rclcpp::ParameterValue(true));
  node->get_parameter(prefix + "allow_unknown", allow_unknown_);

  // Odometry topic
  std::string odom_topic = "/chassis/odom";
  declareParameterIfNotDeclared(
    node, prefix + "odom_topic", rclcpp::ParameterValue(odom_topic));
  node->get_parameter(prefix + "odom_topic", odom_topic);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.opt_freq", rclcpp::ParameterValue(20.0));
  node->get_parameter(prefix + "minco_optimizer.opt_freq", opt_freq_);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.lookahead_dist", rclcpp::ParameterValue(5.0));
  node->get_parameter(prefix + "minco_optimizer.lookahead_dist", lookahead_dist_);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.traj_goal_tolerance", rclcpp::ParameterValue(0.3));
  node->get_parameter(prefix + "minco_optimizer.traj_goal_tolerance", traj_goal_tolerance_);

  // --- Optimizer config ------------------------------------------------------

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.safe_dist", rclcpp::ParameterValue(0.3));
  node->get_parameter(prefix + "minco_optimizer.safe_dist", minco_config.safe_dist);

  double collision_dist = minco_config.safe_dist;
  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.collision_dist", rclcpp::ParameterValue(collision_dist));
  node->get_parameter(prefix + "minco_optimizer.collision_dist", collision_dist);
  if (!std::isfinite(collision_dist) || collision_dist < 0.) {
    throw std::invalid_argument("collision_dist must be finite and nonnegative");
  }
  mode_params_.collisionDistance = collision_dist;
  initPlannerMode(planner_mode_param, configured_map_frame, configured_rog_frame);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.max_velocity", rclcpp::ParameterValue(2.0));
  node->get_parameter(prefix + "minco_optimizer.max_velocity", minco_config.max_vel);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.max_acceleration", rclcpp::ParameterValue(4.0));
  node->get_parameter(prefix + "minco_optimizer.max_acceleration", minco_config.max_acc);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.turn_angle_deadzone", rclcpp::ParameterValue(0.174));
  node->get_parameter(prefix + "minco_optimizer.turn_angle_deadzone", minco_config.turn_angle_deadzone);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.turn_angle_saturation", rclcpp::ParameterValue(1.57));
  node->get_parameter(prefix + "minco_optimizer.turn_angle_saturation", minco_config.turn_angle_saturation);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.min_turn_vel", rclcpp::ParameterValue(1.0));
  node->get_parameter(prefix + "minco_optimizer.min_turn_vel", minco_config.min_turn_vel);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.decay_power", rclcpp::ParameterValue(2.0));
  node->get_parameter(prefix + "minco_optimizer.decay_power", minco_config.decay_power);

  double max_yaw_dot = 3.14;
  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.max_yaw_dot", rclcpp::ParameterValue(max_yaw_dot));
  node->get_parameter(prefix + "minco_optimizer.max_yaw_dot", max_yaw_dot);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.enable_yaw_opt", rclcpp::ParameterValue(true));
  node->get_parameter(prefix + "minco_optimizer.enable_yaw_opt", use_yaw_opt_);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.time_allocation_iters", rclcpp::ParameterValue(15));
  node->get_parameter(prefix + "minco_optimizer.time_allocation_iters", minco_config.time_allocation_iters);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.penalty_weight_time", rclcpp::ParameterValue(0.01));
  node->get_parameter(prefix + "minco_optimizer.penalty_weight_time", minco_config.rho);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.smooth_eps", rclcpp::ParameterValue(0.01));
  node->get_parameter(prefix + "minco_optimizer.smooth_eps", minco_config.smooth_eps);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.integral_res", rclcpp::ParameterValue(16));
  node->get_parameter(prefix + "minco_optimizer.integral_res", minco_config.integral_res);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.opt_accuracy", rclcpp::ParameterValue(1.0e-4));
  node->get_parameter(prefix + "minco_optimizer.opt_accuracy", minco_config.opt_accuracy);

  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.print_optimizer_log", rclcpp::ParameterValue(true));
  node->get_parameter(prefix + "minco_optimizer.print_optimizer_log", minco_config.print_optimizer_log);

  double penalty_weight_pos = 0.0;
  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.penalty_weight_pos", rclcpp::ParameterValue(1000.0));
  node->get_parameter(prefix + "minco_optimizer.penalty_weight_pos", penalty_weight_pos);

  double penalty_weight_vel = 0.0;
  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.penalty_weight_vel", rclcpp::ParameterValue(1000.0));
  node->get_parameter(prefix + "minco_optimizer.penalty_weight_vel", penalty_weight_vel);

  double penalty_weight_acc = 0.0;
  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.penalty_weight_acc", rclcpp::ParameterValue(10000.0));
  node->get_parameter(prefix + "minco_optimizer.penalty_weight_acc", penalty_weight_acc);

  double penalty_weight_att = 0.0;
  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.penalty_weight_att", rclcpp::ParameterValue(1000.0));
  node->get_parameter(prefix + "minco_optimizer.penalty_weight_att", penalty_weight_att);

  double penalty_weight_time_barrier = 0.0;
  declareParameterIfNotDeclared(
    node, prefix + "minco_optimizer.penalty_weight_time_barrier", rclcpp::ParameterValue(100.0));
  node->get_parameter(prefix + "minco_optimizer.penalty_weight_time_barrier", penalty_weight_time_barrier);

  minco_config.penaltyWeights.resize(5);
  minco_config.penaltyWeights(0) = penalty_weight_pos;
  minco_config.penaltyWeights(1) = penalty_weight_vel;
  minco_config.penaltyWeights(2) = penalty_weight_acc;
  minco_config.penaltyWeights(3) = penalty_weight_att;
  minco_config.penaltyWeights(4) = penalty_weight_time_barrier;

  configureGuard(node, prefix, collision_dist);
  declareParameterIfNotDeclared(
    node, prefix + "dynamic_avoidance.visualize", rclcpp::ParameterValue(true));
  if (guarding()) {
    const auto cfg = rog_map_ros_->getMapConfig();
  }
  if (dynamic_guard_) {
    rog_map_ros_->setForegroundObserver([guard = dynamic_guard_](rog_map::ForegroundObservation obs) {
      guard->observe(std::move(obs));
    });
  }

  minco_config.magnitudeBounds.resize(3);
  minco_config.magnitudeBounds(0) = minco_config.safe_dist;
  minco_config.magnitudeBounds(1) = minco_config.max_vel;
  minco_config.magnitudeBounds(2) = minco_config.max_acc;

  // --- Corridor config -------------------------------------------------------

  double corridor_robot_radius = 0.4;
  declareParameterIfNotDeclared(
    node, prefix + "corridor.robot_radius", rclcpp::ParameterValue(corridor_robot_radius));
  node->get_parameter(prefix + "corridor.robot_radius", corridor_robot_radius);

  double corridor_extra_margin = 0.15;
  declareParameterIfNotDeclared(
    node, prefix + "corridor.extra_margin", rclcpp::ParameterValue(corridor_extra_margin));
  node->get_parameter(prefix + "corridor.extra_margin", corridor_extra_margin);

  // --- Recovery server config -----------------------------------------------

  declareParameterIfNotDeclared(
    node, prefix + "recovery_server.fail_threshold", rclcpp::ParameterValue(3));
  node->get_parameter(prefix + "recovery_server.fail_threshold", recovery_server_config_.fail_threshold);

  declareParameterIfNotDeclared(
    node, prefix + "recovery_server.cooldown_sec", rclcpp::ParameterValue(2.0));
  node->get_parameter(prefix + "recovery_server.cooldown_sec", recovery_server_config_.cooldown_sec);

  declareParameterIfNotDeclared(
    node, prefix + "recovery_server.recovery_window_sec", rclcpp::ParameterValue(3.0));
  node->get_parameter(
    prefix + "recovery_server.recovery_window_sec", recovery_server_config_.recovery_window_sec);

  declareParameterIfNotDeclared(
    node, prefix + "recovery_server.escape_speed", rclcpp::ParameterValue(0.4));
  node->get_parameter(prefix + "recovery_server.escape_speed", recovery_server_config_.escape_speed);

  declareParameterIfNotDeclared(
    node, prefix + "recovery_server.max_attempts", rclcpp::ParameterValue(3));
  node->get_parameter(prefix + "recovery_server.max_attempts", recovery_server_config_.max_attempts);

  declareParameterIfNotDeclared(
    node, prefix + "scheduling.planning_budget_sec", rclcpp::ParameterValue(0.5));
  declareParameterIfNotDeclared(
    node, prefix + "scheduling.safety_budget_sec", rclcpp::ParameterValue(0.005));
  declareParameterIfNotDeclared(
    node, prefix + "scheduling.control_budget_sec", rclcpp::ParameterValue(0.005));
  node->get_parameter(prefix + "scheduling.control_budget_sec", control_budget_sec_);
  node->get_parameter(prefix + "scheduling.planning_budget_sec", planning_budget_sec_);
  node->get_parameter(prefix + "scheduling.safety_budget_sec", safety_budget_sec_);
  declareParameterIfNotDeclared(
    node, prefix + "scheduling.failure_cooldown_sec", rclcpp::ParameterValue(0.05));
  node->get_parameter(prefix + "scheduling.failure_cooldown_sec", failure_cooldown_sec_);
  if (!std::isfinite(planning_budget_sec_) || planning_budget_sec_ <= 0.0 ||
      !std::isfinite(safety_budget_sec_) || safety_budget_sec_ <= 0.0 || safety_budget_sec_ >= 0.05 ||
      !std::isfinite(control_budget_sec_) || control_budget_sec_ <= 0.0 || control_budget_sec_ >= 0.05) {
    throw std::invalid_argument(
      "Planning budget must be positive; control/safety budgets must be in (0, 0.05)s");
  }
  if (!std::isfinite(failure_cooldown_sec_) || failure_cooldown_sec_ < 0.0) {
    throw std::invalid_argument("Failure cooldown must be finite and non-negative");
  }

  // --- Components / publishers / timers -------------------------------------

  const auto global_query = mode_context_ ? mode_context_->globalQuery() : nullptr;
  const auto dynamic_query = mode_context_ ? mode_context_->dynamicQuery() : nullptr;
  const unsigned int init_size_x = global_query ? global_query->sizeX() : 1U;
  const unsigned int init_size_y = global_query ? global_query->sizeY() : 1U;
  astar_planner_ = std::make_unique<Astar>(init_size_x, init_size_y);
  astar_planner_->setMap(global_query);
  astar_planner_->setESDFQuery(dynamic_query);
  astar_planner_->setCollisionDistance(collision_dist);

  if (use_smac_) {
    smac_planner_ = std::make_unique<minco_planner::smac::SmacPlanner2DSimple>();
    smac_planner_->configure(node, prefix);
    smac_planner_->setParameters(allow_unknown_, 1000000, tolerance_);
    smac_planner_->setMap(global_query);
    smac_planner_->setESDFQuery(dynamic_query);
    smac_planner_->setCollisionDistance(collision_dist);
  }

  global_path_searcher_ = std::make_unique<GlobalPathSearcher>();
  global_path_searcher_->configure(
    tf_, astar_planner_.get(), smac_planner_.get(), use_smac_, allow_unknown_, tolerance_, logger_);
  global_path_searcher_->setQuery(global_query);

  local_path_processor_ = std::make_unique<LocalPathProcessor>();
  local_path_processor_->configure(
    lookahead_dist_, minco_config.max_vel, minco_config.max_acc, traj_goal_tolerance_, logger_);

  safety_checker_ = std::make_unique<TrajectorySafetyChecker>();
  safety_checker_->configure(collision_dist, 0.05, logger_);
  safety_checker_->setQuery(dynamic_query);
  safety_checker_->setStaticQuery(std::dynamic_pointer_cast<StaticPriorCostmap>(global_query));

  opt_path_pub_ = node->create_publisher<ros_interfaces::msg::MpcPositionCommand>(
    "/opt_path", rclcpp::QoS(rclcpp::KeepLast(1)));

  backup_path_pub_ = node->create_publisher<ros_interfaces::msg::MpcPositionCommand>(
    "/backup_path", rclcpp::QoS(rclcpp::KeepLast(1)));

  auto odom_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
  odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(odom_topic,
    odom_qos,
    [this, guard = dynamic_guard_, frame = rog_frame_](const nav_msgs::msg::Odometry::SharedPtr msg) {
      if (!msg) {
        return;
      }

      auto node = node_.lock();
      if (node) {
        planner_perf_monitor_.recordOdomCallback(node->now(), msg->header.stamp);
      }

      {
        std::lock_guard<std::mutex> lk(odom_mutex_);
        if (guard) {
          if (msg->header.frame_id != frame) {
            guard->reset();
            if (guard->config.enforce) {
              has_latest_odom_ = false;
              return;
            }
          } else {
            const auto state = ros_interfaces::chassisStateInWorld(*msg);
            const auto & p = state.pose.pose.position;
            guard->chassis(rclcpp::Time(msg->header.stamp).seconds(),
              Eigen::Vector3d(p.x, p.y, p.z).cast<float>(),
              {state.linear.x, state.linear.y});
          }
        }
        latest_odom_ = *msg;
        has_latest_odom_ = true;
      }
    });

  visualizer_ = std::make_unique<Visualizer>();
  visualizer_->configure(parent, output_frame_);

  minco_optimizer_ = std::make_unique<MincoOptimizer>(minco_config);
  minco_optimizer_->setMap(mode_context_ ? mode_context_->dynamicQuery() : nullptr);

  corridor_gen_ = std::make_shared<SimpleCorridorGenerator>();
  corridor_gen_->setMap(mode_context_ ? mode_context_->dynamicQuery() : nullptr);
  corridor_gen_->setSafetyMargins(corridor_robot_radius, corridor_extra_margin);

  backup_opt_ = std::make_unique<traj_opt::BackupTrajOpt>();
  yaw_opt_ = std::make_unique<traj_opt::YawTrajOpt>(max_yaw_dot);

  recovery_server_ = std::make_shared<RecoverServer>();
  recovery_server_->configure(recovery_server_config_);

  // Planner handle for FSM (non-owning; lifetime managed by pluginlib).
  planner_handle_ = MincoPlanner::Ptr(this, [](MincoPlanner *) {
  });

  // High-level FSM @ 20Hz.
  fsm_ = std::make_unique<MincoFsm>(planner_handle_, recovery_server_);
  configureControlCallbacks(node);
  startPlanningWorker();

  on_set_parameters_callback_handle_ = node->add_on_set_parameters_callback(
    std::bind(&MincoPlanner::onSetParameters, this, std::placeholders::_1));
}

void MincoPlanner::configureControlCallbacks(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
{
  // Explicit executor ownership avoids depending on Nav2's executor thread count.
  // This lane only updates state, checks safety and commits completed work.
  control_group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::SubscriptionOptions execution_options;
  execution_options.callback_group = control_group_;
  execution_sub_ = node->create_subscription<std_msgs::msg::Bool>(
    "/minco/execution_enabled",
    rclcpp::QoS(10).reliable(),
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
      if (!active_ || execution_enabled_ == msg->data) {
        return;
      }
      execution_enabled_ = msg->data;
      invalidateTrajectory();
      if (fsm_) {
        fsm_->cancelGoal();
      }
      std::lock_guard<std::mutex> lk(goal_mutex_);
      has_pending_goal_ = execution_enabled_ && last_accepted_goal_.has_value();
      if (has_pending_goal_) {
        pending_goal_ = *last_accepted_goal_;
      }
    },
    execution_options);
  fsm_timer_ = node->create_wall_timer(
    std::chrono::milliseconds(50),
    [this] {
      runFsmTick(false);
    },
    control_group_);
  result_poll_timer_ = node->create_wall_timer(
    std::chrono::milliseconds(10),
    [this] {
      if (planning_result_ready_.load(std::memory_order_acquire))
        runFsmTick(true);
    },
    control_group_);
  safety_timer_ = node->create_wall_timer(
    // Refresh the permit on the control lane as measurements advance.
    std::chrono::milliseconds(guarding() ? 20 : 50),
    [this]() {
      std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
      if (active_ && execution_enabled_) {
        safetyTimerCallback();
      }
    },
    control_group_);
  fsm_timer_->cancel();
  result_poll_timer_->cancel();
  safety_timer_->cancel();
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = node->get_node_base_interface()->get_context();
  control_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(executor_options);
  control_executor_->add_callback_group(control_group_, node->get_node_base_interface());
  control_shutdown_.store(false);
  control_thread_ = std::thread([this, context = executor_options.context] {
    // A bounded spin_once also handles cleanup racing the thread's first spin.
    while (!control_shutdown_.load() && rclcpp::ok(context)) {
      control_executor_->spin_once(std::chrono::milliseconds(50));
    }
  });
}

void MincoPlanner::runFsmTick(bool poll_only)
{
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  // Cancellation or a regular tick may have consumed the result.
  if (poll_only && !planning_result_ready_.load(std::memory_order_acquire))
    return;
  if (active_ && fsm_ && execution_enabled_) {
    try {
      PlanningDeadline budget(control_budget_sec_, [] {
        return false;
      });
      fsm_->callMainFsmOnce(poll_only);
      PlanningDeadline::check();
    } catch (const PlanningInterrupted &) {
      if (guarding()) {
        beginBraking("control_timeout");
        return;
      }
      invalidateTrajectory();
      fsm_->cancelGoal();
      std::lock_guard<std::mutex> goal_lock(goal_mutex_);
      has_pending_goal_ = last_accepted_goal_.has_value();
      if (has_pending_goal_) {
        pending_goal_ = *last_accepted_goal_;
      }
    }
  }
}

// The control lane invalidates pending work and published results atomically
// with the version change. A busy worker still owns its candidate until exit.
void MincoPlanner::invalidatePlanning()
{
  std::lock_guard<std::mutex> lock(planning_mutex_);
  ++planning_version_;
  pending_planning_request_.reset();
  planning_result_.reset();
  planning_result_ready_.store(false, std::memory_order_release);
  if (!planning_worker_busy_)
    candidate_.reset();
}

void MincoPlanner::setMap(const std::shared_ptr<rog_map::MapQueryInterface> & map)
{
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  std::unique_lock<std::mutex> computation_lock(computation_mutex_, std::try_to_lock);
  if (!computation_lock.owns_lock()) {
    throw std::logic_error("Cannot replace map while planning; cancel and retry first");
  }
  invalidatePlanning();
  if (dynamic_guard_)
    dynamic_guard_->reset();
  rog_query_raw_ = map;
  rebuildModeDependentQueries();
}

void MincoPlanner::setStaticGlobalMap(const std::shared_ptr<rog_map::MapQueryInterface> & map)
{
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  const bool fuse = rog_map_ros_ && rog_map_ros_->usesPriorMap();
  auto prior = fuse ? projectionPrior(map) : rog_map::PriorMapData{};
  if (dynamic_guard_)
    dynamic_guard_->reset();
  cancelGoal();  // Bump planning_version_ before waiting for the worker.
  std::lock_guard<std::mutex> computation_lock(computation_mutex_);
  if (fuse) {
    rog_map_ros_->replacePriorMap(std::move(prior));
  }
  {
    std::lock_guard<std::mutex> path_lock(path_mutex_);
    latest_global_path_.clear();
  }
  if (visualizer_) {
    visualizer_->clearPaths();
  }
  static_global_map_ = map;
  rebuildModeDependentQueries();
}

void MincoPlanner::setExecutionEnabled(bool enabled)
{
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  if (!active_ || execution_enabled_ == enabled) {
    return;
  }
  execution_enabled_ = enabled;
  invalidateTrajectory();
  if (fsm_) {
    fsm_->cancelGoal();
  }
  std::lock_guard<std::mutex> lk(goal_mutex_);
  has_pending_goal_ = execution_enabled_ && last_accepted_goal_.has_value();
  if (has_pending_goal_) {
    pending_goal_ = *last_accepted_goal_;
  }
}

bool MincoPlanner::hasGoalFailed() const
{
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  return fsm_ && fsm_->getState() == MincoFsm::State::FAILED;
}

void MincoPlanner::activate()
{
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  active_ = true;
  execution_enabled_ = false;
  invalidatePlanning();
  if (fsm_timer_) {
    fsm_timer_->reset();
  }
  if (result_poll_timer_) {
    result_poll_timer_->reset();
  }
  if (safety_timer_) {
    safety_timer_->reset();
  }
}

void MincoPlanner::startPlanningWorker()
{
  std::lock_guard<std::mutex> lock(planning_mutex_);
  if (planning_worker_running_) {
    return;
  }
  planning_worker_running_ = true;
  planning_worker_thread_ = std::thread(&MincoPlanner::planningWorkerLoop, this);
}

void MincoPlanner::stopPlanningWorker()
{
  {
    std::lock_guard<std::mutex> lock(planning_mutex_);
    planning_worker_running_ = false;
    pending_planning_request_.reset();
  }
  planning_cv_.notify_all();
  if (planning_worker_thread_.joinable()) {
    planning_worker_thread_.join();
  }
  std::lock_guard<std::mutex> lock(planning_mutex_);
  planning_worker_busy_ = false;
  planning_result_.reset();
  planning_result_ready_.store(false, std::memory_order_release);
  candidate_.reset();
  retry_cooldown_.reset();
}

void MincoPlanner::planningWorkerLoop()
{
  VelocityFieldVisualizer velocity_view(
    full_ ? node_.lock() : nullptr, name_ + ".dynamic_avoidance.visualize");
  while (true) {
    PlanningRequest request;
    {
      std::unique_lock<std::mutex> lock(planning_mutex_);
      planning_cv_.wait(lock, [this] {
        return !planning_worker_running_ ||
               (pending_planning_request_.has_value() && !planning_result_.has_value());
      });
      if (!planning_worker_running_) {
        return;
      }
      request = std::move(*pending_planning_request_);
      pending_planning_request_.reset();
      planning_worker_busy_ = true;
      computing_version_ = request.version;
      computing_global_search_ = request.global_search;
      candidate_.reset();
    }

    PlanOutcome outcome = PlanOutcome::INFEASIBLE;
    const auto started_at = std::chrono::steady_clock::now();
    const char * stage = request.global_search ? "global search" : "local optimization/validation";
    {
      std::lock_guard<std::mutex> computation_lock(computation_mutex_);
      PlanningDeadline budget(request.deadline, [this, version = request.version] {
        return version != planning_version_.load() || !rclcpp::ok();
      });
      try {
        PlanningDeadline::check();
        const double goal_distance =
          std::hypot(request.goal.pose.position.x - request.current_pose.pose.position.x,
            request.goal.pose.position.y - request.current_pose.pose.position.y);
        if (goal_distance <= traj_goal_tolerance_) {
          stage = "terminal pose validation";
          outcome = planTerminalPose(request.current_pose, request.goal);
        } else if (mode_context_) {
          auto context = *mode_context_;
          if (context.pinQueries()) {
            if (full_ && dynamic_guard_ && context.pinnedQuery()) {
              const double now = nowSeconds();
              const auto observation = dynamic_guard_->latestObservation();
              std::vector<VelocityTarget> targets;
              if (observation && observation->snapshot.valid &&
                  observation->snapshot.frame == context.rogFrame()) {
                const auto & to_field = context.pinnedQuery()->toField;
                const auto & pos = request.current_pose.pose.position;
                const Eigen::Vector2d ego_pos_field =
                  (to_field * Eigen::Vector3d(pos.x, pos.y, pos.z)).head<2>();
                const Eigen::Vector2d ego_vel_field = (to_field.linear() * getCurrentSpeed()).head<2>();
                for (const auto & track : observation->snapshot.tracks) {
                  const double age = now - track.hitStamp;
                  if (!(age >= 0. && age <= track.coastTime()) || !track.position.allFinite() ||
                      !track.velocity.allFinite() || !track.size.allFinite()) {
                    continue;
                  }
                  Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
                  if (track.confirmed) {
                    velocity = track.velocity;
                  }
                  const double speed = velocity.norm();
                  if (speed > 2.5) {
                    velocity *= 2.5 / speed;
                  }
                  const double base_radius = dynamic_guard_->config.targetRadiusFor(track.size);
                  VelocityTarget target{
                    track.position.head<2>() + std::min(age, .3) * velocity, velocity, base_radius};
                  target.closing_speed =
                    headOnClosingSpeed(track, target.center, ego_pos_field, ego_vel_field);
                  targets.push_back(target);
                }
              }
              context.bindVelocityField(targets);
              velocity_view.submit(
                observation, context.dynamicQuery(), context.pinnedQuery()->field, now);
            }
            const bool allow_retain = !request.braking && !last_candidate_unsafe_.load();
            if (!request.global_search ||
                PlanGlobalPath(request.current_pose, request.goal, context, allow_retain)) {
              stage = "local optimization/validation";
              PlanningDeadline::check();
              outcome = ReplanLocal(request.current_pose, context, request.braking);
              PlanningDeadline::check();
            }
          }
        }
      } catch (const PlanningInterrupted &) {
        std::lock_guard<std::mutex> lock(planning_mutex_);
        candidate_.reset();
        // Cancelled (stale) work is discarded by the version check on commit.
        outcome = PlanOutcome::TIMEOUT;
        if (request.version == planning_version_.load() && rclcpp::ok()) {
          if (const auto node = node_.lock()) {
            RCLCPP_WARN_THROTTLE(logger_,
              *node->get_clock(),
              2000,
              "Planning budget exhausted during %s after %.1f ms (budget %.1f ms)",
              stage,
              std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started_at)
                .count(),
              planning_budget_sec_ * 1000.0);
          }
        }
      } catch (const std::exception & ex) {
        std::lock_guard<std::mutex> lock(planning_mutex_);
        candidate_.reset();
        outcome = PlanOutcome::INFEASIBLE;
        RCLCPP_ERROR(logger_, "Planning failed: %s", ex.what());
      }
    }

    const auto completed_at = std::chrono::steady_clock::now();
    {
      std::lock_guard<std::mutex> lock(planning_mutex_);
      computed_at_ = completed_at;
      planning_worker_busy_ = false;
      if (planning_worker_running_ && request.version == planning_version_.load()) {
        planning_result_ = outcome;
        planning_result_ready_.store(true, std::memory_order_release);
      } else {
        candidate_.reset();
      }
    }
    planning_cv_.notify_all();
  }
}

void MincoPlanner::deactivate()
{
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  active_ = false;
  execution_enabled_ = false;
  if (fsm_timer_) {
    fsm_timer_->cancel();
  }
  if (result_poll_timer_) {
    result_poll_timer_->cancel();
  }
  if (safety_timer_) {
    safety_timer_->cancel();
  }
  cancelGoal();
  {
    std::lock_guard<std::mutex> planning_lock(planning_mutex_);
    pending_planning_request_.reset();
  }
  planning_cv_.notify_all();
}

void MincoPlanner::cleanup()
{
  deactivate();
  control_shutdown_.store(true);
  if (control_executor_) {
    control_executor_->cancel();
  }
  if (control_thread_.joinable()) {
    control_thread_.join();
  }
  control_executor_.reset();
  control_group_.reset();
  // Revoke immediately in deactivate(); drain the cancelled worker before freeing
  // its maps/optimizers. Never wait for it while holding the control mutex.
  stopPlanningWorker();
  planner_perf_monitor_.close();

  on_set_parameters_callback_handle_.reset();

  fsm_timer_.reset();
  result_poll_timer_.reset();
  execution_sub_.reset();
  execution_enabled_ = false;
  safety_timer_.reset();

  {
    std::lock_guard<std::mutex> lk(goal_mutex_);
    has_pending_goal_ = false;
    last_accepted_goal_.reset();
  }

  fsm_.reset();
  recovery_server_.reset();
  planner_handle_.reset();

  if (visualizer_) {
    visualizer_->cleanup();
    visualizer_.reset();
  }

  astar_planner_.reset();
  smac_planner_.reset();
  global_path_searcher_.reset();
  local_path_processor_.reset();
  safety_checker_.reset();
  mode_context_.reset();
  minco_optimizer_.reset();
  corridor_gen_.reset();
  backup_opt_.reset();
  yaw_opt_.reset();
  opt_path_pub_.reset();
  backup_path_pub_.reset();
  odom_sub_.reset();
  static_global_map_.reset();
  map_.reset();
  rog_query_raw_.reset();
  rog_map_ros_.reset();
  dynamic_guard_.reset();
}

rcl_interfaces::msg::SetParametersResult MincoPlanner::onSetParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & parameter : parameters) {
    if (parameter.get_name().find(name_ + ".dynamic_avoidance.") == 0) {
      result.successful = false;
      result.reason = "Dynamic avoidance settings require restart";
      return result;
    }
  }
  // loadPriorMap publishes these names atomically after parsing the new map.
  // Its explicit setStaticGlobalMap call cancels and drains the old worker.
  const auto priorPrefix = name_ + ".rog_map.projection.prior_map.";
  if (std::all_of(parameters.begin(), parameters.end(), [&](const auto & parameter) {
        const auto & key = parameter.get_name();
        return key == "prior_map.yaml_filename" || key == priorPrefix + "yaml_path" ||
               key == priorPrefix + "pgm_path";
      })) {
    return result;
  }
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  std::unique_lock<std::mutex> computation_lock(computation_mutex_, std::try_to_lock);
  if (!computation_lock.owns_lock()) {
    result.successful = false;
    result.reason = "Planner is computing; retry parameter update after cancellation";
    return result;
  }

  const std::string planner_mode_param = name_ + ".planner_mode";
  const auto is_configure_time_mode_param = [this, &planner_mode_param](const std::string & param_name) {
    return param_name.rfind(name_ + ".scheduling.", 0) == 0 || param_name == planner_mode_param ||
           param_name == name_ + ".smac_2d.route_model" || param_name == name_ + ".smac_2d.cruise_mps" ||
           param_name == name_ + ".smac_2d.passages" || param_name == name_ + ".smac_2d.trace_rejections" ||
           param_name == name_ + ".frames.map_frame" || param_name == name_ + ".frames.rog_frame" ||
           param_name == name_ + ".priormap.use_static_global_search" ||
           param_name == name_ + ".priormap.clip_seed_by_rog_boundary" ||
           param_name == name_ + ".priormap.rog_boundary_margin" ||
           param_name == name_ + ".priormap.rog_boundary_sample_step" ||
           param_name == name_ + ".exploration.boundary_margin" ||
           param_name == name_ + ".exploration.boundary_sample_step" ||
           param_name == name_ + ".exploration.unknown_as_occupied" ||
           param_name == name_ + ".exploration.prefer_goal_direction";
  };
  const std::string max_vel_param = name_ + ".minco_optimizer.max_velocity";
  const std::string max_acc_param = name_ + ".minco_optimizer.max_acceleration";
  const std::string penalty_pos_param = name_ + ".minco_optimizer.penalty_weight_pos";
  const std::string penalty_vel_param = name_ + ".minco_optimizer.penalty_weight_vel";
  const std::string penalty_acc_param = name_ + ".minco_optimizer.penalty_weight_acc";
  const std::string penalty_att_param = name_ + ".minco_optimizer.penalty_weight_att";
  const std::string penalty_time_barrier_param = name_ + ".minco_optimizer.penalty_weight_time_barrier";

  double next_max_vel = minco_config.max_vel;
  double next_max_acc = minco_config.max_acc;
  double next_penalty_pos =
    (minco_config.penaltyWeights.size() > 0) ? minco_config.penaltyWeights(0) : 1000.0;
  double next_penalty_vel =
    (minco_config.penaltyWeights.size() > 1) ? minco_config.penaltyWeights(1) : 1000.0;
  double next_penalty_acc =
    (minco_config.penaltyWeights.size() > 2) ? minco_config.penaltyWeights(2) : 10000.0;
  double next_penalty_att =
    (minco_config.penaltyWeights.size() > 3) ? minco_config.penaltyWeights(3) : 1000.0;
  double next_penalty_time_barrier =
    (minco_config.penaltyWeights.size() > 4) ? minco_config.penaltyWeights(4) : 100.0;
  bool optimizer_config_changed = false;

  for (const auto & param : parameters) {
    const auto & param_name = param.get_name();

    auto parse_numeric = [&](double & out) -> bool {
      if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        out = param.as_double();
        return true;
      }
      if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        out = static_cast<double>(param.as_int());
        return true;
      }
      return false;
    };

    if (is_configure_time_mode_param(param_name)) {
      result.successful = false;
      result.reason = "Configure-time planner parameter requires restart: " + param_name;
      RCLCPP_ERROR(logger_, "[MincoPlanner] %s", result.reason.c_str());
      return result;
    }

    if (param_name == max_vel_param) {
      double candidate = 0.0;
      if (!parse_numeric(candidate) || !std::isfinite(candidate) || candidate <= 0.0) {
        result.successful = false;
        result.reason = "Parameter must be a positive number: " + max_vel_param;
        RCLCPP_ERROR(logger_, "[MincoPlanner] %s", result.reason.c_str());
        return result;
      }
      next_max_vel = candidate;
      optimizer_config_changed = true;
      continue;
    }

    if (param_name == max_acc_param) {
      double candidate = 0.0;
      if (!parse_numeric(candidate) || !std::isfinite(candidate) || candidate <= 0.0) {
        result.successful = false;
        result.reason = "Parameter must be a positive number: " + max_acc_param;
        RCLCPP_ERROR(logger_, "[MincoPlanner] %s", result.reason.c_str());
        return result;
      }
      next_max_acc = candidate;
      optimizer_config_changed = true;
      continue;
    }

    if (param_name == penalty_pos_param || param_name == penalty_vel_param ||
        param_name == penalty_acc_param || param_name == penalty_att_param ||
        param_name == penalty_time_barrier_param) {
      double candidate = 0.0;
      if (!parse_numeric(candidate) || !std::isfinite(candidate) || candidate < 0.0) {
        result.successful = false;
        result.reason = "Penalty weight must be a non-negative number: " + param_name;
        RCLCPP_ERROR(logger_, "[MincoPlanner] %s", result.reason.c_str());
        return result;
      }

      if (param_name == penalty_pos_param) {
        next_penalty_pos = candidate;
      } else if (param_name == penalty_vel_param) {
        next_penalty_vel = candidate;
      } else if (param_name == penalty_acc_param) {
        next_penalty_acc = candidate;
      } else if (param_name == penalty_att_param) {
        next_penalty_att = candidate;
      } else {
        next_penalty_time_barrier = candidate;
      }

      optimizer_config_changed = true;
      continue;
    }
  }

  if (optimizer_config_changed) {
    invalidatePlanning();
    minco_config.max_vel = next_max_vel;
    minco_config.max_acc = next_max_acc;

    minco_config.penaltyWeights.resize(5);
    minco_config.penaltyWeights(0) = next_penalty_pos;
    minco_config.penaltyWeights(1) = next_penalty_vel;
    minco_config.penaltyWeights(2) = next_penalty_acc;
    minco_config.penaltyWeights(3) = next_penalty_att;
    minco_config.penaltyWeights(4) = next_penalty_time_barrier;

    minco_config.magnitudeBounds.resize(3);
    minco_config.magnitudeBounds(0) = minco_config.safe_dist;
    minco_config.magnitudeBounds(1) = minco_config.max_vel;
    minco_config.magnitudeBounds(2) = minco_config.max_acc;

    if (minco_optimizer_) {
      minco_optimizer_->setConfig(minco_config);
    }
    if (local_path_processor_) {
      local_path_processor_->updateLimits(minco_config.max_vel, minco_config.max_acc, traj_goal_tolerance_);
    }

    RCLCPP_INFO(logger_,
      "[MincoPlanner] Updated optimizer params: vmax=%.3f, amax=%.3f, w=[%.3f %.3f %.3f %.3f %.3f]",
      minco_config.max_vel,
      minco_config.max_acc,
      minco_config.penaltyWeights(0),
      minco_config.penaltyWeights(1),
      minco_config.penaltyWeights(2),
      minco_config.penaltyWeights(3),
      minco_config.penaltyWeights(4));
  }

  return result;
}

// -----------------------------------------------------------------------------
// 3) Core business interface
// -----------------------------------------------------------------------------

bool MincoPlanner::normalizePoseToFrame(const geometry_msgs::msg::PoseStamped & in,
  const std::string & fallback_frame,
  const std::string & target_frame,
  const std::string & context,
  geometry_msgs::msg::PoseStamped & out) const
{
  out = in;
  if (out.header.frame_id.empty()) {
    out.header.frame_id = fallback_frame;
    RCLCPP_WARN(logger_,
      "[MincoPlanner] %s pose frame is empty, treating it as %s.",
      context.c_str(),
      fallback_frame.c_str());
  }

  if (out.header.frame_id == target_frame) {
    out.header.frame_id = target_frame;
    return true;
  }

  if (!tf_) {
    RCLCPP_ERROR(logger_,
      "[MincoPlanner] Cannot transform %s pose from %s to %s: TF buffer is null.",
      context.c_str(),
      out.header.frame_id.c_str(),
      target_frame.c_str());
    return false;
  }

  try {
    out = tf_->transform(out, target_frame);
    out.header.frame_id = target_frame;
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(logger_,
      "[MincoPlanner] Failed to transform %s pose from %s to %s: %s",
      context.c_str(),
      in.header.frame_id.c_str(),
      target_frame.c_str(),
      ex.what());
    return false;
  }
}

nav_msgs::msg::Path MincoPlanner::createPlan(const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  // Nav2 interface: createPlan() only sets the goal flag for MincoFSM.
  // It must NOT run A* or optimization here.
  nav_msgs::msg::Path path;
  if (const auto node = node_.lock()) {
    path.header.stamp = node->get_clock()->now();
  }
  path.header.frame_id = output_frame_;
  if ((cancel_checker && cancel_checker()) || (!node_.expired() && !active_)) {
    return path;
  }

  geometry_msgs::msg::PoseStamped normalized_start;
  geometry_msgs::msg::PoseStamped normalized_goal;
  const bool start_ok =
    normalizePoseToFrame(start, planning_frame_, planning_frame_, "createPlan start", normalized_start);
  const bool goal_ok =
    normalizePoseToFrame(goal, planning_frame_, planning_frame_, "createPlan goal", normalized_goal);
  if (!start_ok || !goal_ok) {
    RCLCPP_ERROR(logger_,
      "[MincoPlanner] Failed to normalize createPlan pose(s) to planning frame %s; reject pending goal.",
      planning_frame_.c_str());
    std::lock_guard<std::mutex> lk(goal_mutex_);
    has_pending_goal_ = false;
    last_accepted_goal_.reset();
    invalidateTrajectory();
    return path;
  }

  if (cancel_checker && cancel_checker()) {
    return path;
  }

  // Keep a minimal path for Nav2 callers (e.g., visualization/debug).
  normalized_start.header = path.header;
  normalized_goal.header = path.header;
  path.poses.push_back(normalized_start);
  path.poses.push_back(normalized_goal);

  {
    std::lock_guard<std::mutex> lk(goal_mutex_);
    // A failed goal is retried when Nav2 asks for it again (BT recovery), so it
    // must not be absorbed by deduplication.
    const bool goal_failed = fsm_ && fsm_->getState() == MincoFsm::State::FAILED;
    if (last_accepted_goal_ && !goal_failed) {
      const auto & previous = last_accepted_goal_->pose.position;
      const auto & incoming = normalized_goal.pose.position;
      // Only absorb floating-point noise, not intentional goal adjustments.
      constexpr double epsilon = 1e-9;
      if (std::hypot(incoming.x - previous.x, incoming.y - previous.y, incoming.z - previous.z) <=
            epsilon &&
          std::abs(std::atan2(std::sin(utils::quaternionToYaw(normalized_goal.pose.orientation) -
                                       utils::quaternionToYaw(last_accepted_goal_->pose.orientation)),
            std::cos(utils::quaternionToYaw(normalized_goal.pose.orientation) -
                     utils::quaternionToYaw(last_accepted_goal_->pose.orientation)))) <= epsilon) {
        return path;
      }
    }
    if (guarding()) {
      invalidateTrajectory();
      guardBlocked_ = false;
    } else {
      invalidatePlanning();
    }
    last_candidate_unsafe_.store(false);
    last_accepted_goal_ = normalized_goal;
    pending_goal_ = normalized_goal;
    has_pending_goal_ = true;
  }

  return path;
}

bool MincoPlanner::PlanGlobalPath(const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const PlannerModeContext & context,
  bool allow_retain)
{
  const bool record_perf = planner_perf_monitor_.detailedCsvEnabled();
  const auto search_start =
    record_perf ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
  auto record_search_time = [&]() {
    if (!record_perf) {
      return;
    }
    const double elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - search_start).count();
    std::lock_guard<std::mutex> perf_lock(perf_mutex_);
    last_global_search_time_ms_ = elapsed_ms;
    has_fresh_global_search_time_ = true;
  };

  if (!global_path_searcher_) {
    return false;
  }
  // Keep the timestamp of the search across visualization refreshes.
  const auto node = node_.lock();
  const auto search_stamp = node ? node->now() : rclcpp::Time(0);
  std::vector<geometry_msgs::msg::PoseStamped> planned_path;
  if (!global_path_searcher_->plan(start, goal, context, planned_path)) {
    record_search_time();
    return false;
  }
  record_search_time();

  PlanningDeadline::check();
  std::lock_guard<std::mutex> path_lock(path_mutex_);
  const auto point = [](const geometry_msgs::msg::PoseStamped & pose) {
    return Eigen::Vector3d(pose.pose.position.x, pose.pose.position.y, 0.);
  };
  const auto endsAtGoal = [&](const auto & path) {
    return !path.empty() && (point(path.back()) - point(goal)).norm() <= traj_goal_tolerance_;
  };
  if (full_ && allow_retain && planned_path.size() >= 2 && latest_global_path_.size() >= 2 &&
      endsAtGoal(latest_global_path_)) {
    const Eigen::Vector3d from = point(planned_path.front());
    const auto nearest = std::min_element(
      latest_global_path_.begin(), latest_global_path_.end(), [&](const auto & a, const auto & b) {
        return (point(a) - from).squaredNorm() < (point(b) - from).squaredNorm();
      });
    const Eigen::Vector3d join = point(*nearest) - from;
    const double gap = join.norm();
    if (gap <= .60) {
      constexpr double step = .05;
      std::vector<geometry_msgs::msg::PoseStamped> previous_suffix;
      if (gap >= step) {
        const int segments = static_cast<int>(std::ceil(gap / step));
        for (int i = 0; i < segments; ++i) {
          auto sample = planned_path.front();
          const Eigen::Vector3d p = from + join * (static_cast<double>(i) / segments);
          sample.pose.position.x = p.x();
          sample.pose.position.y = p.y();
          previous_suffix.push_back(sample);
        }
      }
      previous_suffix.insert(previous_suffix.end(), nearest, latest_global_path_.end());
      const bool changes_side = std::any_of(planned_path.begin(), planned_path.end(), [&](const auto & p) {
        PlanningDeadline::check();
        return std::none_of(previous_suffix.begin(), previous_suffix.end(), [&](const auto & q) {
          return (point(p) - point(q)).squaredNorm() <= .50 * .50;
        });
      });
      const auto global = context.globalQuery();
      if (changes_side && previous_suffix.size() >= 2 &&
          (gap < step || !global || gridLineFree(*global, from, point(*nearest), allow_unknown_))) {
        const auto velocity = std::dynamic_pointer_cast<const VelocityMapQuery>(context.dynamicQuery());
        const auto pathLength = [&](const auto & path, bool check_clearance) {
          double total = 0.;
          for (size_t i = 1; i < path.size(); ++i) {
            PlanningDeadline::check();
            const Eigen::Vector3d a = point(path[i - 1]), b = point(path[i]);
            if (check_clearance && !context.liveLineFree(a, b)) {
              return std::numeric_limits<double>::infinity();
            }
            const double length = (b - a).norm();
            if (check_clearance && velocity) {
              const int samples = std::max(1, static_cast<int>(std::ceil(length / step)));
              for (int j = (i == 1 ? 0 : 1); j <= samples; ++j) {
                double physical, delta;
                const bool ok = velocity->queryPhysicalAndDelta(
                  a + (b - a) * (static_cast<double>(j) / samples), physical, delta);
                if (!ok || physical < context.collisionDistance()) {
                  return std::numeric_limits<double>::infinity();
                }
              }
            }
            total += length;
          }
          return total;
        };
        const double previous_length = pathLength(previous_suffix, true);
        if (std::isfinite(previous_length)) {
          const double new_length = pathLength(planned_path, false);
          if (previous_length <= 1.35 * new_length) {
            if (guardTrace_) {
              RCLCPP_INFO(logger_,
                "[GlobalPath] retained previous route length=%.3f new=%.3f",
                previous_length,
                new_length);
            }
            planned_path = std::move(previous_suffix);
          }
        }
      }
    }
  }
  // Search may return a boundary substitute in exploration mode. Only carry
  // the requested orientation onto a path that actually ends at that goal.
  if (endsAtGoal(planned_path)) {
    planned_path.back().pose.orientation = goal.pose.orientation;
  }
  for (auto & pose : planned_path) {
    pose.header.stamp = search_stamp;
  }
  latest_global_path_ = std::move(planned_path);
  return latest_global_path_.size() >= 2U;
}

std::optional<MincoPlanner::PlanOutcome> MincoPlanner::planAsync(
  const geometry_msgs::msg::PoseStamped & current_pose,
  const geometry_msgs::msg::PoseStamped & goal,
  bool global_search,
  bool poll_only)
{
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  // Poll before submitting so a stale result is replaced within the same tick.
  if (const auto outcome = pollPlanResult()) {
    return outcome;
  }
  if (!poll_only)
    submitPlanRequest(current_pose, goal, global_search);
  return std::nullopt;
}

std::optional<MincoPlanner::PlanOutcome> MincoPlanner::pollPlanResult()
{
  std::unique_lock<std::mutex> planning_lock(planning_mutex_);
  if (!planning_result_) {
    return std::nullopt;
  }
  auto outcome = *planning_result_;
  planning_result_.reset();
  planning_result_ready_.store(false, std::memory_order_release);
  planning_cv_.notify_all();
  if (computing_version_ != planning_version_.load() || !active_ || !execution_enabled_) {
    candidate_.reset();
    return std::nullopt;
  }
  if (outcome == PlanOutcome::COMMITTED && !candidate_) {
    outcome = PlanOutcome::KEPT_PREVIOUS;
  }
  if (outcome == PlanOutcome::KEPT_PREVIOUS && (!isTrajSafe() || isTrajectoryTimeExpired(nowSeconds()))) {
    outcome = PlanOutcome::INFEASIBLE;
  }
  // Bound the age between finishing computation and committing its snapshot. A late
  // commit is a scheduling fault, not a planning failure: replan from a fresh pose.
  if (outcome == PlanOutcome::COMMITTED &&
      std::chrono::steady_clock::now() - computed_at_ > std::chrono::milliseconds(100)) {
    candidate_.reset();
    if (const auto node = node_.lock()) {
      RCLCPP_WARN_THROTTLE(
        logger_, *node->get_clock(), 2000, "Planning result exceeded 100 ms before commit; resubmitting");
    }
    return std::nullopt;
  }
  // A guard refresh can replace a bounded stop with a longer quintic that
  // crosses the goal before reversing. Finish the moving piece on its original
  // clock. KEPT_PREVIOUS below still rechecks the reference and execution gate.
  if (outcome == PlanOutcome::COMMITTED && guarding() && candidate_->command.terminal_pose &&
      isTrajSafe()) {
    std::lock_guard<std::mutex> lock(mutex_);
    const double elapsed = nowSeconds() - last_traj_.start_WT;
    if (has_last_traj_ && has_last_yaw_traj_ && last_terminal_stop_ && elapsed >= 0. &&
        elapsed < last_traj_[0].getDuration() &&
        (last_traj_[1].getPos(0.) - candidate_->position.getPos(candidate_->position.getTotalDuration()))
            .norm() < 1e-8 &&
        std::abs(last_yaw_traj_.getPos(0.).x() - candidate_->yaw.getPos(0.).x()) < 1e-8) {
      outcome = PlanOutcome::KEPT_PREVIOUS;
    }
  }
  // A field or TF update may have arrived after the worker validated this
  // candidate. Both checks run inside the control callback's deadline.
  if (outcome == PlanOutcome::COMMITTED && !checkCollision(candidate_->position)) {
    if (guardTrace_)
      RCLCPP_INFO(logger_, "[GuardPlan] t=%.3f stage=commit reason=static_collision", nowSeconds());
    outcome = PlanOutcome::UNSAFE;
  }
  const auto stamp = node_.lock()->now();
  if (outcome == PlanOutcome::COMMITTED && guarding() &&
      !checkGuard(candidate_->position, opt_trajectory_id_ + 1, stamp.seconds(), true)) {
    outcome = PlanOutcome::UNSAFE;
  }
  if (outcome == PlanOutcome::UNSAFE) {
    last_candidate_unsafe_.store(true);
  } else if (outcome == PlanOutcome::COMMITTED) {
    last_candidate_unsafe_.store(false);
  }
  if (outcome == PlanOutcome::UNSAFE || outcome == PlanOutcome::KEPT_PREVIOUS) {
    const bool safe = isTrajSafe();
    const char * reason = safe ? "traj_expired" : "traj_unsafe";
    if (safe && !isTrajectoryTimeExpired(nowSeconds()) && checkReference(guardTrace_ ? &reason : nullptr)) {
      outcome = PlanOutcome::KEPT_PREVIOUS;
    } else {
      outcome = PlanOutcome::UNSAFE;
      // Revocation takes planning_mutex_ to invalidate outstanding work.
      // control_mutex_ still serializes submission and commit.
      planning_lock.unlock();
      if (guarding())
        beginBraking(reason);
      else
        invalidateTrajectory();
      planning_lock.lock();
    }
  }
  if (outcome != PlanOutcome::COMMITTED) {
    candidate_.reset();
    if (outcome == PlanOutcome::KEPT_PREVIOUS) {
      retry_cooldown_.reset();
    } else if (failure_cooldown_sec_ > 0.0) {
      const double now_s = nowSeconds();
      retry_cooldown_ =
        RetryCooldown{computing_version_, computing_global_search_, now_s, now_s + failure_cooldown_sec_};
    }
    return outcome;
  }

  retry_cooldown_.reset();
  auto candidate = std::move(*candidate_);
  candidate_.reset();
  guardBlocked_ = false;
  candidate.command.header.stamp = stamp;
  const uint32_t id = ++opt_trajectory_id_;
  for (auto & cmd : candidate.command.cmds) {
    PlanningDeadline::check();
    cmd.header.stamp = stamp;
    cmd.trajectory_id = id;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_traj_ = std::move(candidate.position);
    last_yaw_traj_ = std::move(candidate.yaw);
    last_traj_.start_WT = stamp.seconds();
    last_yaw_traj_.start_WT = last_traj_.start_WT;
    has_last_traj_ = has_last_yaw_traj_ = true;
    last_terminal_stop_ = candidate.command.terminal_pose && last_traj_.getPieceNum() == 2;
  }
  PlanningDeadline::check();
  is_traj_safe_.store(true);
  opt_path_pub_->publish(candidate.command);
  return PlanOutcome::COMMITTED;
}

void MincoPlanner::submitPlanRequest(const geometry_msgs::msg::PoseStamped & current_pose,
  const geometry_msgs::msg::PoseStamped & goal,
  bool global_search)
{
  std::lock_guard<std::mutex> planning_lock(planning_mutex_);
  if (planning_worker_busy_ || pending_planning_request_ || planning_result_ || !active_ ||
      !execution_enabled_) {
    return;
  }
  const auto version = planning_version_.load();
  if (retry_cooldown_) {
    const double now_s = nowSeconds();
    // A new version (goal, revocation, activation) always interrupts the cooldown.
    // A clock jump backwards ends it instead of extending it.
    const bool active = retry_cooldown_->version == version && now_s >= retry_cooldown_->start_s &&
                        now_s < retry_cooldown_->end_s;
    if (!active) {
      retry_cooldown_.reset();
    } else if (retry_cooldown_->global_search == global_search) {
      return;
    }
  }
  const auto deadline =
    PlanningDeadline::Clock::now() + std::chrono::duration_cast<PlanningDeadline::Clock::duration>(
                                       std::chrono::duration<double>(planning_budget_sec_));
  if (dynamic_guard_)
    requestGeneration_ = dynamic_guard_->generation();
  pending_planning_request_ =
    PlanningRequest{current_pose, goal, global_search, version, deadline, guardBlocked_};
  planning_cv_.notify_one();
}

MincoPlanner::PlanOutcome MincoPlanner::planTerminalPose(
  const geometry_msgs::msg::PoseStamped & current_pose, const geometry_msgs::msg::PoseStamped & goal)
{
  // No path tangent exists for a pure rotation. Build a bounded quintic from
  // measured motion to the exact goal pose, with zero terminal velocity.
  const Eigen::Vector3d start(current_pose.pose.position.x, current_pose.pose.position.y, 0.0);
  const Eigen::Vector3d end(goal.pose.position.x, goal.pose.position.y, 0.0);
  Eigen::Vector3d velocity = getCurrentSpeed();
  velocity.z() = 0.0;
  const double yaw = getCurrentYawFromOdom();
  const double goal_yaw = utils::quaternionToYaw(goal.pose.orientation);
  const double yaw_delta = std::atan2(std::sin(goal_yaw - yaw), std::cos(goal_yaw - yaw));
  if (!start.allFinite() || !end.allFinite() || !velocity.allFinite() || !std::isfinite(yaw_delta) ||
      !(minco_config.max_acc > 0.0)) {
    return PlanOutcome::INFEASIBLE;
  }
  const double duration = std::max({2.0,
    std::sqrt(6.0 * (end - start).norm() / minco_config.max_acc),
    4.0 * velocity.norm() / minco_config.max_acc});
  if (!std::isfinite(duration) || duration > 30.0) {
    return PlanOutcome::INFEASIBLE;
  }
  const auto quintic =
    [](const Eigen::Vector3d & p0, const Eigen::Vector3d & v0, const Eigen::Vector3d & p1, double t) {
      const Eigen::Vector3d d = p1 - p0;
      Eigen::MatrixXd c = Eigen::MatrixXd::Zero(3, 6);
      c.col(5) = p0;
      c.col(4) = v0;
      c.col(2) = 10.0 * d / std::pow(t, 3) - 6.0 * v0 / (t * t);
      c.col(1) = -15.0 * d / std::pow(t, 4) + 8.0 * v0 / std::pow(t, 3);
      c.col(0) = 6.0 * d / std::pow(t, 5) - 3.0 * v0 / std::pow(t, 4);
      return c;
    };
  traj_opt::Trajectory position, heading;
  const auto stopTime = [&](double peak) {
    const double speed = velocity.norm();
    if (!std::isfinite(speed) || speed <= 0.0 || !std::isfinite(minco_config.max_vel) ||
        !std::isfinite(minco_config.max_acc)) {
      return duration;
    }
    const Eigen::Vector3d direction = velocity / speed;
    const Eigen::Vector3d displacement = end - start;
    const double along = displacement.dot(direction);
    const double t = 2.0 * along / speed;
    // Only replace a quintic that reverses along the initial velocity before arrival.
    if (!std::isfinite(along) || along <= 0.0 || !std::isfinite(t) || t < 0.25 || duration <= 1.25 * t) {
      return duration;
    }
    const double lateral = (displacement - along * direction).norm();
    if (!std::isfinite(lateral) || std::hypot(speed, 1.875 * lateral / t) > minco_config.max_vel ||
        std::hypot(peak * speed / t, 10.0 * lateral / (std::sqrt(3.0) * t * t)) > minco_config.max_acc) {
      return duration;
    }
    return t;
  };
  const auto interpolationSafe = [&](double t) {
    const auto bounded = [](const Eigen::Vector3d & value, double limit) {
      return value.allFinite() && value.norm() <= limit;
    };
    // Bound each MPC cubic by its velocity and acceleration Bezier control vectors.
    // Sampling exactly at the join still uses the moving piece's left jerk.
    constexpr double h = 0.05;
    for (int i = 0; i * h <= t; ++i) {
      PlanningDeadline::check();
      const Eigen::Vector3d v = position.getVel(i * h);
      const Eigen::Vector3d a = position.getAcc(i * h);
      const Eigen::Vector3d j = position.getJer(i * h);
      if (!bounded(v, minco_config.max_vel) || !bounded(v + h * a / 2.0, minco_config.max_vel) ||
          !bounded(v + h * a + h * h * j / 2.0, minco_config.max_vel) ||
          !bounded(a, minco_config.max_acc) || !bounded(a + h * j, minco_config.max_acc)) {
        return false;
      }
    }
    return true;
  };
  double motion = duration;
  if (guarding()) {
    for (bool flat : {false, true}) {
      const double t = stopTime(flat ? 1.25 : 1.5);
      if (t == duration)
        continue;
      auto coefficients = quintic(start, velocity, end, t);
      if (flat) {
        // With u = time/t, subtract (2/3) v t u^3 (1-u)^3. This leaves
        // endpoint PVA and lateral motion unchanged. Axial acceleration is
        // -1.25 v/t (1 - (2u-1)^4), so speed decreases monotonically.
        // Use the degree-seven layout supported by trajectory slicing.
        Eigen::MatrixXd c = Eigen::MatrixXd::Zero(3, 8);
        c.rightCols(6) = coefficients;
        c.col(4) -= (2. / 3.) * velocity / (t * t);
        c.col(3) += 2. * velocity / std::pow(t, 3);
        c.col(2) -= 2. * velocity / std::pow(t, 4);
        c.col(1) += (2. / 3.) * velocity / std::pow(t, 5);
        coefficients.swap(c);
      }
      position.emplace_back(t, coefficients);
      Eigen::MatrixXd hold = Eigen::MatrixXd::Zero(3, 6);
      hold.col(5) = end;
      position.emplace_back(duration - t, hold);
      if (interpolationSafe(t)) {
        motion = t;
        break;
      }
      position.clear();
    }
  }
  if (motion == duration) {
    position.emplace_back(duration, quintic(start, velocity, end, duration));
  }
  if (guardTrace_) {
    RCLCPP_INFO(logger_,
      "[TerminalCandidate] branch=%s H=%.9f motion=%.9f start=(%.9f,%.9f) velocity=(%.9f,%.9f) flat=%d",
      motion < duration ? "stop_hold" : "original",
      duration,
      motion,
      start.x(),
      start.y(),
      velocity.x(),
      velocity.y(),
      position[0].getDegree() == 7);
  }
  // Final heading is a pose setpoint, not a tangent or a timed angular
  // feedforward. The controller bounds the terminal angular feedback.
  Eigen::MatrixXd yaw_coefficients = Eigen::MatrixXd::Zero(3, 6);
  yaw_coefficients(0, 5) = yaw + yaw_delta;
  heading.emplace_back(duration, yaw_coefficients);
  if (!validateTrajectory(position, end) || !mode_context_ || !mode_context_->globalQuery()) {
    return PlanOutcome::UNSAFE;
  }
  // PRIORMAP static costs and dynamic ROG clearance are independent. A short
  // direct trajectory must satisfy both, just like the search/seed it replaces.
  const auto global_query = mode_context_->globalQuery();
  const double resolution = global_query->resolution();
  if (!std::isfinite(resolution) || resolution <= 0.0) {
    return PlanOutcome::UNSAFE;
  }
  // Bound spatial sampling too, so a fast braking segment cannot skip a
  // narrow static obstacle between the dynamic checker's time samples.
  const double sample_dt = std::min(0.05, resolution / (1.5 * minco_config.max_vel));
  const int samples = static_cast<int>(std::ceil(duration / sample_dt));
  for (int i = 0; i <= samples; ++i) {
    PlanningDeadline::check();
    const auto point = position.getPos(std::min(duration, i * sample_dt));
    unsigned int mx = 0, my = 0;
    if (!global_query->worldToMap(point.x(), point.y(), mx, my) || !global_query->isFree(mx, my)) {
      return PlanOutcome::UNSAFE;
    }
  }
  std_msgs::msg::Header header;
  header.frame_id = output_frame_;
  header.stamp = node_.lock()->now();
  auto command = utils::sampleOptimizedTrajectory(
    position, heading, 0, header, static_cast<int>(std::ceil(duration / 0.05)) + 1, 0.05);
  command.terminal_pose = true;
  candidate_ = Candidate{std::move(position), std::move(heading), std::move(command)};
  return PlanOutcome::COMMITTED;
}

MincoPlanner::PlanOutcome MincoPlanner::ReplanLocal(
  const geometry_msgs::msg::PoseStamped & current_pose, const PlannerModeContext & context, bool braking)
{
  const bool record_perf = planner_perf_monitor_.detailedCsvEnabled();
  const auto replan_start =
    record_perf ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
  std::optional<MincoPerfSample> perf;
  if (record_perf) {
    perf.emplace();
    perf->stamp_ros = nowSeconds();
    perf->stamp_steady_ns = PlannerPerformanceMonitor::steadyNowNs();
    perf->planner_mode = mode_params_.planner_mode;
    std::lock_guard<std::mutex> perf_lock(perf_mutex_);
    if (has_fresh_global_search_time_) {
      perf->global_search_time_ms = last_global_search_time_ms_;
      has_fresh_global_search_time_ = false;
    }
  }
  auto finish = [&](PlanOutcome outcome, const std::string & reason) {
    const bool success = outcome == PlanOutcome::COMMITTED || outcome == PlanOutcome::KEPT_PREVIOUS;
    if (guardTrace_ && !success)
      RCLCPP_INFO(logger_, "[GuardPlan] t=%.3f stage=local reason=%s", nowSeconds(), reason.c_str());
    if (perf) {
      perf->success = success;
      perf->failure_reason = success ? "NONE" : reason;
      perf->total_replan_time_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - replan_start).count();
      {
        std::lock_guard<std::mutex> perf_lock(perf_mutex_);
        if (last_minco_perf_stamp_ns_ > 0 && perf->stamp_steady_ns > last_minco_perf_stamp_ns_) {
          const double dt_sec =
            static_cast<double>(perf->stamp_steady_ns - last_minco_perf_stamp_ns_) * 1.0e-9;
          if (dt_sec > 1.0e-9) {
            perf->planner_hz = 1.0 / dt_sec;
          }
        }
        last_minco_perf_stamp_ns_ = perf->stamp_steady_ns;
      }
      planner_perf_monitor_.recordPlannerSample(*perf);
    }
    return outcome;
  };

  if (!minco_optimizer_ || !mode_context_ || !local_path_processor_) {
    return finish(PlanOutcome::INFEASIBLE, "OPTIMIZER_FAILED");
  }

  // Snapshot the global goal for end-state logic.
  Eigen::Vector3d global_goal(0.0, 0.0, 0.0);
  double goal_yaw = 0.0;
  std::vector<geometry_msgs::msg::PoseStamped> global_path_snapshot;
  {
    std::lock_guard<std::mutex> lock(path_mutex_);
    if (latest_global_path_.empty()) {
      return finish(PlanOutcome::INFEASIBLE, "OPTIMIZER_FAILED");
    }
    global_path_snapshot = latest_global_path_;
    global_goal.x() = latest_global_path_.back().pose.position.x;
    global_goal.y() = latest_global_path_.back().pose.position.y;
    global_goal.z() = 0.0;
    goal_yaw = utils::quaternionToYaw(latest_global_path_.back().pose.orientation);
  }

  minco_optimizer_->setMap(context.dynamicQuery());
  const LocalPathSeed seed = local_path_processor_->buildSeed(global_path_snapshot, current_pose, context);
  if (visualizer_) {
    if (!seed.dense_path.empty()) {
      visualizer_->updateLocalEndPoint(seed.dense_path.back(), seed.local_end_is_goal);
    } else {
      visualizer_->clearLocalEndPoint();
    }
  }
  if (!seed.valid) {
    return finish(PlanOutcome::INFEASIBLE, "COLLISION");
  }
  std::vector<Eigen::Vector3d> sparse_path = seed.sparse_waypoints;

  std_msgs::msg::Header header_msg;
  header_msg.frame_id = output_frame_;
  header_msg.stamp = node_.lock()->get_clock()->now();

  // 4. Determine state (HOT/COLD).
  PlanningState state = PlanningState::COLD_START;
  traj_opt::Trajectory last_traj_snapshot;
  bool has_last_traj_snapshot = false;
  double last_traj_start_WT = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_last_traj_) {
      last_traj_snapshot = last_traj_;
      has_last_traj_snapshot = true;
      last_traj_start_WT = last_traj_.start_WT;
    }
  }

  state = determinePlanningState(current_pose.pose, last_traj_snapshot, has_last_traj_snapshot && !braking);
  if (state == PlanningState::EMERGENCY_STOP) {
    return finish(PlanOutcome::INFEASIBLE, "RECOVERY_TRIGGERED");
  }
  if (state == PlanningState::HOT_START) {
    const double elapsed = nowSeconds() - last_traj_start_WT;
    const double remaining = last_traj_snapshot.getTotalDuration() - elapsed;
    if (!isTrajSafe() || elapsed < 0.0 || remaining <= 0.005) {
      state = PlanningState::COLD_START;
    }
  }

  // 5. Prepare start state.
  Eigen::Matrix3d start_state;
  double hot_start_t = 0.0;
  if (state == PlanningState::HOT_START) {
    // Keep the measured position and inherit velocity and acceleration at the shift time.
    hot_start_t = nowSeconds() - last_traj_start_WT + 0.005;
    start_state.setZero();
    start_state.col(0) = Eigen::Vector3d(current_pose.pose.position.x, current_pose.pose.position.y, 0.0);
    start_state.col(1) = last_traj_snapshot.getVel(hot_start_t);
    start_state.col(2) = last_traj_snapshot.getAcc(hot_start_t);
  } else {
    prepareColdStart(current_pose.pose, start_state, sparse_path);
    if (braking) {
      start_state(2, 1) = 0.;
      if (start_state.col(1).head<2>().norm() <= .05) {
        start_state.col(1).setZero();
      }
    }
    // Avoid reusing stale warm-start guesses.
    minco_optimizer_->setInitPsAndTs(vec_Vec3f{}, VecDf{});
  }
  // Never relocate a measured start across an obstacle. The seed and this
  // check both use the same frozen map and transform.
  if (const auto query = context.dynamicQuery()) {
    double distance, delta;
    bool ok;
    if (const auto velocity = std::dynamic_pointer_cast<const VelocityMapQuery>(query)) {
      ok = velocity->queryPhysicalAndDelta(start_state.col(0), distance, delta);
    } else {
      const auto start = query->query(start_state.col(0));
      ok = start.ok;
      distance = start.distance;
    }
    if (!ok || !std::isfinite(distance) || distance < 0.) {
      return finish(PlanOutcome::UNSAFE, "COLLISION");
    }
  }

  // 6. Generate backup trajectory (safety).
  traj_opt::Trajectory backup_traj = generateBackupTraj(start_state);

  // 7. Prepare MINCO optimization.
  traj_opt::Trajectory opt_traj;
  Eigen::Matrix3d end_state;
  end_state.setZero();
  end_state.col(0) = sparse_path.back();

  Eigen::Vector3d tangent = sparse_path.back() - sparse_path[sparse_path.size() - 2U];
  tangent.z() = 0.0;
  const double tangent_norm = tangent.head<2>().norm();
  if (tangent_norm > 0.1) {
    tangent /= tangent_norm;
  } else {
    tangent = Eigen::Vector3d(1.0, 0.0, 0.0);
  }

  double local_length = 0.0;
  for (size_t i = 1U; i < sparse_path.size(); ++i) {
    PlanningDeadline::check();
    local_length += (sparse_path[i] - sparse_path[i - 1U]).head<2>().norm();
  }

  const double global_vmax = std::max(0.0, minco_config.max_vel);
  const double amax = std::max(1e-3, minco_config.max_acc);
  const double v_curr = std::max(0.0, start_state.col(1).head<2>().norm());
  const double v_reachable = std::sqrt(std::max(0.0, v_curr * v_curr + 2.0 * amax * local_length));
  double end_speed = std::min(global_vmax, v_reachable);

  const double dist_to_goal = (end_state.col(0) - global_goal).head<2>().norm();
  const double brake_trigger_dist = global_vmax * global_vmax / (2.0 * amax);
  // The straight-line distance is a lower bound on path length, so only inspect
  // the global path suffix after entering the full-speed braking range.
  if (dist_to_goal < brake_trigger_dist) {
    double remaining_length = 0.0;
    for (size_t i = seed.global_end_index + 1U; i < global_path_snapshot.size(); ++i) {
      PlanningDeadline::check();
      const auto & p0 = global_path_snapshot[i - 1U].pose.position;
      const auto & p1 = global_path_snapshot[i].pose.position;
      remaining_length += std::hypot(p1.x - p0.x, p1.y - p0.y);
    }
    const double v_brake = std::sqrt(std::max(0.0, 2.0 * amax * remaining_length));
    end_speed = std::min(end_speed, v_brake);
  }
  end_state.col(1) = tangent * end_speed;

  // 7.5 Initial guess Ps/Ts for optimizer (all cases).
  const int N = static_cast<int>(sparse_path.size()) - 1;
  VecDf local_vmaxs(N);
  bool used_shifted_seed = false;
  if (N > 0) {
    vec_Vec3f init_ps;
    VecDf init_ts(N);
    PTAllocation(sparse_path, start_state, end_speed, init_ps, init_ts, local_vmaxs);

    // The terminal boundary must respect the speed limit used for the last
    // segment. Recompute the time seed after reducing the boundary speed.
    if (local_vmaxs.size() > 0 && end_speed > local_vmaxs(local_vmaxs.size() - 1)) {
      end_speed = local_vmaxs(local_vmaxs.size() - 1);
      end_state.col(1) = tangent * end_speed;
      PTAllocation(sparse_path, start_state, end_speed, init_ps, init_ts, local_vmaxs);
    }

    if (state == PlanningState::HOT_START) {
      used_shifted_seed =
        utils::applyShiftedWarmStart(last_traj_snapshot, hot_start_t, sparse_path, init_ps, init_ts);
    }
    minco_optimizer_->setInitPsAndTs(init_ps, init_ts);
  }

  // 8. Optimize.
  const auto opt_start_steady =
    record_perf ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
  if (perf) {
    perf->local_search_time_ms =
      std::chrono::duration<double, std::milli>(opt_start_steady - replan_start).count();
  }
  const double opt_start_time = nowSeconds();
  DynamicRisk risk;
  if (full_ && dynamic_guard_ && context.pinnedQuery()) {
    const auto observation = dynamic_guard_->latestObservation();
    const auto & guard_config = dynamic_guard_->config;
    risk.toField = context.pinnedQuery()->toField;
    risk.horizon = std::min(guard_config.horizon, 1.5);
    risk.weight = 80.0 * minco_config.rho;
    if (observation && observation->snapshot.valid && observation->snapshot.frame == context.rogFrame()) {
      const auto & pos = current_pose.pose.position;
      const Eigen::Vector2d ego_pos_field = (risk.toField * Eigen::Vector3d(pos.x, pos.y, pos.z)).head<2>();
      const Eigen::Vector2d ego_vel_field = (risk.toField.linear() * getCurrentSpeed()).head<2>();
      for (const auto & track : observation->snapshot.tracks) {
        const double age = opt_start_time - track.hitStamp;
        const double speed = track.velocity.norm();
        if (!(speed > .15 && age >= 0. && age <= track.coastTime()) || !track.position.allFinite() ||
            !track.velocity.allFinite() || !track.size.allFinite()) {
          continue;
        }
        const Eigen::Vector2d velocity = track.velocity * std::min(1., 2.5 / speed);
        const Eigen::Vector2d centre = track.position.head<2>() + age * velocity;
        const double hard_radius = guard_config.radius + guard_config.targetRadiusFor(track.size);
        const Eigen::Vector2d to_ego = ego_pos_field - centre;
        const double dist = to_ego.norm();
        const Eigen::Vector2d forward = velocity / velocity.norm();
        const double head_on_proj = -ego_vel_field.dot(forward);
        const bool head_on = track.confirmed && dist > 1e-3 && (to_ego / dist).dot(forward) > 0.50 &&
                             head_on_proj > -0.05 && (speed + std::max(0.0, head_on_proj)) > 0.70;
        if (head_on) {
          risk.weight = 180.0 * minco_config.rho;
        }
        risk.targets.push_back({centre, velocity, hard_radius + (head_on ? .16 : .06)});
      }
    }
  }
  const DynamicRisk * risk_ptr = risk.targets.empty() ? nullptr : &risk;
  double final_cost =
    minco_optimizer_->optimize(sparse_path, start_state, end_state, local_vmaxs, opt_traj, risk_ptr);
  if (used_shifted_seed && !std::isfinite(final_cost)) {
    vec_Vec3f init_ps;
    VecDf init_ts;
    PTAllocation(sparse_path, start_state, end_speed, init_ps, init_ts, local_vmaxs);
    minco_optimizer_->setInitPsAndTs(init_ps, init_ts);
    final_cost =
      minco_optimizer_->optimize(sparse_path, start_state, end_state, local_vmaxs, opt_traj, risk_ptr);
  }
  double retry_scale = 1.0;
  bool validation_ok = std::isfinite(final_cost) &&
                       validateTrajectory(opt_traj, end_state.col(0), &retry_scale);
  if (!validation_ok && retry_scale > 1.0) {
    vec_Vec3f retry_points;
    for (int i = 1; i < opt_traj.getPieceNum(); ++i) {
      retry_points.push_back(opt_traj.getJuncPos(i));
    }
    minco_optimizer_->setInitPsAndTs(retry_points, opt_traj.getDurations() * retry_scale);
    RCLCPP_INFO(logger_, "[DynamicsRetry] stretching MINCO seed by %.3f", retry_scale);
    final_cost = minco_optimizer_->optimize(
      sparse_path, start_state, end_state, local_vmaxs, opt_traj, risk_ptr, true);
    validation_ok = std::isfinite(final_cost) && validateTrajectory(opt_traj, end_state.col(0));
    RCLCPP_INFO(logger_, "[DynamicsRetry] validated=%s", validation_ok ? "true" : "false");
  }
  if (perf) {
    perf->optimizer_time_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - opt_start_steady)
        .count();
  }

  // const double max_allowed_cost = 6000.0;
  // if (!std::isfinite(final_cost) || final_cost > max_allowed_cost) {
  if (!std::isfinite(final_cost)) {
    // RCLCPP_WARN(logger_,
    //   "[MincoPlanner] Rejecting new trajectory! Cost (%.2f) exceeds limit (%.2f).",
    //   final_cost,
    //   max_allowed_cost);

    if (visualizer_) {
      visualizer_->clearCandidateTrajectory("OPTIMIZER_FAILED");
    }

    bool has_last_traj = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      has_last_traj = has_last_traj_;
    }

    if (has_last_traj && isTrajSafe()) {
      if (!isTrajectoryTimeExpired(nowSeconds())) {
        std::cout << YELLOW
                  << "[MincoPlanner] Last trajectory is still valid and safe. Continuing to execute it."
                  << RESET << std::endl;
        return finish(PlanOutcome::KEPT_PREVIOUS, "NONE");
      }
      return finish(PlanOutcome::INFEASIBLE, "OPTIMIZER_FAILED");
    }
    return finish(PlanOutcome::INFEASIBLE, "OPTIMIZER_FAILED");
  }

  auto opt_end_time = nowSeconds();
  double opt_duration = opt_end_time - opt_start_time;
  std::cout << GREEN << "[MincoPlanner] Minco optimization time: " << opt_duration << " seconds, "
            << "cost: " << final_cost << RESET << std::endl;

  // 8.5 Quality gating (hard validation) before publishing.
  if (visualizer_) {
    visualizer_->updateCandidateTrajectory(
      opt_traj, opt_duration, validation_ok, validation_ok ? "NONE" : last_validation_failure_reason_);
  }

  if (!validation_ok) {
    std::cout << RED << "[MincoPlanner] Trajectory validation failed! Rejecting." << RESET << std::endl;
    return finish(PlanOutcome::UNSAFE, last_validation_failure_reason_);
  }

  double fallback_yaw = 0.0;
  if (start_state.col(1).head<2>().norm() > 1e-3) {
    fallback_yaw = std::atan2(start_state.col(1).y(), start_state.col(1).x());
  } else {
    fallback_yaw = getCurrentYawFromOdom();
  }

  // Slope-aware short-horizon yaw lock uses physical chassis attitude.
  double pitch = 0.0;
  ros_interfaces::ChassisWorldState chassis;
  if (getChassisState(chassis)) {
    const auto & orientation = chassis.pose.pose.orientation;
    const tf2::Quaternion rotation(orientation.x, orientation.y, orientation.z, orientation.w);
    double roll = 0.0, yaw = 0.0;
    tf2::Matrix3x3(rotation).getRPY(roll, pitch, yaw);
  }

  // Transit retains route/slope heading. The requested final orientation is
  // consumed separately by planTerminalPose after entering the arrival region.
  constexpr double slope_threshold = 0.1;
  if (std::abs(pitch) > slope_threshold && sparse_path.size() >= 2) {
    goal_yaw = std::atan2(end_state.col(1).y(), end_state.col(1).x());
  } else if (sparse_path.size() >= 2) {
    const Eigen::Vector2d tail_dir = (sparse_path.back() - sparse_path[sparse_path.size() - 2]).head<2>();
    if (tail_dir.norm() > 0.1) {
      goal_yaw = std::atan2(tail_dir.y(), tail_dir.x());
    } else {
      goal_yaw = getCurrentYawFromOdom();
    }
  } else {
    goal_yaw = getCurrentYawFromOdom();
  }

  traj_opt::Trajectory yaw_traj;
  const auto make_yaw_fallback = [&]() {
    Eigen::MatrixXd coefficients = Eigen::MatrixXd::Zero(3, 6);
    const double duration = std::max(0.02, opt_traj.getTotalDuration());
    coefficients(0, 5) = std::isfinite(fallback_yaw) ? fallback_yaw : 0.0;
    yaw_traj.clear();
    yaw_traj.emplace_back(duration, coefficients);
    yaw_traj.start_WT = opt_traj.start_WT;
  };
  if (use_yaw_opt_) {
    const bool yaw_success =
      optimizeYaw(start_state, opt_traj, yaw_traj, state, current_pose.pose, goal_yaw);
    if (!yaw_success) {
      std::cout << YELLOW
                << "[MincoPlanner] Yaw optimization failed. Falling back to constant yaw trajectory."
                << RESET << std::endl;

      make_yaw_fallback();
    }
  } else {
    make_yaw_fallback();
  }

  // 9. Publish and cache.
  const double t_step = 0.05;
  int steps = static_cast<int>(std::ceil(opt_traj.getTotalDuration() / t_step)) + 1;
  steps = std::max(2, steps);

  // Bound work in the later commit callback, including command metadata updates.
  if (steps > 4096) {
    return finish(PlanOutcome::INFEASIBLE, "TRAJECTORY_TOO_LONG");
  }
  auto command = utils::sampleOptimizedTrajectory(opt_traj, yaw_traj, 0, header_msg, steps, t_step);
  PlanningDeadline::check();

  if (visualizer_) {
    nav_msgs::msg::Path astar_path_msg;
    {
      std::lock_guard<std::mutex> path_lock(path_mutex_);
      if (!latest_global_path_.empty()) {
        astar_path_msg.header.stamp = latest_global_path_.front().header.stamp;
      }
      astar_path_msg.header.frame_id = output_frame_;
      astar_path_msg.poses = latest_global_path_;
    }
    visualizer_->update(sparse_path, backup_traj, opt_traj, opt_duration, astar_path_msg);
  }

  candidate_ = Candidate{std::move(opt_traj), std::move(yaw_traj), std::move(command)};
  return finish(PlanOutcome::COMMITTED, "NONE");
}

void MincoPlanner::PTAllocation(const std::vector<Eigen::Vector3d> & sparse_path,
  const Eigen::Matrix3d & start_state,
  double terminal_speed,
  vec_Vec3f & init_ps,
  VecDf & init_ts,
  VecDf & local_vmaxs) const
{
  const int N = static_cast<int>(sparse_path.size()) - 1;
  if (N <= 0) {
    init_ps.clear();
    init_ts.resize(0);
    local_vmaxs.resize(0);
    return;
  }

  const double global_vmax = std::max(0.0, minco_config.max_vel);
  const double amax = std::max(1e-3, minco_config.max_acc);
  const double kMinSegTime = 0.1;

  local_vmaxs.resize(N);
  local_vmaxs.setConstant(global_vmax);
  init_ts.resize(N);

  init_ps.clear();
  init_ps.reserve(static_cast<size_t>(std::max(0, N - 1)));
  for (int j = 0; j < (N - 1); ++j) {
    PlanningDeadline::check();
    init_ps.emplace_back(sparse_path[static_cast<size_t>(j + 1)]);
  }

  std::vector<double> seg_len(static_cast<size_t>(N), 0.0);
  for (int i = 0; i < N; ++i) {
    PlanningDeadline::check();
    const double dis =
      (sparse_path[static_cast<size_t>(i + 1)] - sparse_path[static_cast<size_t>(i)]).head<2>().norm();
    seg_len[static_cast<size_t>(i)] = (std::isfinite(dis) && dis > 0.0) ? dis : 0.0;
  }

  std::vector<double> remain_after(static_cast<size_t>(N), 0.0);
  for (int i = N - 2; i >= 0; --i) {
    PlanningDeadline::check();
    remain_after[static_cast<size_t>(i)] =
      remain_after[static_cast<size_t>(i + 1)] + seg_len[static_cast<size_t>(i + 1)];
  }

  std::vector<double> local_vmax_vec(static_cast<size_t>(N), global_vmax);
  for (int i = 0; i < N - 1; ++i) {
    PlanningDeadline::check();
    local_vmax_vec[static_cast<size_t>(i)] = utils::LimitLocalVel(sparse_path,
      i,
      global_vmax,
      minco_config.turn_angle_deadzone,
      minco_config.turn_angle_saturation,
      minco_config.min_turn_vel,
      minco_config.decay_power);
  }
  utils::VelPropogation(seg_len, amax, local_vmax_vec);
  for (int i = 0; i < N; ++i) {
    PlanningDeadline::check();
    local_vmaxs(i) = local_vmax_vec[static_cast<size_t>(i)];
  }

  double v_curr = start_state.col(1).head<2>().norm();
  if (!std::isfinite(v_curr) || v_curr < 0.0) {
    v_curr = 0.0;
  }

  for (int i = 0; i < N; ++i) {
    PlanningDeadline::check();
    const double L = seg_len[static_cast<size_t>(i)];
    const double remain = remain_after[static_cast<size_t>(i)];

    if (L <= 1e-6) {
      init_ts(i) = kMinSegTime;
      continue;
    }

    const double local_vmax = local_vmax_vec[static_cast<size_t>(i)];
    const double v_next = utils::ComputeNextSpeed(v_curr, L, remain, amax, local_vmax, terminal_speed);
    init_ts(i) = utils::ComputeSegmentTime(L, v_curr, v_next, local_vmax, amax, kMinSegTime);
    v_curr = v_next;
  }
}

bool MincoPlanner::makePlan(const geometry_msgs::msg::Pose & start,
  const geometry_msgs::msg::Pose & goal,
  double tolerance,
  std::function<bool()> cancel_checker,
  nav_msgs::msg::Path & plan)
{
  std::unique_lock<std::mutex> computation_lock(computation_mutex_, std::try_to_lock);
  if (!computation_lock.owns_lock()) {
    return false;
  }
  PlanningDeadline budget(planning_budget_sec_, [cancel_checker] {
    return cancel_checker && cancel_checker();
  });
  try {
    PlanningDeadline::check();
    if (!global_path_searcher_ || !mode_context_) {
      return false;
    }
    if (!global_path_searcher_->makePlan(start, goal, *mode_context_, tolerance, cancel_checker, plan)) {
      return false;
    }
    PlanningDeadline::check();
    std::lock_guard<std::mutex> path_lock(path_mutex_);
    latest_global_path_ = plan.poses;
    return true;
  } catch (const PlanningInterrupted &) {
    return false;
  }
}

std::vector<Eigen::Vector3d> MincoPlanner::extractLocalPath(const Eigen::Vector3d & cur_pos)
{
  if (!local_path_processor_ || !mode_context_) {
    return {};
  }
  geometry_msgs::msg::PoseStamped current_pose;
  current_pose.pose.position.x = cur_pos.x();
  current_pose.pose.position.y = cur_pos.y();
  current_pose.pose.position.z = cur_pos.z();
  std::vector<geometry_msgs::msg::PoseStamped> global_path_snapshot;
  {
    std::lock_guard<std::mutex> lock(path_mutex_);
    global_path_snapshot = latest_global_path_;
  }
  return local_path_processor_->buildSeed(global_path_snapshot, current_pose, *mode_context_).dense_path;
}

MincoPlanner::PlanningState MincoPlanner::determinePlanningState(
  const geometry_msgs::msg::Pose & start_pose,
  const traj_opt::Trajectory & previous,
  bool has_previous)
{
  if (!has_previous) {
    return PlanningState::COLD_START;
  }

  double now = nowSeconds() + 0.005;
  double t_dur = now - previous.start_WT;
  if (t_dur <= 0.0 || t_dur >= previous.getTotalDuration()) {
    std::cout << YELLOW << "[MincoPlanner] Hot Start Rejected: Invalid time duration (t_dur=" << t_dur
              << "s)" << RESET << std::endl;
    return PlanningState::COLD_START;
  }

  Eigen::Vector3d current_pos(start_pose.position.x, start_pose.position.y, 0.0);
  Eigen::Vector3d pred_pos = previous.getPos(t_dur);
  Eigen::Vector3d pred_vel = previous.getVel(t_dur);
  double tracking_error = (current_pos - pred_pos).norm();
  Eigen::Vector3d current_speed = getCurrentSpeed();
  double dynamic_error_threshold = 1.0 + 0.5 * current_speed.head<2>().norm();
  double vel_error = (current_speed - pred_vel).norm();
  if (tracking_error > dynamic_error_threshold) {
    std::cout << YELLOW << "[MincoPlanner] Large tracking error (" << tracking_error
              << "m). Restarting from measured state." << RESET << std::endl;
    return PlanningState::COLD_START;
  }

  if (vel_error > 1.0) {
    std::cout << YELLOW << "[MincoPlanner] Large velocity error (" << vel_error
              << "m/s). Restarting from measured state." << RESET << std::endl;
    return PlanningState::COLD_START;
  }

  return PlanningState::HOT_START;
}

void MincoPlanner::prepareColdStart(const geometry_msgs::msg::Pose & start_pose,
  Eigen::Matrix3d & start_state,
  const std::vector<Eigen::Vector3d> & sparse_path)
{
  start_state.setZero();
  start_state.col(0) = Eigen::Vector3d(start_pose.position.x, start_pose.position.y, 0.0);
  (void)sparse_path;
  Eigen::Vector3d real_speed = getCurrentSpeed();
  start_state.col(1) = real_speed;
}

bool MincoPlanner::optimizeYaw(const Eigen::Matrix3d & start_state,
  const traj_opt::Trajectory & pos_traj,
  traj_opt::Trajectory & out_yaw_traj,
  PlanningState state,
  const geometry_msgs::msg::Pose & current_pose,
  double goal_yaw)
{
  (void)current_pose;

  if (!yaw_opt_) {
    return false;
  }

  const double pos_dur = pos_traj.getTotalDuration();
  if (!(std::isfinite(pos_dur) && pos_dur > 1e-6)) {
    return false;
  }

  Eigen::Vector4d init_yaw_state = Eigen::Vector4d::Zero();
  Eigen::Vector4d goal_yaw_state = Eigen::Vector4d::Zero();

  bool use_hot_seed = false;
  if (state == PlanningState::HOT_START) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_last_yaw_traj_ && has_last_traj_) {
      const double t_dur = nowSeconds() - last_traj_.start_WT;
      const double yaw_dur = last_yaw_traj_.getTotalDuration();
      if (std::isfinite(t_dur) && std::isfinite(yaw_dur) && yaw_dur > 1e-6 && t_dur >= 0.0) {
        const double sample_t = std::min(t_dur, yaw_dur);
        init_yaw_state(0) = last_yaw_traj_.getPos(sample_t)(0);
        init_yaw_state(1) = last_yaw_traj_.getVel(sample_t)(0);
        init_yaw_state(2) = last_yaw_traj_.getAcc(sample_t)(0);
        use_hot_seed = true;
      }
    }
  }

  if (!use_hot_seed) {
    if (start_state.col(1).head<2>().norm() > 0.1) {
      init_yaw_state(0) = std::atan2(start_state.col(1).y(), start_state.col(1).x());
    } else {
      init_yaw_state(0) = getCurrentYawFromOdom();
    }
    init_yaw_state(1) = 0.0;
  }

  if (!std::isfinite(goal_yaw)) {
    goal_yaw = init_yaw_state(0);
  }
  const double yaw_err =
    std::atan2(std::sin(goal_yaw - init_yaw_state(0)), std::cos(goal_yaw - init_yaw_state(0)));
  goal_yaw_state(0) = init_yaw_state(0) + yaw_err;
  goal_yaw_state(1) = 0.0;

  return yaw_opt_->optimize(init_yaw_state, goal_yaw_state, pos_traj, out_yaw_traj, 5, false, true);
}

// -----------------------------------------------------------------------------
// 5) Helpers / callbacks / getters
// -----------------------------------------------------------------------------

bool MincoPlanner::validateTrajectory(const traj_opt::Trajectory & traj,
  const Eigen::Vector3d & expected_end_pos,
  double * retry_scale)
{
  if (retry_scale) {
    *retry_scale = 1.0;
  }
  last_validation_failure_reason_ = "KINEMATIC_VIOLATION";
  constexpr double kDt = 0.05;
  constexpr double kSevereScale = 1.45;

  const double dur = traj.getTotalDuration();
  if (!(std::isfinite(dur) && dur > 1e-6)) {
    std::cout << YELLOW << "[MincoPlanner] validateTrajectory: invalid duration." << RESET << std::endl;
    last_validation_failure_reason_ = "OPTIMIZER_FAILED";
    return false;
  }

  const double vmax = minco_config.max_vel;
  const double amax = minco_config.max_acc;
  if (!(std::isfinite(vmax) && std::isfinite(amax) && vmax > 1e-6 && amax > 1e-6)) {
    std::cout << YELLOW << "[MincoPlanner] validateTrajectory: invalid vmax/amax config." << RESET
              << std::endl;
    last_validation_failure_reason_ = "KINEMATIC_VIOLATION";
    return false;
  }

  const double vmax_severe = kSevereScale * vmax;
  const double amax_severe = kSevereScale * amax;

  // Measure the full candidate before sizing the single retry.
  double peak_v = 0.0;
  double peak_a = 0.0;
  for (double t = 0.0;; t = std::min(t + kDt, dur)) {
    PlanningDeadline::check();
    const Eigen::Vector3d v = traj.getVel(t);
    const Eigen::Vector3d a = traj.getAcc(t);
    if (!(v.allFinite() && a.allFinite())) {
      std::cout << YELLOW << "[MincoPlanner] validateTrajectory: non-finite v/a." << RESET << std::endl;
      last_validation_failure_reason_ = "KINEMATIC_VIOLATION";
      return false;
    }
    peak_v = std::max(peak_v, v.norm());
    peak_a = std::max(peak_a, a.norm());
    if (t >= dur) {
      break;
    }
  }

  // 2) Goal reachability.
  const Eigen::Vector3d end_pos = traj.getPos(dur);
  if (!end_pos.allFinite()) {
    std::cout << YELLOW << "[MincoPlanner] validateTrajectory: non-finite end position." << RESET
              << std::endl;
    last_validation_failure_reason_ = "KINEMATIC_VIOLATION";
    return false;
  }

  const double goal_err = (end_pos - expected_end_pos).norm();
  if (!(std::isfinite(goal_err) && goal_err <= traj_goal_tolerance_)) {
    std::cout << YELLOW << "[MincoPlanner] validateTrajectory: goal not reached. err=" << goal_err
              << " tol=" << traj_goal_tolerance_ << RESET << std::endl;
    last_validation_failure_reason_ = "KINEMATIC_VIOLATION";
    return false;
  }

  // 3) Collision safety.
  if (!checkCollision(traj)) {
    std::cout << YELLOW << "[MincoPlanner] validateTrajectory: collision detected." << RESET << std::endl;
    last_validation_failure_reason_ = "COLLISION";
    return false;
  }

  if (peak_v > vmax_severe || peak_a > amax_severe) {
    std::cout << YELLOW << "[MincoPlanner] validateTrajectory: severe dynamics violation."
              << " |v|=" << peak_v << " (limit=" << vmax_severe << ")" << ", |a|=" << peak_a
              << " (limit=" << amax_severe << ")" << RESET << std::endl;
    if (retry_scale) {
      *retry_scale = std::clamp(std::max(peak_v / vmax, std::sqrt(peak_a / amax)) * 1.10, 1.15, 2.5);
    }
    return false;
  }
  return true;
}

bool MincoPlanner::checkCollision()
{
  return checkReference(nullptr);
}

bool MincoPlanner::checkReference(const char ** failure)
{
  if (!safety_checker_) {
    if (failure)
      *failure = "checker_missing";
    return false;
  }

  // Snapshot trajectory under mutex to avoid data races with ReplanLocal().
  traj_opt::Trajectory traj_snapshot;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_last_traj_) {
      return true;
    }
    traj_snapshot = last_traj_;
  }

  const double dur = traj_snapshot.getTotalDuration();
  if (!(std::isfinite(dur) && dur > 1e-6)) {
    if (failure)
      *failure = "invalid_duration";
    return false;
  }

  const double elapsed = std::max(0.0, nowSeconds() - traj_snapshot.start_WT);
  if (elapsed >= dur) {
    if (failure)
      *failure = "traj_expired";
    return false;
  }
  // Translation tracking selects the spatially nearest sample. Elapsed
  // time alone cannot prove that an earlier interval is behind the robot.
  if (failure)
    *failure = "static_collision";
  return safety_checker_->checkTrajectory(traj_snapshot) &&
         (!guarding() ||
           checkGuard(traj_snapshot, opt_trajectory_id_, traj_snapshot.start_WT, false, failure));
}

bool MincoPlanner::checkCollision(const traj_opt::Trajectory & traj)
{
  if (!safety_checker_) {
    return false;
  }

  const double dur = traj.getTotalDuration();
  if (!(std::isfinite(dur) && dur > 1e-6)) {
    return false;
  }

  return safety_checker_->checkTrajectory(traj);
}

void MincoPlanner::safetyTimerCallback()
{
  bool safe = false;
  const char * reason = "safety_check";
  try {
    PlanningDeadline budget(safety_budget_sec_, [] {
      return false;
    });
    safe = checkReference(guardTrace_ ? &reason : nullptr);
    PlanningDeadline::check();
  } catch (const PlanningInterrupted &) {
    safe = false;
    reason = "safety_timeout";
    RCLCPP_WARN(logger_, "Safety check budget exhausted; revoking reference");
  }
  if (!safe) {
    // Do not wait for the next optimization attempt to stop an unsafe reference.
    if (guarding())
      beginBraking(reason);
    else
      invalidateTrajectory();
    return;
  }
  // A missing trajectory is not a new safety certificate.
  traj_opt::Trajectory diagnostic;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_last_traj_)
      return;
    is_traj_safe_.store(true);
    if (!dynamic_guard_ || guarding())
      return;
    diagnostic = last_traj_;
  }
  // Shadow work is deliberately outside both release and safety deadlines.
  checkGuard(diagnostic, opt_trajectory_id_, diagnostic.start_WT, false);
}

void MincoPlanner::publishEmergencyStop(const geometry_msgs::msg::PoseStamped & current_pose)
{
  std_msgs::msg::Header header_msg;
  header_msg.frame_id = output_frame_;
  header_msg.stamp = node_.lock()->now();

  Eigen::Matrix3d start_state;
  prepareColdStart(current_pose.pose, start_state, std::vector<Eigen::Vector3d>{});
  std::lock_guard<std::mutex> lock(mutex_);
  if (has_last_traj_) {
    const double t_dur = nowSeconds() - last_traj_.start_WT;
    const double total = last_traj_.getTotalDuration();
    if (std::isfinite(t_dur) && std::isfinite(total) && t_dur >= 0.0 && t_dur <= total) {
      start_state.col(1) = last_traj_.getVel(t_dur);
      start_state.col(2) = last_traj_.getAcc(t_dur);
    }
  }

  const double current_yaw = getCurrentYawFromOdom();
  traj_opt::Trajectory backup_traj = generateBackupTraj(start_state);
  utils::publishBackupTrajectory(
    backup_traj, opt_path_pub_, opt_trajectory_id_, header_msg, 20, 0.1, current_yaw);
}

traj_opt::Trajectory MincoPlanner::generateBackupTraj(const Eigen::Matrix3d & start_state)
{
  auto make_stop_traj = [&start_state]() -> traj_opt::Trajectory {
    traj_opt::Trajectory stop_traj;
    const Eigen::Vector3d p = start_state.col(0);

    Eigen::MatrixXd cMat(3, 6);
    cMat.setZero();
    cMat.col(5) = p;

    // Two very short constant pieces ("2 points" semantics).
    stop_traj.emplace_back(0.2, cMat);
    stop_traj.emplace_back(0.2, cMat);
    return stop_traj;
  };

  if (!corridor_gen_ || !backup_opt_) {
    std::cout << RED << "[MincoPlanner] Backup optimizer not initialized!" << RESET << std::endl;
    return make_stop_traj();
  }

  // Step 1: Generate SFC (safe box).
  auto safe_poly = corridor_gen_->generateSafeBox(start_state.col(0), 1.0);

  // Step 2: Setup backup optimizer.
  backup_opt_->setInitState(start_state);
  backup_opt_->setStopConstraints();
  backup_opt_->setPolygons({safe_poly});

  // Step 3: Optimize.
  traj_opt::Trajectory backup_traj;
  bool success = backup_opt_->optimize(backup_traj);

  // Step 4: Return.
  if (success) {
    return backup_traj;
  }

  std::cout << RED << "[MincoPlanner] Backup trajectory optimization failed, fallback to stop." << RESET
            << std::endl;
  return make_stop_traj();
}

bool MincoPlanner::consumePendingGoal(geometry_msgs::msg::PoseStamped & goal_out)
{
  std::lock_guard<std::mutex> lk(goal_mutex_);
  if (!has_pending_goal_) {
    return false;
  }
  goal_out = pending_goal_;
  has_pending_goal_ = false;
  return true;
}

void MincoPlanner::cancelGoal()
{
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  std::lock_guard<std::mutex> lk(goal_mutex_);
  has_pending_goal_ = false;
  last_accepted_goal_.reset();
  last_candidate_unsafe_.store(false);
  invalidateTrajectory();
  if (fsm_) {
    fsm_->cancelGoal();
  }
}

void MincoPlanner::invalidateTrajectory(bool planning_failed)
{
  std::lock_guard<std::recursive_mutex> control_lock(control_mutex_);
  invalidatePlanning();
  if (guarding())
    dynamic_guard_->gate->revoke();
  // The guide path is a computation cache; revocation must not wait for the
  // worker's path copy. A restart/new goal always requests a fresh global search.
  std::lock_guard<std::mutex> lk(mutex_);
  has_last_traj_ = false;
  has_last_yaw_traj_ = false;
  last_terminal_stop_ = false;
  is_traj_safe_.store(false);
  ++opt_trajectory_id_;

  if (opt_path_pub_) {
    ros_interfaces::msg::MpcPositionCommand invalidated;
    if (const auto node = node_.lock()) {
      invalidated.header.stamp = node->now();
    }
    invalidated.header.frame_id = output_frame_;
    // A failure notice also revokes the reference; the controller then fails FollowPath.
    invalidated.command_flag = planning_failed
                                 ? ros_interfaces::msg::MpcPositionCommand::PLANNING_FAILED_COMMAND
                                 : ros_interfaces::msg::MpcPositionCommand::BLOCK_COMMAND;
    opt_path_pub_->publish(invalidated);
  }
}

double MincoPlanner::nowSeconds() const
{
  const auto node = node_.lock();
  return node ? node->get_clock()->now().seconds() : 0.0;
}

double MincoPlanner::getTrajectoryRemainTime() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_last_traj_) {
    return 0.0;
  }
  double passed_time = nowSeconds() - last_traj_.start_WT;
  return std::max(0.0, last_traj_.getTotalDuration() - passed_time);
}

bool MincoPlanner::getChassisState(ros_interfaces::ChassisWorldState & state) const
{
  nav_msgs::msg::Odometry odom;
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (!has_latest_odom_) {
      return false;
    }
    odom = latest_odom_;
  }
  if (odom.header.frame_id == planning_frame_) {
    state = ros_interfaces::chassisStateInWorld(odom);
    return true;
  }
  if (!tf_ || odom.header.frame_id.empty()) {
    return false;
  }
  try {
    const auto transform =
      tf_->lookupTransform(planning_frame_, odom.header.frame_id, rclcpp::Time(odom.header.stamp));
    state = ros_interfaces::chassisStateInWorld(odom, transform);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(logger_,
      *rclcpp::Clock::make_shared(),
      2000,
      "[MincoPlanner] Chassis state transform %s -> %s failed: %s",
      odom.header.frame_id.c_str(),
      planning_frame_.c_str(),
      ex.what());
    return false;
  }
}

bool MincoPlanner::getRobotPose(geometry_msgs::msg::PoseStamped & pose) const
{
  ros_interfaces::ChassisWorldState state;
  if (!getChassisState(state)) {
    return false;
  }
  pose = state.pose;
  return true;
}

bool MincoPlanner::checkGoalReached(const geometry_msgs::msg::PoseStamped & current_pose)
{
  std::lock_guard<std::mutex> lock(path_mutex_);
  if (latest_global_path_.empty()) {
    return false;
  }

  const auto & goal = latest_global_path_.back().pose.position;
  const double dx = current_pose.pose.position.x - goal.x;
  const double dy = current_pose.pose.position.y - goal.y;
  const double dist = std::hypot(dx, dy);
  return std::isfinite(dist) && dist <= traj_goal_tolerance_;
}

Eigen::Vector3d MincoPlanner::getCurrentSpeed() const
{
  ros_interfaces::ChassisWorldState state;
  if (!getChassisState(state)) {
    return Eigen::Vector3d::Zero();
  }
  return Eigen::Vector3d(state.linear.x, state.linear.y, state.linear.z);
}

double MincoPlanner::getCurrentYawFromOdom() const
{
  ros_interfaces::ChassisWorldState state;
  return getChassisState(state) ? state.yaw : 0.0;
}

bool MincoPlanner::isTrajectoryTimeExpired(double now_s) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_last_traj_) {
    return true;
  }
  const double end_s = last_traj_.start_WT + last_traj_.getTotalDuration();
  return now_s > end_s;
}

double MincoPlanner::getEsdfDistance(const Eigen::Vector3d & pos) const
{
  PlanningDeadline::check();
  return safety_checker_ ? safety_checker_->getDistance(pos) : 0.0;
}

bool MincoPlanner::publishEscapeCommand(
  const geometry_msgs::msg::PoseStamped & current_pose, const Eigen::Vector2d & escape_vel)
{
  // Recovery refreshes this short constant-velocity command each tick.
  // A direction computed earlier cannot authorize driving out of the map.
  constexpr double duration = .5;
  Eigen::MatrixXd coefficients = Eigen::MatrixXd::Zero(3, 6);
  coefficients(0, 5) = current_pose.pose.position.x;
  coefficients(1, 5) = current_pose.pose.position.y;
  coefficients.col(4).head<2>() = escape_vel;
  traj_opt::Trajectory escape;
  escape.emplace_back(duration, coefficients);
  if (!checkCollision(escape)) {
    clearRecoveryDebugVisualization();
    invalidateTrajectory();
    return false;
  }
  if (visualizer_) {
    visualizer_->publishRecoveryDebug(current_pose, escape_vel, duration);
  }
  coefficients.setZero();
  coefficients(0, 5) = getCurrentYawFromOdom();
  traj_opt::Trajectory yaw;
  yaw.emplace_back(duration, coefficients);
  std_msgs::msg::Header header;
  header.frame_id = output_frame_;
  header.stamp = node_.lock()->now();
  utils::publishOptimizedTrajectory(escape, yaw, opt_path_pub_, opt_trajectory_id_, header, 10, .05);
  return true;
}

void MincoPlanner::clearRecoveryDebugVisualization()
{
  if (visualizer_) {
    visualizer_->clearRecoveryDebug();
  }
}

}  // namespace minco_planner
