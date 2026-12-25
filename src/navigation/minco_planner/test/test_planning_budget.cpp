#include "minco_core/components/dynamic_guard.hpp"
#include "minco_core/components/velocity_field.hpp"
#include "minco_core/minco_planner.hpp"
#include "minco_core/planning_deadline.hpp"
#include "rog_map/query_adapter.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <future>
#include <gtest/gtest.h>
#include <initializer_list>
#include <limits>
#include <numeric>
#include <rcl/time.h>
#include <rcutils/logging.h>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

using namespace std::chrono_literals;

namespace minco_planner {

class MincoPlannerTestPeer
{
public:
  static void initialize(
    MincoPlanner & p, const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, bool start_worker = true)
  {
    p.node_ = node;
    p.output_frame_ = p.planning_frame_ = "map";
    p.active_ = p.execution_enabled_ = true;
    auto publisher = node->create_publisher<ros_interfaces::msg::MpcPositionCommand>("test_reference", 1);
    publisher->on_activate();
    p.opt_path_pub_ = publisher;
    // Simulated candidate commits also require a valid, current map.
    installSafety(p, std::make_shared<StaticPriorCostmap>(40, 40, 1., -5., -5.));
    if (start_worker) {
      p.startPlanningWorker();
    }
  }

  static bool updateDuringComputation(MincoPlanner & p, bool tune)
  {
    p.name_ = "planner";
    std::lock_guard<std::mutex> lock(p.computation_mutex_);
    return std::async(std::launch::async, [&] {
      std::vector<rclcpp::Parameter> update = {rclcpp::Parameter("prior_map.yaml_filename", "new.yaml"),
        rclcpp::Parameter("planner.rog_map.projection.prior_map.yaml_path", "new.yaml"),
        rclcpp::Parameter("planner.rog_map.projection.prior_map.pgm_path", "")};
      if (tune) {
        update.emplace_back("planner.minco_optimizer.max_velocity", 1.5);
      }
      return p.onSetParameters(update).successful;
    }).get();
  }

  static void readyCandidate(MincoPlanner & p,
    bool old = false,
    double duration = 1.0,
    double velocity = 0.0,
    double acceleration = 0.0,
    double y = 0.0)
  {
    Eigen::MatrixXd coefficients = Eigen::MatrixXd::Zero(3, 6);
    coefficients(0, 5) = 1.0;
    coefficients(0, 4) = velocity;
    coefficients(0, 3) = 0.5 * acceleration;
    coefficients(1, 5) = y;
    traj_opt::Trajectory traj;
    traj.emplace_back(duration, coefficients);
    std_msgs::msg::Header header;
    header.frame_id = p.output_frame_;
    auto command = utils::sampleOptimizedTrajectory(
      traj, traj, 0, header, static_cast<int>(std::ceil(duration / 0.05)) + 1, 0.05);
    std::lock_guard<std::mutex> lock(p.planning_mutex_);
    p.pending_planning_request_.reset();
    p.candidate_ = MincoPlanner::Candidate{traj, traj, command};
    p.computing_version_ = p.planning_version_.load();
    p.computed_at_ = std::chrono::steady_clock::now() - (old ? 200ms : 0ms);
    p.planning_result_ = MincoPlanner::PlanOutcome::COMMITTED;
    p.planning_result_ready_.store(true);
  }

  // Simulates the worker finishing the pending request without a candidate.
  static void readyOutcome(MincoPlanner & p, MincoPlanner::PlanOutcome outcome, bool global_search)
  {
    std::lock_guard<std::mutex> lock(p.planning_mutex_);
    p.pending_planning_request_.reset();
    p.candidate_.reset();
    p.computing_version_ = p.planning_version_.load();
    p.computing_global_search_ = global_search;
    p.computed_at_ = std::chrono::steady_clock::now();
    p.planning_result_ = outcome;
    p.planning_result_ready_.store(p.planning_result_.has_value());
  }

  static void generateTrajectory(MincoPlanner & p, double goalX = 10.)
  {
    p.latest_odom_.header.frame_id = "map";
    p.latest_odom_.pose.pose.position.x = 1.0;
    p.latest_odom_.pose.pose.orientation.w = 1.0;
    p.has_latest_odom_ = true;
    p.recovery_server_ = std::make_shared<RecoverServer>();
    p.planner_handle_ = MincoPlanner::Ptr(&p, [](MincoPlanner *) {
    });
    p.fsm_ = std::make_unique<MincoFsm>(p.planner_handle_, p.recovery_server_);
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = goalX;
    goal.pose.orientation.w = 1.0;
    ASSERT_EQ(p.createPlan(goal, goal, {}).poses.size(), 2U);
    p.fsm_->callMainFsmOnce();
    ASSERT_EQ(p.fsm_->getState(), MincoFsm::State::GENERATE_TRAJ);
  }

  static void followTrajectory(MincoPlanner & p, double duration = 5.0)
  {
    generateTrajectory(p);
    readyCandidate(p, false, duration);
    p.fsm_->callMainFsmOnce();
    ASSERT_EQ(p.fsm_->getState(), MincoFsm::State::FOLLOW_TRAJ);
  }
  static void tick(MincoPlanner & p) { p.fsm_->callMainFsmOnce(); }
  static MincoFsm::State state(const MincoPlanner & p) { return p.fsm_->getState(); }
  static int recoveryFailures(const MincoPlanner & p) { return p.recovery_server_->consecutiveFailures(); }
  static void recordRecoveryFailure(MincoPlanner & p)
  {
    p.recovery_server_->onReplanFailure(p.nowSeconds());
  }
  // Answers every submitted request with INFEASIBLE until the FSM fails the goal.
  // Returns the simulated time at which FAILED was reached, or nullopt.
  static std::optional<double> failUntilGoalFails(
    MincoPlanner & p, const std::function<void(double)> & set_time, double t0, double limit_s)
  {
    for (double t = t0; t < t0 + limit_s; t += 0.05) {
      set_time(t);
      tick(p);
      if (state(p) == MincoFsm::State::FAILED) {
        return t;
      }
      if (requestedGlobalSearch(p).has_value()) {
        readyOutcome(p, MincoPlanner::PlanOutcome::INFEASIBLE, *requestedGlobalSearch(p));
      }
    }
    return std::nullopt;
  }
  static std::optional<bool> requestedGlobalSearch(MincoPlanner & p)
  {
    if (!p.pending_planning_request_) {
      return std::nullopt;
    }
    return p.pending_planning_request_->global_search;
  }
  static void setRobotX(MincoPlanner & p, double x) { p.latest_odom_.pose.pose.position.x = x; }
  static bool usesColdStart(MincoPlanner & p)
  {
    return p.determinePlanningState(p.latest_odom_.pose.pose, p.last_traj_, true) ==
           MincoPlanner::PlanningState::COLD_START;
  }
  static void markUnsafe(MincoPlanner & p) { p.is_traj_safe_.store(false); }
  static auto poll(MincoPlanner & p) { return p.pollPlanResult(); }
  static double trajectoryStart(const MincoPlanner & p) { return p.last_traj_.start_WT; }

  static bool hasTrajectory(const MincoPlanner & p) { return p.has_last_traj_; }
  static void enable(MincoPlanner & p) { p.execution_enabled_ = true; }
  static void startCallbacks(MincoPlanner & p, const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
  {
    p.configureControlCallbacks(node);
    p.fsm_timer_->reset();
    p.result_poll_timer_->reset();
    p.safety_timer_->reset();
  }
  static bool stopped(MincoPlanner & p)
  {
    std::lock_guard<std::recursive_mutex> lock(p.control_mutex_);
    return !p.execution_enabled_ && !p.has_last_traj_;
  }

  static std::future<void> longComputation(MincoPlanner & p)
  {
    std::promise<void> started;
    auto ready = started.get_future();
    std::thread([&p, started = std::move(started)]() mutable {
      std::unique_lock<std::mutex> computation_lock(p.computation_mutex_);
      started.set_value();
      (void)p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false);
      const auto version = p.planning_version_.load();
      while (version == p.planning_version_.load()) {
        std::this_thread::sleep_for(1ms);
      }
    }).detach();
    return ready;
  }
  static bool workerRunning(MincoPlanner & p)
  {
    std::lock_guard<std::mutex> lock(p.planning_mutex_);
    return p.planning_worker_busy_ || p.pending_planning_request_.has_value();
  }
  static bool workerStopped(MincoPlanner & p)
  {
    const auto deadline = std::chrono::steady_clock::now() + 100ms;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(p.planning_mutex_);
        if (!p.planning_worker_busy_ && !p.pending_planning_request_.has_value()) {
          return true;
        }
      }
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  static void installSafety(MincoPlanner & p, const std::shared_ptr<rog_map::MapQueryInterface> & query)
  {
    p.safety_checker_ = std::make_unique<TrajectorySafetyChecker>();
    p.safety_checker_->configure(0.1, 0.05, p.logger_);
    p.safety_checker_->setQuery(query);
    p.safety_budget_sec_ = 0.005;
  }

  static void configureOptimization(
    MincoPlanner & p, const std::shared_ptr<rog_map::MapQueryInterface> & query, double lookahead)
  {
    p.traj_goal_tolerance_ = 0.3;
    p.minco_config.max_vel = 3.0;
    p.minco_config.max_acc = 2.0;
    p.minco_config.safe_dist = 0.35;
    p.minco_config.rho = 100.0;
    p.minco_config.magnitudeBounds = Eigen::Vector3d(0.35, 3.0, 2.0);
    p.minco_config.penaltyWeights = Eigen::VectorXd(5);
    p.minco_config.penaltyWeights << 50000.0, 1500.0, 1500.0, 100.0, 50.0;
    p.minco_config.time_allocation_iters = 15;
    p.minco_config.opt_accuracy = 1e-3;
    p.minco_config.print_optimizer_log = false;
    p.minco_optimizer_ = std::make_unique<MincoOptimizer>(p.minco_config);
    p.minco_optimizer_->setMap(query);
    p.mode_params_.planner_mode = "EXPLORATION";
    p.mode_params_.rog_frame = "map";
    p.mode_params_.exploration_boundary_margin = 0.0;
    p.mode_context_ = std::make_unique<PlannerModeContext>();
    p.mode_context_->configure(p.mode_params_, query, nullptr, nullptr, p.logger_);
    p.local_path_processor_ = std::make_unique<LocalPathProcessor>();
    p.local_path_processor_->configure(lookahead, 3.0, 2.0, 0.3, p.logger_);
    installSafety(p, query);
    p.use_yaw_opt_ = false;
    p.latest_odom_.header.frame_id = p.planning_frame_;
    p.latest_odom_.child_frame_id = "base_link";
    p.latest_odom_.pose.pose.orientation.w = 1.0;
    p.latest_odom_.twist.twist.linear.x = 1.0;
    p.has_latest_odom_ = true;
  }

  static void configureGlobalSearch(MincoPlanner & p,
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::shared_ptr<rog_map::MapQueryInterface> & query)
  {
    configureOptimization(p, query, 6.0);
    p.astar_planner_ = std::make_unique<Astar>(query->sizeX(), query->sizeY());
    p.smac_planner_ = std::make_unique<smac::SmacPlanner2DSimple>();
    p.smac_planner_->configure(node);
    p.smac_planner_->setParameters(false, 1000000, 0.3);
    p.global_path_searcher_ = std::make_unique<GlobalPathSearcher>();
    p.global_path_searcher_->configure(
      nullptr, p.astar_planner_.get(), p.smac_planner_.get(), true, false, 0.3, p.logger_);
    p.global_path_searcher_->setQuery(query);
  }

  static PlannerModeContext velocityContext(MincoPlanner & p, const VelocityTarget & target)
  {
    p.mode_params_.collisionDistance = .321;
    auto map = p.mode_context_->dynamicQuery();
    p.mode_context_->configure(p.mode_params_, map, nullptr, nullptr, p.logger_);
    p.smac_planner_->setCollisionDistance(.321);
    p.safety_checker_->configure(.321, .05, p.logger_);
    auto context = *p.mode_context_;
    EXPECT_TRUE(context.pinQueries());
    context.bindVelocityField({target});
    return context;
  }

  static bool search(MincoPlanner & p,
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const PlannerModeContext & context)
  {
    return p.PlanGlobalPath(start, goal, context);
  }

  static LocalPathSeed seed(
    MincoPlanner & p, const geometry_msgs::msg::PoseStamped & start, const PlannerModeContext & context)
  {
    return p.local_path_processor_->buildSeed(p.latest_global_path_, start, context);
  }

  static auto replanFromBraking(
    MincoPlanner & p, const geometry_msgs::msg::PoseStamped & start, const PlannerModeContext & context)
  {
    return p.ReplanLocal(start, context, true);
  }

  static void setMotion(MincoPlanner & p, double yaw, double speed = 0.0)
  {
    p.latest_odom_.header.frame_id = p.planning_frame_;
    p.latest_odom_.child_frame_id = "base_link";
    p.latest_odom_.pose.pose.orientation.z = std::sin(yaw / 2.0);
    p.latest_odom_.pose.pose.orientation.w = std::cos(yaw / 2.0);
    p.latest_odom_.twist.twist.linear.x = speed;
  }
  static void terminalGuard(MincoPlanner & p, bool enforce = true)
  {
    GuardConfig config{.321, .36, .2, 2.7, 1.5, 1.5, 3.};
    config.enforce = enforce;
    p.dynamic_guard_ = std::make_shared<DynamicGuard>(config, std::make_shared<DynamicGuard::Gate>());
  }

  static MincoPlanner::PlanOutcome terminal(MincoPlanner & p,
    Eigen::Vector2d start,
    Eigen::Vector2d velocity,
    Eigen::Vector2d end,
    double max_velocity = 1.25)
  {
    p.candidate_.reset();
    p.minco_config.max_vel = max_velocity;
    p.minco_config.max_acc = 1.8;
    setMotion(p, 0., velocity.x());
    p.latest_odom_.twist.twist.linear.y = velocity.y();
    geometry_msgs::msg::PoseStamped pose, goal;
    pose.header.frame_id = goal.header.frame_id = "map";
    pose.pose.orientation.w = goal.pose.orientation.w = 1.;
    pose.pose.position.x = start.x();
    pose.pose.position.y = start.y();
    goal.pose.position.x = end.x();
    goal.pose.position.y = end.y();
    return p.planTerminalPose(pose, goal);
  }

  static const auto & terminalCandidate(const MincoPlanner & p) { return p.candidate_; }

  // Use the real foreground worker, pinned map, execution gate and control-side poll.
  static bool configureGuardedScene(MincoPlanner & p,
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::shared_ptr<rog_map::MapQueryInterface> & prior)
  {
    initialize(p, node, false);
    configureOptimization(p, prior, 6.);
    terminalGuard(p);
    setMotion(p, 0.);
    p.full_ = true;
    auto field = std::make_shared<rog_map::MapSnapshot>();
    field->width = field->height = 120;
    field->resolution = .1;
    field->origin_x = field->origin_y = -4.;
    field->field_stale = false;
    field->stamp = field->field_stamp = 10.;
    field->snapshot_sequence = field->field_sequence = 1;
    field->values.assign(120 * 120, 0);
    field->distances.assign(120 * 120, 3.);
    auto map = std::make_shared<rog_map::QueryAdapter>();
    map->update(field, nullptr);
    p.map_ = map;
    p.mode_params_.planner_mode = "PRIORMAP";
    p.mode_context_->configure(p.mode_params_, map, prior, nullptr, p.logger_);
    rog_map::ForegroundObservation scan;
    scan.valid = true;
    scan.instance = scan.mapSequence = 1;
    scan.stamp = scan.odomStamp = 10.;
    scan.sensor = {1.f, 0.f, 0.f};
    scan.range.fill(6.f);
    auto & guard = *p.dynamic_guard_;
    guard.chassis(10., scan.sensor, Eigen::Vector2d::Zero());
    guard.observe(std::move(scan));
    const auto until = std::chrono::steady_clock::now() + 1s;
    while (std::chrono::steady_clock::now() < until) {
      if (auto view = guard.capture(10., field)) {
        p.requestGeneration_ = view->snapshot.generation;
        return view->snapshot.tracks.empty();
      }
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  static PlanningQuery fieldWith(MincoPlanner & p, std::initializer_list<Eigen::Vector3d> obstacles)
  {
    auto field = std::make_shared<rog_map::MapSnapshot>(*PlanningQuery::capture(p.map_).field);
    field->field_stamp = field->stamp = p.nowSeconds();
    field->field_sequence = ++field->snapshot_sequence;
    for (int y = 0; y < field->height; ++y)
      for (int x = 0; x < field->width; ++x) {
        const Eigen::Vector3d point(field->origin_x + (x + .5) * field->resolution,
          field->origin_y + (y + .5) * field->resolution,
          0.);
        double distance = 3.;
        for (const auto & obstacle : obstacles)
          distance = std::min(distance, (point - obstacle).norm());
        field->distances[y * field->width + x] = distance;
      }
    std::dynamic_pointer_cast<rog_map::QueryAdapter>(p.map_)->update(field, nullptr);
    return PlanningQuery::capture(p.map_);
  }

  static bool nextFrame(MincoPlanner & p, Eigen::Vector3d position, double speed = 0.)
  {
    const auto field = PlanningQuery::capture(p.map_).field;
    rog_map::ForegroundObservation scan;
    scan.valid = true;
    scan.instance = 1;
    scan.mapSequence = field->snapshot_sequence;
    scan.stamp = scan.odomStamp = p.nowSeconds();
    scan.sensor = position.cast<float>();
    scan.range.fill(6.f);
    auto & guard = *p.dynamic_guard_;
    guard.chassis(scan.stamp, scan.sensor, {speed, 0.});
    guard.observe(std::move(scan));
    const auto until = std::chrono::steady_clock::now() + 1s;
    while (std::chrono::steady_clock::now() < until) {
      auto view = guard.capture(p.nowSeconds(), field);
      if (view && view->snapshot.mapSequence == field->snapshot_sequence)
        return view->snapshot.generation == p.requestGeneration_;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  static const auto & reference(const MincoPlanner & p) { return p.last_traj_; }
  static bool gate(MincoPlanner & p, uint32_t id, double stamp)
  {
    bool allowed = false;
    p.dynamic_guard_->gate->publish(id, stamp, p.nowSeconds(), 0., 0., 0., [&](bool ok) {
      allowed = ok;
    });
    return allowed;
  }

  static uint32_t referenceId(const MincoPlanner & p) { return p.opt_trajectory_id_; }
  static void brake(MincoPlanner & p) { p.beginBraking("test"); }
  static void startWorker(MincoPlanner & p) { p.startPlanningWorker(); }

  static void invalidateVersion(MincoPlanner & p) { ++p.planning_version_; }
  static bool resultReady(const MincoPlanner & p)
  {
    return p.planning_result_ready_.load(std::memory_order_acquire);
  }
  static void prompt(MincoPlanner & p) { p.runFsmTick(true); }
  static void configureTimers(MincoPlanner & p, const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
  {
    p.configureControlCallbacks(node);
    EXPECT_TRUE(p.result_poll_timer_->is_canceled());
    p.activate();
    EXPECT_FALSE(p.result_poll_timer_->is_canceled());
    p.deactivate();
    EXPECT_TRUE(p.result_poll_timer_->is_canceled());
    p.cleanup();
    EXPECT_FALSE(p.result_poll_timer_);
  }
  static void enableYawOptimization(MincoPlanner & p)
  {
    p.use_yaw_opt_ = true;
    p.yaw_opt_ = std::make_unique<traj_opt::YawTrajOpt>(3.14);
  }

  static bool waitForResult(MincoPlanner & p)
  {
    const auto deadline = std::chrono::steady_clock::now() + 1s;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(p.planning_mutex_);
        if (p.planning_result_.has_value()) {
          return true;
        }
      }
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  static void seedStraightGlobalPath(MincoPlanner & p)
  {
    for (int i = 0; i <= 50; ++i) {
      geometry_msgs::msg::PoseStamped point;
      point.pose.position.x = 1.0 + 0.1 * i;
      point.pose.position.y = 1.0;
      p.latest_global_path_.push_back(point);
    }
  }

  static void setPlanningBudget(MincoPlanner & p, double seconds) { p.planning_budget_sec_ = seconds; }

  static traj_opt::Trajectory optimizeStraightSegment(MincoPlanner & p,
    const std::shared_ptr<rog_map::MapQueryInterface> & query,
    double lookahead,
    double current_x = 1.0)
  {
    configureOptimization(p, query, lookahead);
    seedStraightGlobalPath(p);
    geometry_msgs::msg::PoseStamped current;
    current.pose.position.x = current_x;
    current.pose.position.y = 1.0;
    if (p.ReplanLocal(current, *p.mode_context_) != MincoPlanner::PlanOutcome::COMMITTED || !p.candidate_) {
      return {};
    }
    return p.candidate_->position;
  }

  static traj_opt::Trajectory optimizePath(MincoPlanner & p,
    const std::shared_ptr<rog_map::MapQueryInterface> & query,
    double lookahead,
    const std::vector<geometry_msgs::msg::PoseStamped> & path,
    MincoPlanner::PlanOutcome * outcome = nullptr)
  {
    configureOptimization(p, query, lookahead);
    p.latest_global_path_ = path;
    const auto result = p.ReplanLocal(path.front(), *p.mode_context_);
    if (outcome) {
      *outcome = result;
    }
    if (result != MincoPlanner::PlanOutcome::COMMITTED || !p.candidate_) {
      return {};
    }
    return p.candidate_->position;
  }

  static double allocateSingleSegment(MincoPlanner & p, double terminal_speed)
  {
    p.minco_config.max_vel = 3.0;
    p.minco_config.max_acc = 2.0;
    Eigen::Matrix3d start = Eigen::Matrix3d::Zero();
    start(0, 1) = 1.0;
    vec_Vec3f points;
    VecDf times, limits;
    p.PTAllocation(
      {Eigen::Vector3d::Zero(), Eigen::Vector3d(2, 0, 0)}, start, terminal_speed, points, times, limits);
    return times(0);
  }

  static traj_opt::Trajectory optimizeYawFromCachedState(MincoPlanner & p,
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const traj_opt::Trajectory & position,
    const traj_opt::Trajectory & previous_yaw)
  {
    p.node_ = node;
    p.yaw_opt_ = std::make_unique<traj_opt::YawTrajOpt>(3.14);
    p.last_traj_ = position;
    p.last_traj_.start_WT = 10.0;
    p.last_yaw_traj_ = previous_yaw;
    p.last_yaw_traj_.start_WT = 10.0;
    p.has_last_traj_ = p.has_last_yaw_traj_ = true;
    Eigen::Matrix3d start_state = Eigen::Matrix3d::Zero();
    traj_opt::Trajectory yaw;
    geometry_msgs::msg::Pose current_pose;
    EXPECT_TRUE(
      p.optimizeYaw(start_state, position, yaw, MincoPlanner::PlanningState::HOT_START, current_pose, 0.0));
    return yaw;
  }
};

namespace {

double percentileMs(std::vector<double> samples, double percentile)
{
  std::sort(samples.begin(), samples.end());
  const double rank = percentile * static_cast<double>(samples.size() - 1);
  const auto lower = static_cast<size_t>(rank);
  const auto upper = std::min(lower + 1, samples.size() - 1);
  const double fraction = rank - static_cast<double>(lower);
  return samples[lower] + fraction * (samples[upper] - samples[lower]);
}
class GridQueryRef : public rog_map::MapQueryInterface
{
public:
  explicit GridQueryRef(StaticPriorCostmap * costmap) : costmap_(costmap) {}
  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override
  {
    return costmap_ && costmap_->worldToMap(wx, wy, mx, my);
  }
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const override
  {
    if (costmap_) {
      costmap_->mapToWorld(mx, my, wx, wy);
    } else {
      wx = 0.0;
      wy = 0.0;
    }
  }
  unsigned int sizeX() const override { return costmap_ ? costmap_->sizeX() : 0u; }
  unsigned int sizeY() const override { return costmap_ ? costmap_->sizeY() : 0u; }
  double resolution() const override { return costmap_ ? costmap_->resolution() : 0.0; }
  double originX() const override { return costmap_ ? costmap_->originX() : 0.0; }
  double originY() const override { return costmap_ ? costmap_->originY() : 0.0; }
  uint8_t value(unsigned int mx, unsigned int my) const override
  {
    return costmap_ ? costmap_->value(mx, my) : cost_values::LETHAL_OBSTACLE;
  }
  const unsigned char * values() const override { return costmap_ ? costmap_->values() : nullptr; }
  bool copyValues(std::vector<unsigned char> & out) const override
  {
    return costmap_ && costmap_->copyValues(out);
  }
  bool isValid(unsigned int mx, unsigned int my) const override
  {
    return costmap_ && costmap_->isValid(mx, my);
  }
  bool isFree(unsigned int mx, unsigned int my) const override
  {
    return costmap_ && costmap_->isFree(mx, my);
  }
  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override
  {
    return costmap_ ? costmap_->query(pos) : rog_map::QueryResult{};
  }
  bool evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const override
  {
    return costmap_ && costmap_->evaluate(pos, dist, grad);
  }

private:
  StaticPriorCostmap * costmap_{nullptr};
};

class CountingQuery : public GridQueryRef
{
public:
  explicit CountingQuery(StaticPriorCostmap * costmap) : GridQueryRef(costmap) {}
  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override
  {
    ++calls;
    return GridQueryRef::query(pos);
  }
  mutable std::atomic_int calls{0};
};

class SlowQuery : public GridQueryRef
{
public:
  explicit SlowQuery(StaticPriorCostmap * costmap) : GridQueryRef(costmap) {}
  rog_map::QueryResult query(const Eigen::Vector3d &) const override
  {
    ++calls;
    std::this_thread::sleep_for(1ms);
    rog_map::QueryResult result;
    result.ok = true;
    result.status = rog_map::QueryStatus::OK;
    result.distance = 5.0;
    result.gradient.setZero();
    return result;
  }
  mutable int calls{0};
};

class ClearanceQuery : public GridQueryRef
{
public:
  explicit ClearanceQuery(StaticPriorCostmap * costmap) : GridQueryRef(costmap) {}
  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override
  {
    auto result = GridQueryRef::query(pos);
    if (result.ok) {
      result.distance = 5.0;
    }
    return result;
  }
};

class SlowSnapshotQuery : public ClearanceQuery
{
public:
  explicit SlowSnapshotQuery(StaticPriorCostmap * costmap) : ClearanceQuery(costmap) {}
  bool copyValues(std::vector<unsigned char> & out) const override
  {
    // The live rmuc_2025 global search takes about 90 ms. Even a 40 ms
    // snapshot must leave a bounded planning worker enough time to finish.
    std::this_thread::sleep_for(40ms);
    return ClearanceQuery::copyValues(out);
  }
};

class PlanningBudgetTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void setTime(double seconds)
  {
    node->set_parameter(rclcpp::Parameter("use_sim_time", true));
    ASSERT_EQ(rcl_enable_ros_time_override(node->get_clock()->get_clock_handle()), RCL_RET_OK);
    ASSERT_EQ(rcl_set_ros_time_override(
                node->get_clock()->get_clock_handle(), static_cast<rcl_time_point_value_t>(seconds * 1e9)),
      RCL_RET_OK);
    ASSERT_NEAR(node->now().seconds(), seconds, 1e-9);
  }
  rclcpp_lifecycle::LifecycleNode::SharedPtr node =
    std::make_shared<rclcpp_lifecycle::LifecycleNode>("budget_test");
};

std::vector<geometry_msgs::msg::PoseStamped> makePath(
  std::initializer_list<std::pair<double, double>> points)
{
  std::vector<geometry_msgs::msg::PoseStamped> path;
  for (const auto & [x, y] : points) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    path.push_back(pose);
  }
  return path;
}

TEST_F(PlanningBudgetTest, HandoffSeedStartsAtHandoffAndSkipsPassedWaypoints)
{
  LocalPathProcessor processor;
  processor.configure(6.0, 3.0, 2.0, 0.3, rclcpp::get_logger("handoff_test"));
  PlannerModeParams params;
  params.priormap_clip_seed_by_rog_boundary = false;
  PlannerModeContext mode;
  mode.configure(params, nullptr, nullptr, nullptr, rclcpp::get_logger("handoff_test"));
  const auto path = makePath({{0, 0}, {1, 0}, {2, 0}, {3, 0}, {4, 0}, {5, 0}, {6, 0}});
  geometry_msgs::msg::PoseStamped robot;
  robot.pose.position.x = 0.5;

  const auto seed = processor.buildSeedFromHandoff(path, robot, Eigen::Vector3d(3.5, 0, 0), mode);
  ASSERT_TRUE(seed.valid);
  ASSERT_GE(seed.dense_path.size(), 2U);
  EXPECT_NEAR(seed.dense_path.front().x(), 3.5, 1e-9);
  EXPECT_NEAR(seed.sparse_waypoints.front().x(), 3.5, 1e-9);
  for (const auto & point : seed.dense_path) {
    EXPECT_GE(point.x(), 3.5 - 1e-9);
  }
  for (const auto & point : seed.sparse_waypoints) {
    EXPECT_GE(point.x(), 3.5 - 1e-9);
  }
}

TEST_F(PlanningBudgetTest, HandoffSeedPreservesTheForwardRouteAroundATurn)
{
  LocalPathProcessor processor;
  processor.configure(6.0, 3.0, 2.0, 0.3, rclcpp::get_logger("handoff_test"));
  PlannerModeParams params;
  params.priormap_clip_seed_by_rog_boundary = false;
  PlannerModeContext mode;
  mode.configure(params, nullptr, nullptr, nullptr, rclcpp::get_logger("handoff_test"));
  // The valid route eventually decreases x, so global-coordinate
  // monotonicity would incorrectly reject this ordinary turn.
  const auto path = makePath({{0, 0}, {2, 0}, {2, 2}, {0, 2}});
  geometry_msgs::msg::PoseStamped robot;
  robot.pose.position.x = 1.0;
  const auto seed = processor.buildSeedFromHandoff(path, robot, Eigen::Vector3d(2, 1, 0), mode);
  ASSERT_TRUE(seed.valid);
  ASSERT_GE(seed.dense_path.size(), 3U);
  EXPECT_NEAR(seed.dense_path.front().x(), 2.0, 1e-9);
  EXPECT_NEAR(seed.dense_path.front().y(), 1.0, 1e-9);
  EXPECT_NEAR(seed.dense_path[1].x(), 2.0, 1e-9);
  EXPECT_NEAR(seed.dense_path[1].y(), 2.0, 1e-9);
  EXPECT_NEAR(seed.dense_path.back().x(), 0.0, 1e-9);
  EXPECT_NEAR(seed.dense_path.back().y(), 2.0, 1e-9);
}

TEST_F(PlanningBudgetTest, HandoffBeyondSearchHorizonDoesNotReverseToItsBoundary)
{
  LocalPathProcessor processor;
  processor.configure(6.0, 3.0, 2.0, 0.3, rclcpp::get_logger("handoff_test"));
  PlannerModeParams params;
  params.priormap_clip_seed_by_rog_boundary = false;
  PlannerModeContext mode;
  mode.configure(params, nullptr, nullptr, nullptr, rclcpp::get_logger("handoff_test"));
  const auto path = makePath({{0, 0}, {2, 0}, {4, 0}, {6, 0}, {8, 0}, {10, 0}});
  geometry_msgs::msg::PoseStamped robot;

  const auto seed = processor.buildSeedFromHandoff(path, robot, Eigen::Vector3d(6.5, 0, 0), mode);
  // Rejection is safe. A valid seed must not return to the x=6 boundary.
  if (seed.valid) {
    for (const auto & point : seed.dense_path) {
      EXPECT_GE(point.x(), 6.5 - 1e-9);
    }
    for (const auto & point : seed.sparse_waypoints) {
      EXPECT_GE(point.x(), 6.5 - 1e-9);
    }
  }
}

TEST_F(PlanningBudgetTest, HandoffSeedRejectsAmbiguousNearbyReturnLeg)
{
  LocalPathProcessor processor;
  processor.configure(6.0, 3.0, 2.0, 0.3, rclcpp::get_logger("handoff_test"));
  PlannerModeParams params;
  params.priormap_clip_seed_by_rog_boundary = false;
  PlannerModeContext mode;
  mode.configure(params, nullptr, nullptr, nullptr, rclcpp::get_logger("handoff_test"));
  const auto path = makePath({{0, 0}, {3, 0}, {3, 0.08}, {0, 0.08}});
  geometry_msgs::msg::PoseStamped robot;
  robot.pose.position.x = 1.0;
  robot.pose.position.y = 0.04;

  EXPECT_FALSE(processor.buildSeedFromHandoff(path, robot, Eigen::Vector3d(1.5, 0, 0), mode).valid);
}

TEST_F(PlanningBudgetTest, HandoffSeedRejectsDistantAnchorsAndHandlesRepeatedPoints)
{
  LocalPathProcessor processor;
  processor.configure(6.0, 3.0, 2.0, 0.3, rclcpp::get_logger("handoff_test"));
  PlannerModeParams params;
  params.priormap_clip_seed_by_rog_boundary = false;
  PlannerModeContext mode;
  mode.configure(params, nullptr, nullptr, nullptr, rclcpp::get_logger("handoff_test"));
  const auto path = makePath({{0, 0}, {0, 0}, {2, 0}, {2, 0}, {2, 2}});
  geometry_msgs::msg::PoseStamped robot;
  robot.pose.position.x = 0.5;

  const auto valid = processor.buildSeedFromHandoff(path, robot, Eigen::Vector3d(1.5, 0.2, 0), mode);
  ASSERT_TRUE(valid.valid);
  EXPECT_NEAR(valid.dense_path.front().x(), 1.5, 1e-9);
  EXPECT_NEAR(valid.dense_path.front().y(), 0.2, 1e-9);
  EXPECT_FALSE(processor.buildSeedFromHandoff(path, robot, Eigen::Vector3d(1.5, 3.5, 0), mode).valid);
  robot.pose.position.y = -2.0;
  EXPECT_FALSE(processor.buildSeedFromHandoff(path, robot, Eigen::Vector3d(1.5, 0.2, 0), mode).valid);

  // Replacing the global route must not reuse progress on the previous route.
  const auto replacement = makePath({{0, 0}, {0, 2}, {0, 4}});
  robot.pose.position.x = 0.0;
  robot.pose.position.y = 0.5;
  const auto replaced =
    processor.buildSeedFromHandoff(replacement, robot, Eigen::Vector3d(0, 1.5, 0), mode);
  ASSERT_TRUE(replaced.valid);
  EXPECT_NEAR(replaced.dense_path.front().y(), 1.5, 1e-9);
  EXPECT_NEAR(replaced.dense_path.back().y(), 4.0, 1e-9);
}

TEST_F(PlanningBudgetTest, HandoffSeedRejectsBlockedConnectionToRoute)
{
  StaticPriorCostmap costmap(100, 100, 0.1, -1.0, -1.0);
  auto query = std::make_shared<GridQueryRef>(&costmap);
  PlannerModeParams params;
  params.planner_mode = "EXPLORATION";
  params.rog_frame = "map";
  params.exploration_boundary_margin = 0.0;
  PlannerModeContext mode;
  mode.configure(params, query, nullptr, nullptr, rclcpp::get_logger("handoff_test"));
  LocalPathProcessor processor;
  processor.configure(6.0, 3.0, 2.0, 0.3, rclcpp::get_logger("handoff_test"));
  const auto path = makePath({{0, 0}, {2, 0}, {4, 0}});
  geometry_msgs::msg::PoseStamped robot;
  robot.pose.position.x = 0.5;
  const Eigen::Vector3d handoff(1.0, 0.5, 0.0);

  ASSERT_TRUE(processor.buildSeedFromHandoff(path, robot, handoff, mode).valid);
  unsigned int mx = 0;
  unsigned int my = 0;
  ASSERT_TRUE(costmap.worldToMap(1.0, 0.25, mx, my));
  for (unsigned int y = my - 1; y <= my + 1; ++y) {
    costmap.setCost(mx, y, cost_values::LETHAL_OBSTACLE);
  }
  EXPECT_FALSE(processor.buildSeedFromHandoff(path, robot, handoff, mode).valid);
}

TEST_F(PlanningBudgetTest, LocalEndIndexTracksClippingAndRepeatedCoordinates)
{
  StaticPriorCostmap costmap(45, 30, 0.1, 0.0, 0.0);
  auto query = std::make_shared<GridQueryRef>(&costmap);
  PlannerModeParams params;
  params.planner_mode = "EXPLORATION";
  params.rog_frame = "map";
  params.exploration_boundary_margin = 0.0;
  PlannerModeContext mode;
  mode.configure(params, query, nullptr, nullptr, rclcpp::get_logger("index_test"));
  LocalPathProcessor processor;
  processor.configure(20.0, 3.0, 2.0, 0.3, rclcpp::get_logger("index_test"));
  const auto path = makePath({{1, 1}, {2, 1}, {3, 1}, {2, 1}, {4, 1}, {5, 1}, {6, 1}});
  const auto seed = processor.buildSeed(path, path.front(), mode);
  ASSERT_TRUE(seed.valid);
  EXPECT_EQ(seed.global_end_index, 4U);
  EXPECT_NEAR(seed.dense_path.back().x(), 4.0, 1e-9);
  EXPECT_NEAR(seed.sparse_waypoints.back().x(), 4.0, 1e-9);
}

TEST_F(PlanningBudgetTest, SafeTrajectoryReplansEverySecond)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::followTrajectory(p);
  for (double time : {0.15, 0.5, 1.0}) {
    setTime(time);
    MincoPlannerTestPeer::tick(p);
    EXPECT_FALSE(p.planningInProgress());
  }
  setTime(1.01);
  ASSERT_FALSE(p.isTrajectoryTimeExpired(p.nowSeconds()));
  ASSERT_TRUE(p.isTrajSafe());
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(false));
  MincoPlannerTestPeer::readyCandidate(p, false, 5.0);
  setTime(1.06);
  MincoPlannerTestPeer::tick(p);
  ASSERT_FALSE(p.planningInProgress());
  setTime(2.0);
  MincoPlannerTestPeer::tick(p);
  EXPECT_FALSE(p.planningInProgress());
  setTime(2.02);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(false));
}

TEST_F(PlanningBudgetTest, RecoveryRevokesInsteadOfCrossingAnObstacleOrLeavingMap)
{
  using Command = ros_interfaces::msg::MpcPositionCommand;
  MincoPlanner planner;
  MincoPlannerTestPeer::initialize(planner, node, false);
  StaticPriorCostmap grid(100, 100, .05, 0., 0.);
  MincoPlannerTestPeer::installSafety(planner, std::make_shared<ClearanceQuery>(&grid));
  geometry_msgs::msg::PoseStamped pose;
  pose.pose.position.x = pose.pose.position.y = 1.025;
  std::optional<Command> result;
  auto sub = node->create_subscription<Command>("test_reference", 1, [&](const Command & command) {
    result = command;
  });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  auto send = [&] {
    result.reset();
    planner.publishEscapeCommand(pose, Eigen::Vector2d(.5, 0.));
    const auto until = std::chrono::steady_clock::now() + 1s;
    while (!result && std::chrono::steady_clock::now() < until) {
      executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
    return result ? int(result->command_flag) : -1;
  };
  EXPECT_EQ(send(), Command::NORMAL_COMMAND);
  grid.setCost(23, 20, cost_values::LETHAL_OBSTACLE);
  EXPECT_EQ(send(), Command::BLOCK_COMMAND);
  grid.setCost(23, 20, cost_values::FREE_SPACE);
  EXPECT_EQ(send(), Command::NORMAL_COMMAND);
  pose.pose.position.x = 4.9;
  EXPECT_EQ(send(), Command::BLOCK_COMMAND);
  pose.pose.position.x = 5.1;
  EXPECT_EQ(send(), Command::BLOCK_COMMAND);
}

TEST_F(PlanningBudgetTest, BlockedEscapeReturnsToSearchAndRespectsRecoveryCooldown)
{
  setTime(1.);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::generateTrajectory(p);
  // Flat field: the recovery server chooses +x. The robot is in cell (5,5).
  auto grid = std::make_shared<StaticPriorCostmap>(20, 20, .2, -.1, -1.1);
  MincoPlannerTestPeer::installSafety(p, grid);
  auto failSearch = [&](double time) {
    setTime(time);
    MincoPlannerTestPeer::readyOutcome(p, MincoPlanner::PlanOutcome::INFEASIBLE, true);
    MincoPlannerTestPeer::tick(p);
  };
  for (double time : {1.1, 1.2, 1.3}) {
    failSearch(time);
  }
  ASSERT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::RECOVERING);
  setTime(1.35);
  MincoPlannerTestPeer::tick(p);
  ASSERT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::RECOVERING);

  grid->setCost(6, 5, cost_values::LETHAL_OBSTACLE);
  setTime(1.4);
  MincoPlannerTestPeer::tick(p);
  ASSERT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::GENERATE_TRAJ);
  setTime(1.45);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(true));
  for (double time : {1.5, 1.65, 1.8}) {
    failSearch(time);
    EXPECT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::GENERATE_TRAJ);
  }
  grid->setCost(6, 5, cost_values::FREE_SPACE);
  failSearch(3.5);
  EXPECT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::RECOVERING);
}

TEST_F(PlanningBudgetTest, RecoveryReferencesUseNodeClock)
{
  for (bool simulation_time : {false, true}) {
    SCOPED_TRACE(simulation_time ? "simulation time" : "wall time");
    if (simulation_time) {
      setTime(251.0);
    }
    MincoPlanner planner;
    MincoPlannerTestPeer::initialize(planner, node, false);
    std::optional<ros_interfaces::msg::MpcPositionCommand> delivered;
    const auto subscription = node->create_subscription<ros_interfaces::msg::MpcPositionCommand>(
      "test_reference", 1, [&](const ros_interfaces::msg::MpcPositionCommand::SharedPtr message) {
        delivered = *message;
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    const auto discovery_deadline = std::chrono::steady_clock::now() + 1s;
    while (
      subscription->get_publisher_count() == 0 && std::chrono::steady_clock::now() < discovery_deadline) {
      std::this_thread::sleep_for(1ms);
    }
    ASSERT_GT(subscription->get_publisher_count(), 0U);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = 2.5;
    pose.pose.position.y = 1.8;
    pose.pose.orientation.w = 1.0;
    for (double seconds : {251.0, 252.0}) {
      if (simulation_time) {
        setTime(seconds);
      }
      for (bool emergency_stop : {false, true}) {
        SCOPED_TRACE(emergency_stop ? "emergency stop" : "escape");
        delivered.reset();
        const auto before = node->now();
        if (emergency_stop) {
          planner.publishEmergencyStop(pose);
        } else {
          planner.publishEscapeCommand(pose, Eigen::Vector2d(0.1, 0.0));
        }
        const auto after = node->now();
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        while (!delivered && std::chrono::steady_clock::now() < deadline) {
          executor.spin_some();
          std::this_thread::sleep_for(1ms);
        }
        ASSERT_TRUE(delivered);
        ASSERT_FALSE(delivered->cmds.empty());
        const rclcpp::Time published_at(delivered->header.stamp, before.get_clock_type());
        EXPECT_GE(published_at, before);
        EXPECT_LE(published_at, after);
        EXPECT_EQ(delivered->header.frame_id, "map");
        EXPECT_EQ(delivered->command_flag,
          emergency_stop ? ros_interfaces::msg::MpcPositionCommand::BLOCK_COMMAND
                         : ros_interfaces::msg::MpcPositionCommand::NORMAL_COMMAND);
        for (const auto & command : delivered->cmds) {
          EXPECT_EQ(command.header.stamp, delivered->header.stamp);
        }
        if (!emergency_stop) {
          EXPECT_NEAR(delivered->cmds.front().velocity.x, 0.1, 1e-9);
          EXPECT_GT(delivered->cmds.back().position.x, pose.pose.position.x);
        }
      }
    }
  }
}

TEST_F(PlanningBudgetTest, ComplexGlobalSearchProducesExecutableReference)
{
  setTime(10.0);
  StaticPriorCostmap costmap(200, 200, 0.1, 0.0, 0.0);
  auto query = std::make_shared<SlowSnapshotQuery>(&costmap);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  MincoPlannerTestPeer::configureGlobalSearch(p, node, query);
  std::promise<ros_interfaces::msg::MpcPositionCommand> delivered;
  auto result = delivered.get_future();
  const auto subscription = node->create_subscription<ros_interfaces::msg::MpcPositionCommand>(
    "test_reference", 1, [&](const ros_interfaces::msg::MpcPositionCommand::SharedPtr message) {
      delivered.set_value(*message);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  const auto discovery_deadline = std::chrono::steady_clock::now() + 1s;
  while (
    subscription->get_publisher_count() == 0 && std::chrono::steady_clock::now() < discovery_deadline) {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_GT(subscription->get_publisher_count(), 0U);
  geometry_msgs::msg::PoseStamped start, goal;
  start.header.frame_id = goal.header.frame_id = "map";
  start.pose.position.x = start.pose.position.y = goal.pose.position.y = 1.0;
  goal.pose.position.x = 6.0;
  start.pose.orientation.w = goal.pose.orientation.w = 1.0;
  ASSERT_FALSE(p.planAsync(start, goal, true).has_value());
  ASSERT_TRUE(MincoPlannerTestPeer::waitForResult(p));
  EXPECT_EQ(p.planAsync(start, goal, true), std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  ASSERT_TRUE(MincoPlannerTestPeer::hasTrajectory(p));
  ASSERT_EQ(executor.spin_until_future_complete(result, 1s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_GT(result.get().cmds.size(), 2U);
}

TEST_F(PlanningBudgetTest, VelocityFieldKeepsTheRearRouteThroughMinco)
{
  using Peer = MincoPlannerTestPeer;
  setTime(10.);
  auto snapshot = std::make_shared<rog_map::MapSnapshot>();
  snapshot->width = snapshot->height = 70;
  snapshot->resolution = .1;
  snapshot->origin_x = snapshot->origin_y = -1.;
  snapshot->field_stale = false;
  snapshot->values.assign(70 * 70, 0);
  snapshot->distances.assign(70 * 70, 3.);
  auto map = std::make_shared<rog_map::QueryAdapter>();
  map->update(snapshot, nullptr);

  MincoPlanner p;
  Peer::initialize(p, node, false);
  Peer::configureGlobalSearch(p, node, map);
  const VelocityTarget target{{2.05, 1.05}, {0., 1.3}};
  const auto context = Peer::velocityContext(p, target);
  const auto query = std::dynamic_pointer_cast<const VelocityMapQuery>(context.dynamicQuery());
  ASSERT_TRUE(query);

  auto poses = makePath({{2.05, 1.75}, {4.05, 1.35}, {.55, 1.35}});
  for (auto & pose : poses) {
    pose.header.frame_id = "map";
    pose.pose.orientation.w = 1.;
  }
  const Eigen::Vector3d in_halo(2.05, 1.75, 0.);
  double physical, delta;
  ASSERT_TRUE(query->queryPhysicalAndDelta(in_halo, physical, delta));
  EXPECT_GT(physical, .321);
  EXPECT_LT(query->query(in_halo).distance, 0.);
  ASSERT_TRUE(Peer::search(p, poses[0], poses[1], context));
  EXPECT_TRUE(Peer::seed(p, poses[0], context).valid);

  ASSERT_TRUE(Peer::search(p, poses[2], poses[1], context));
  const auto seed = Peer::seed(p, poses[2], context);
  ASSERT_TRUE(seed.valid);
  EXPECT_TRUE(std::any_of(
    seed.sparse_waypoints.begin(), seed.sparse_waypoints.end(), [&](const Eigen::Vector3d & point) {
      return point.y() < target.center.y() - .6;
    }));
  Peer::setMotion(p, 0., .3);
  ASSERT_EQ(Peer::replanFromBraking(p, poses[2], context), MincoPlanner::PlanOutcome::COMMITTED);
  const auto & trajectory = Peer::terminalCandidate(p)->position;
  EXPECT_NEAR(trajectory.getVel(0.).x(), .3, 1e-8);
  EXPECT_TRUE(p.checkCollision(trajectory));
  double min_y = 1.35;
  for (double t = 0.; t < trajectory.getTotalDuration(); t += .025) {
    const auto point = trajectory.getPos(t);
    ASSERT_TRUE(query->queryPhysicalAndDelta(point, physical, delta));
    EXPECT_GT(physical, .321);
    min_y = std::min(min_y, point.y());
  }
  EXPECT_LT(min_y, target.center.y() - .6);
}

TEST_F(PlanningBudgetTest, SamePositionYawGoalProducesExecutableTerminalReference)
{
  setTime(10.0);
  StaticPriorCostmap costmap(200, 200, 0.1, 0.0, 0.0);
  auto query = std::make_shared<ClearanceQuery>(&costmap);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  MincoPlannerTestPeer::configureGlobalSearch(p, node, query);
  std::optional<ros_interfaces::msg::MpcPositionCommand> delivered;
  const auto subscription = node->create_subscription<ros_interfaces::msg::MpcPositionCommand>(
    "test_reference", 1, [&](const ros_interfaces::msg::MpcPositionCommand::SharedPtr message) {
      delivered = *message;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  geometry_msgs::msg::PoseStamped start, goal;
  start.header.frame_id = goal.header.frame_id = "map";
  start.pose.position.x = goal.pose.position.x = 2.0;
  start.pose.position.y = goal.pose.position.y = 2.0;
  start.pose.orientation.w = 1.0;
  goal.pose.orientation.z = goal.pose.orientation.w = std::sqrt(0.5);
  ASSERT_FALSE(p.planAsync(start, goal, true).has_value());
  ASSERT_TRUE(MincoPlannerTestPeer::waitForResult(p));
  ASSERT_EQ(p.planAsync(start, goal, true), std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  const auto deadline = std::chrono::steady_clock::now() + 1s;
  while (!delivered && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_TRUE(delivered);
  ASSERT_GT(delivered->cmds.size(), 2U);
  const auto & last = delivered->cmds.back();
  EXPECT_NEAR(last.position.x, 2.0, 1e-6);
  EXPECT_NEAR(last.position.y, 2.0, 1e-6);
  EXPECT_NEAR(last.yaw, M_PI_2, 1e-6);
  EXPECT_NEAR(last.velocity.x, 0.0, 1e-6);
  EXPECT_NEAR(last.yaw_dot, 0.0, 1e-6);
}

class TerminalPoseTest
: public PlanningBudgetTest
, public ::testing::WithParamInterface<std::tuple<double, double, double>>
{
};

TEST_P(TerminalPoseTest, PublishedReferenceHonorsGoalPose)
{
  setTime(10.0);
  StaticPriorCostmap costmap(200, 200, 0.1, 0.0, 0.0);
  auto query = std::make_shared<ClearanceQuery>(&costmap);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  MincoPlannerTestPeer::configureGlobalSearch(p, node, query);
  MincoPlannerTestPeer::enableYawOptimization(p);
  const auto [distance, initial_yaw, goal_yaw] = GetParam();
  MincoPlannerTestPeer::setMotion(p, initial_yaw);
  std::optional<ros_interfaces::msg::MpcPositionCommand> delivered;
  const auto subscription = node->create_subscription<ros_interfaces::msg::MpcPositionCommand>(
    "test_reference", 1, [&](const ros_interfaces::msg::MpcPositionCommand::SharedPtr message) {
      delivered = *message;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  geometry_msgs::msg::PoseStamped start, goal;
  start.header.frame_id = goal.header.frame_id = "map";
  start.pose.position.x = start.pose.position.y = goal.pose.position.y = 2.0;
  goal.pose.position.x = 2.0 + distance;
  start.pose.orientation.z = std::sin(initial_yaw / 2.0);
  start.pose.orientation.w = std::cos(initial_yaw / 2.0);
  goal.pose.orientation.z = std::sin(goal_yaw / 2.0);
  goal.pose.orientation.w = std::cos(goal_yaw / 2.0);
  ASSERT_FALSE(p.planAsync(start, goal, true).has_value());
  ASSERT_TRUE(MincoPlannerTestPeer::waitForResult(p));
  ASSERT_EQ(p.planAsync(start, goal, true), std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  const auto deadline = std::chrono::steady_clock::now() + 1s;
  while (!delivered && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_TRUE(delivered);
  ASSERT_GT(delivered->cmds.size(), 2U);
  const auto & last = delivered->cmds.back();
  EXPECT_NEAR(last.position.x, goal.pose.position.x, 0.06);
  EXPECT_NEAR(last.position.y, goal.pose.position.y, 0.06);
  // Before the terminal stage, preserve the route heading. Final alignment
  // is a separate pose task after braking near the requested position.
  const double reference_yaw = distance > 0.3 ? 0.0 : goal_yaw;
  EXPECT_NEAR(std::atan2(std::sin(last.yaw - reference_yaw), std::cos(last.yaw - reference_yaw)),
    0.0,
    distance > 0.3 ? 0.05 : 1e-5);
  EXPECT_EQ(delivered->terminal_pose, distance <= 0.3);
  EXPECT_NEAR(last.velocity.x, 0.0, 1e-6);
  EXPECT_NEAR(last.yaw_dot, 0.0, 1e-5);
  if (distance == 0.0) {
    EXPECT_TRUE(delivered->terminal_pose);
    EXPECT_NEAR(last.yaw, 2.0 * M_PI - 3.0, 1e-6);
    for (const auto & cmd : delivered->cmds) {
      EXPECT_NEAR(cmd.position.x, 2.0, 1e-6);
      EXPECT_NEAR(cmd.position.y, 2.0, 1e-6);
    }
  }
}

INSTANTIATE_TEST_SUITE_P(Arrival,
  TerminalPoseTest,
  ::testing::Values(
    std::make_tuple(0.0, 3.0, -3.0), std::make_tuple(0.2, 0.0, M_PI), std::make_tuple(2.0, 0.0, M_PI_2)));

TEST_F(PlanningBudgetTest, PromptPollDropsLateResultWithoutAdvancingPeriodicClock)
{
  using Peer = MincoPlannerTestPeer;
  MincoPlanner p;
  setTime(.1);
  Peer::initialize(p, node, false);
  Peer::followTrajectory(p);
  setTime(1.01);
  Peer::readyCandidate(p, true);
  Peer::prompt(p);
  EXPECT_FALSE(Peer::resultReady(p));
  EXPECT_FALSE(p.planningInProgress());
  Peer::prompt(p);
  EXPECT_FALSE(p.planningInProgress());
  Peer::tick(p);
  EXPECT_EQ(Peer::requestedGlobalSearch(p), std::optional<bool>(false));
}

TEST_F(PlanningBudgetTest, PromptPollOnlyCommitsCurrentGenerationRequest)
{
  using Peer = MincoPlannerTestPeer;
  MincoPlanner p;
  setTime(1.);
  Peer::initialize(p, node, false);
  Peer::generateTrajectory(p);
  Peer::readyCandidate(p);
  Peer::invalidateVersion(p);
  Peer::prompt(p);
  EXPECT_FALSE(Peer::resultReady(p));
  EXPECT_FALSE(p.planningInProgress());
  EXPECT_EQ(Peer::state(p), MincoFsm::State::GENERATE_TRAJ);
  Peer::tick(p);
  ASSERT_TRUE(p.planningInProgress());
  Peer::readyCandidate(p);
  Peer::prompt(p);
  EXPECT_FALSE(Peer::resultReady(p));
  EXPECT_FALSE(p.planningInProgress());
  EXPECT_EQ(Peer::state(p), MincoFsm::State::FOLLOW_TRAJ);
}

TEST_F(PlanningBudgetTest, PromptPollCancelledByMapGoalOrExecutionChange)
{
  using Peer = MincoPlannerTestPeer;
  MincoPlanner p;
  setTime(1.);
  Peer::initialize(p, node, false);
  Peer::generateTrajectory(p);
  Peer::readyCandidate(p);
  p.setMap(nullptr);
  EXPECT_FALSE(Peer::resultReady(p));
  EXPECT_FALSE(p.planningInProgress());
  Peer::readyCandidate(p);
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = 2.;
  goal.pose.orientation.w = 1.;
  ASSERT_EQ(p.createPlan(goal, goal, {}).poses.size(), 2u);
  EXPECT_FALSE(Peer::resultReady(p));
  Peer::prompt(p);
  EXPECT_FALSE(p.planningInProgress());
  Peer::readyCandidate(p);
  p.setExecutionEnabled(false);
  EXPECT_FALSE(Peer::resultReady(p));
  EXPECT_FALSE(p.planningInProgress());
  EXPECT_EQ(Peer::state(p), MincoFsm::State::WAIT_GOAL);
}

TEST_F(PlanningBudgetTest, PromptPollFollowsTimerLifecycle)
{
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::configureTimers(p, node);
}

TEST_F(PlanningBudgetTest, GuardedTerminalStopsAndHoldsWithContinuousPva)
{
  setTime(10.);
  StaticPriorCostmap grid(200, 200, .1, -5., -5.);
  MincoPlanner p;
  using Peer = MincoPlannerTestPeer;
  Peer::initialize(p, node, false);
  Peer::configureGlobalSearch(p, node, std::make_shared<ClearanceQuery>(&grid));
  Peer::terminalGuard(p);
  const auto check = [&](Eigen::Vector2d start, Eigen::Vector2d velocity, Eigen::Vector2d end) {
    SCOPED_TRACE(start.transpose());
    ASSERT_EQ(Peer::terminal(p, start, velocity, end), MincoPlanner::PlanOutcome::COMMITTED);
    const auto & candidate = Peer::terminalCandidate(p).value();
    const auto & path = candidate.position;
    ASSERT_EQ(path.getPieceNum(), 2);
    const double t = 2. * (end - start).dot(velocity) / velocity.squaredNorm();
    EXPECT_NEAR(path[0].getDuration(), t, 1e-10);
    EXPECT_NEAR(path.getTotalDuration(), 2., 1e-12);
    EXPECT_TRUE(path.getPos(0.).head<2>().isApprox(start));
    EXPECT_TRUE(path.getVel(0.).head<2>().isApprox(velocity));
    EXPECT_TRUE(path.getAcc(0.).isZero());
    EXPECT_TRUE(path[0].getPos(t).isApprox(path[1].getPos(0.)));
    EXPECT_TRUE(path[0].getVel(t).isZero(1e-10));
    EXPECT_TRUE(path[0].getAcc(t).isZero(1e-10));
    for (double time : {0., path[1].getDuration()}) {
      EXPECT_TRUE(path[1].getPos(time).head<2>().isApprox(end));
      EXPECT_TRUE(path[1].getVel(time).isZero());
      EXPECT_TRUE(path[1].getAcc(time).isZero());
      EXPECT_TRUE(path[1].getJer(time).isZero());
    }
    EXPECT_TRUE(candidate.command.terminal_pose);
    ASSERT_EQ(candidate.command.cmds.size(), 41u);
    for (const auto & cmd : candidate.command.cmds) {
      const Eigen::Vector2d offset(cmd.position.x - end.x(), cmd.position.y - end.y());
      EXPECT_LE(offset.dot(velocity.normalized()), 1e-10);
    }
  };
  // Late 15, 01 and 09, then oblique motion with a lateral residual.
  check({3.965247060063513, -5.164995230998958e-06}, {.21178659625285148, -.0027507419067900264}, {4., 0.});
  check({3.9601705865551757, 7.222200980497708e-05}, {.23133101568303904, -.005125116589014081}, {4., 0.});
  check({3.9692820681132086, 8.191765012156576e-05}, {.18618866529449982, -.007866774559901502}, {4., 0.});
  check({2., 2.}, {.15, .2}, {2.0295, 2.056});
}

TEST_F(PlanningBudgetTest, GuardedTerminalBoundsPeakBrakingAndMpcInterpolation)
{
  setTime(10.);
  StaticPriorCostmap grid(200, 200, .1, -5., -5.);
  MincoPlanner p;
  using Peer = MincoPlannerTestPeer;
  Peer::initialize(p, node, false);
  Peer::configureGlobalSearch(p, node, std::make_shared<ClearanceQuery>(&grid));
  Peer::terminalGuard(p);
  // Two M4 poses. The quintic exceeds the acceleration limit on the
  // continuous curve in the first, and on the MPC cubic in the second.
  const auto check = [&](Eigen::Vector2d start, Eigen::Vector2d velocity) {
    SCOPED_TRACE(start.transpose());
    const Eigen::Vector2d goal(4., 0.);
    ASSERT_EQ(Peer::terminal(p, start, velocity, goal), MincoPlanner::PlanOutcome::COMMITTED);
    const auto & path = Peer::terminalCandidate(p)->position;
    ASSERT_EQ(path.getPieceNum(), 2);
    const double t = path[0].getDuration();
    EXPECT_NEAR(t, 2. * (goal - start).dot(velocity) / velocity.squaredNorm(), 1e-10);
    EXPECT_TRUE(path.getVel(0.).head<2>().isApprox(velocity));
    EXPECT_TRUE(path.getAcc(0.).isZero());
    EXPECT_TRUE(path[0].getPos(t).head<2>().isApprox(goal));
    EXPECT_TRUE(path[0].getVel(t).isZero(1e-9));
    EXPECT_TRUE(path[0].getAcc(t).isZero(1e-9));
    for (double u = 0.; u < t; u += .001) {
      EXPECT_GE(path.getVel(u).head<2>().dot(velocity), -1e-10);
      EXPECT_LE(path.getVel(u).norm(), 1.25);
      EXPECT_LE(path.getAcc(u).norm(), 1.8);
    }
    for (double u = 0.; u <= t; u += .05) {
      const auto v = path.getVel(u), a = path.getAcc(u), j = path.getJer(u);
      EXPECT_LE((a + .05 * j).norm(), 1.8);
      EXPECT_LE((v + .025 * a).norm(), 1.25);
      EXPECT_LE((v + .05 * a + .00125 * j).norm(), 1.25);
    }
  };
  check({3.825176647, .089181357}, {.627462736, -.333307513});
  check({3.864923732, .069399672}, {.543943259, -.257004882});
}

TEST_F(PlanningBudgetTest, GuardedTerminalChecksInterpolationAndLeftJerk)
{
  setTime(10.);
  StaticPriorCostmap grid(200, 200, .1, -5., -5.);
  MincoPlanner p;
  using Peer = MincoPlannerTestPeer;
  Peer::initialize(p, node, false);
  Peer::configureGlobalSearch(p, node, std::make_shared<ClearanceQuery>(&grid));
  Peer::terminalGuard(p);
  for (double t : {.25, .251}) {
    const double x = .125 * t / 2.;
    ASSERT_EQ(Peer::terminal(p, {0., 0.}, {.125, 0.}, {x, .005}), MincoPlanner::PlanOutcome::COMMITTED);
    const auto & candidate = Peer::terminalCandidate(p).value();
    ASSERT_EQ(candidate.position.getPieceNum(), 2);
    ASSERT_EQ(candidate.command.cmds.size(), 41u);
    EXPECT_NEAR(candidate.command.cmds[5].jerk.x, candidate.position[0].getJer(.25).x(), 1e-10);
    EXPECT_GT(candidate.command.cmds[5].jerk.x, 1.);
    EXPECT_DOUBLE_EQ(candidate.command.cmds[6].jerk.x, 0.);
    // Continuous envelope passes, but the first cubic exceeds the acceleration limit.
    EXPECT_LT(std::hypot(1.5 * .125 / t, 10. * .012 / (std::sqrt(3.) * t * t)), 1.8);
    EXPECT_GT(.05 * 60. * .012 / (t * t * t), 1.8);
    ASSERT_EQ(Peer::terminal(p, {0., 0.}, {.125, 0.}, {x, .012}), MincoPlanner::PlanOutcome::COMMITTED);
    EXPECT_EQ(Peer::terminalCandidate(p)->position.getPieceNum(), 1);
  }
}

TEST_F(PlanningBudgetTest, GuardedTerminalPreservesOriginalOutsideEnvelope)
{
  setTime(10.);
  StaticPriorCostmap grid(200, 200, .1, -5., -5.);
  MincoPlanner p;
  using Peer = MincoPlannerTestPeer;
  Peer::initialize(p, node, false);
  Peer::configureGlobalSearch(p, node, std::make_shared<ClearanceQuery>(&grid));
  const auto original = [&](double speed, Eigen::Vector2d end, double limit = 1.25) {
    ASSERT_EQ(Peer::terminal(p, {0., 0.}, {speed, 0.}, end, limit), MincoPlanner::PlanOutcome::COMMITTED);
    const auto & path = Peer::terminalCandidate(p)->position;
    ASSERT_EQ(path.getPieceNum(), 1);
    EXPECT_DOUBLE_EQ(path.getTotalDuration(), 2.);
    EXPECT_NEAR(path.getPos(1.).x(), .5 * end.x() + .3125 * speed, 1e-10);
  };
  original(.125, {.015625, 0.});  // Off
  Peer::terminalGuard(p, false);
  original(.125, {.015625, 0.});  // Shadow
  Peer::terminalGuard(p);
  original(.3125, {.25, 0.});  // H == 1.25 T
  original(.25, {.25, 0.});
  original(0., {.03, 0.});
  original(-.125, {.03, 0.});
  original(.125, {.01, 0.});              // Too short
  original(.5, {.0625, 0.});              // Acceleration
  original(.125, {.015625, .005}, .126);  // Speed envelope
}

TEST_F(PlanningBudgetTest, GuardedRefreshDoesNotReplaceAStopWithAnOvershoot)
{
  using Peer = MincoPlannerTestPeer;
  using Outcome = MincoPlanner::PlanOutcome;
  setTime(10.);
  StaticPriorCostmap grid(160, 160, .1, -4., -4.);
  MincoPlanner p;
  ASSERT_TRUE(Peer::configureGuardedScene(p, node, std::make_shared<ClearanceQuery>(&grid)));
  // Measured M4 handoff and refresh, translated so the first pose is (1, 0).
  const Eigen::Vector2d goal(1.252628703, -.125340823);
  const Eigen::Vector2d updated(1.117552435, -.055941151);
  const Eigen::Vector2d velocity(.543943259, -.257004882);
  Peer::readyCandidate(p);
  ASSERT_EQ(Peer::terminal(p, {1., 0.}, {.691470511, -.338381304}, goal), Outcome::COMMITTED);
  ASSERT_EQ(Peer::terminalCandidate(p)->position.getPieceNum(), 2);
  ASSERT_EQ(Peer::poll(p), Outcome::COMMITTED);
  ASSERT_TRUE(Peer::gate(p, 1, 10.));
  const auto refresh = [&](double time) {
    setTime(time);
    const auto point = Peer::reference(p).getPos(time - 10.);
    Peer::fieldWith(p, {});
    ASSERT_TRUE(Peer::nextFrame(p, point));
    p.safetyTimerCallback();
    ASSERT_TRUE(Peer::gate(p, 1, 10.));
  };
  for (double time : {10.05, 10.10, 10.15})
    ASSERT_NO_FATAL_FAILURE(refresh(time));
  setTime(10.20);
  Peer::fieldWith(p, {});
  ASSERT_TRUE(Peer::nextFrame(p, {updated.x(), updated.y(), 0.}));
  Peer::readyCandidate(p);
  ASSERT_EQ(Peer::terminal(p, updated, velocity, goal), Outcome::COMMITTED);
  ASSERT_EQ(Peer::poll(p), Outcome::KEPT_PREVIOUS);
  for (double time : {10.25, 10.30, 10.35})
    ASSERT_NO_FATAL_FAILURE(refresh(time));
  // At the next refresh even a bounded stop cannot fit the remaining space.
  setTime(10.40);
  const Eigen::Vector2d late(1.212125076, -.099112851);
  const Eigen::Vector2d late_velocity(.461295947, -.208157044);
  Peer::fieldWith(p, {});
  ASSERT_TRUE(Peer::nextFrame(p, {late.x(), late.y(), 0.}));
  Peer::readyCandidate(p);
  ASSERT_EQ(Peer::terminal(p, late, late_velocity, goal), Outcome::COMMITTED);
  ASSERT_GT(Peer::terminalCandidate(p)->position.getPos(.6).x(), goal.x() + .05);
  ASSERT_EQ(Peer::poll(p), Outcome::KEPT_PREVIOUS);
  EXPECT_TRUE(Peer::gate(p, 1, 10.));
  const auto & reference = Peer::reference(p);
  EXPECT_DOUBLE_EQ(reference.start_WT, 10.);
  EXPECT_TRUE(reference.getPos(1.).head<2>().isApprox(goal));
  EXPECT_TRUE(reference.getVel(1.).isZero(1e-8));
  // The refresh must recheck the retained reference against new obstacles.
  Peer::readyCandidate(p);
  ASSERT_EQ(Peer::terminal(p, updated, velocity, goal), Outcome::COMMITTED);
  Peer::fieldWith(p, {{goal.x(), goal.y(), 0.}});
  EXPECT_EQ(Peer::poll(p), Outcome::UNSAFE);
  EXPECT_TRUE(p.guardBlocked());
  EXPECT_FALSE(Peer::gate(p, 1, 10.));
}

TEST_F(PlanningBudgetTest, BrakingCommitsBeforeTheChassisStops)
{
  using Peer = MincoPlannerTestPeer;
  setTime(10.);
  StaticPriorCostmap grid(160, 160, .1, -4., -4.);
  MincoPlanner p;
  ASSERT_TRUE(Peer::configureGuardedScene(p, node, std::make_shared<ClearanceQuery>(&grid)));
  Peer::generateTrajectory(p, 1.07);
  Peer::brake(p);
  setTime(10.05);
  Peer::setMotion(p, 0., .19);
  Peer::fieldWith(p, {});
  ASSERT_TRUE(Peer::nextFrame(p, {1., 0., 0.}, .19));
  Peer::tick(p);
  ASSERT_EQ(Peer::state(p), MincoFsm::State::BRAKING);
  ASSERT_EQ(Peer::requestedGlobalSearch(p), std::optional(true));
  Peer::startWorker(p);
  ASSERT_TRUE(Peer::waitForResult(p));
  Peer::prompt(p);
  ASSERT_EQ(Peer::state(p), MincoFsm::State::FOLLOW_TRAJ);
  EXPECT_TRUE(Peer::gate(p, Peer::referenceId(p), 10.05));
  EXPECT_NEAR(Peer::reference(p).getVel(0.).x(), .19, 1e-8);
}

TEST_F(PlanningBudgetTest, GuardedTerminalStillRejectsBlockedGoal)
{
  setTime(10.);
  StaticPriorCostmap grid(200, 200, .1, 0., 0.);
  StaticPriorCostmap free_grid(200, 200, .1, 0., 0.);
  grid.setCost(21, 20, cost_values::LETHAL_OBSTACLE);
  MincoPlanner p;
  using Peer = MincoPlannerTestPeer;
  Peer::initialize(p, node, false);
  Peer::configureGlobalSearch(p, node, std::make_shared<ClearanceQuery>(&grid));
  Peer::installSafety(p, std::make_shared<ClearanceQuery>(&free_grid));
  Peer::terminalGuard(p);
  EXPECT_EQ(Peer::terminal(p, {2.09, 2.05}, {.125, 0.}, {2.11, 2.05}), MincoPlanner::PlanOutcome::UNSAFE);
  EXPECT_FALSE(Peer::terminalCandidate(p));
}

TEST_F(PlanningBudgetTest, BlockedTerminalPoseIsRejected)
{
  setTime(10.0);
  StaticPriorCostmap costmap(200, 200, 0.1, 0.0, 0.0);
  costmap.setCost(20, 20, cost_values::LETHAL_OBSTACLE);
  auto query = std::make_shared<ClearanceQuery>(&costmap);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  MincoPlannerTestPeer::configureGlobalSearch(p, node, query);
  MincoPlannerTestPeer::setMotion(p, 0.0);
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = goal.pose.position.y = 2.05;
  goal.pose.orientation.w = 1.0;
  ASSERT_FALSE(p.planAsync(goal, goal, true).has_value());
  ASSERT_TRUE(MincoPlannerTestPeer::waitForResult(p));
  EXPECT_EQ(p.planAsync(goal, goal, true), std::optional(MincoPlanner::PlanOutcome::UNSAFE));
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
}

TEST_F(PlanningBudgetTest, StaticObstacleRejectsTerminalPoseEvenWhenDynamicMapIsFree)
{
  setTime(10.0);
  StaticPriorCostmap static_map(200, 200, 0.1, 0.0, 0.0);
  StaticPriorCostmap dynamic_map(200, 200, 0.1, 0.0, 0.0);
  static_map.setCost(22, 20, cost_values::LETHAL_OBSTACLE);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  MincoPlannerTestPeer::configureGlobalSearch(p, node, std::make_shared<ClearanceQuery>(&static_map));
  MincoPlannerTestPeer::installSafety(p, std::make_shared<ClearanceQuery>(&dynamic_map));
  MincoPlannerTestPeer::setMotion(p, 0.0);
  geometry_msgs::msg::PoseStamped start, goal;
  start.header.frame_id = goal.header.frame_id = "map";
  start.pose.position.x = start.pose.position.y = goal.pose.position.y = 2.05;
  goal.pose.position.x = 2.25;
  start.pose.orientation.w = goal.pose.orientation.w = 1.0;
  ASSERT_FALSE(p.planAsync(start, goal, true).has_value());
  ASSERT_TRUE(MincoPlannerTestPeer::waitForResult(p));
  EXPECT_EQ(p.planAsync(start, goal, true), std::optional(MincoPlanner::PlanOutcome::UNSAFE));
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
}

TEST_F(PlanningBudgetTest, CancelDiscardsReadyTerminalPose)
{
  setTime(10.0);
  StaticPriorCostmap costmap(200, 200, 0.1, 0.0, 0.0);
  auto query = std::make_shared<ClearanceQuery>(&costmap);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  MincoPlannerTestPeer::configureGlobalSearch(p, node, query);
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = goal.pose.position.y = 2.0;
  goal.pose.orientation.w = 1.0;
  ASSERT_FALSE(p.planAsync(goal, goal, true).has_value());
  ASSERT_TRUE(MincoPlannerTestPeer::waitForResult(p));
  p.cancelGoal();
  EXPECT_FALSE(MincoPlannerTestPeer::poll(p).has_value());
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
}

TEST_F(PlanningBudgetTest, ShortTrajectoryReplansWithinRenewalWindow)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::followTrajectory(p, 0.5);
  setTime(0.39);
  MincoPlannerTestPeer::tick(p);
  EXPECT_FALSE(p.planningInProgress());
  setTime(0.41);
  ASSERT_FALSE(p.isTrajectoryTimeExpired(p.nowSeconds()));
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(false));
}

TEST_F(PlanningBudgetTest, LocalEndpointBrakesUsingRemainingArcLength)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  auto query = std::make_shared<ClearanceQuery>(&costmap);
  for (double lookahead : {3.5, 4.0, 4.5, 4.8}) {
    MincoPlanner p;
    MincoPlannerTestPeer::initialize(p, node, false);
    const auto trajectory = MincoPlannerTestPeer::optimizeStraightSegment(p, query, lookahead);
    ASSERT_FALSE(trajectory.empty());
    const double duration = trajectory.getTotalDuration();
    EXPECT_LT(trajectory.getPos(duration).x(), 6.0);
    const double remaining = 6.0 - trajectory.getPos(duration).x();
    EXPECT_NEAR(trajectory.getVel(duration).norm(), std::sqrt(4.0 * remaining), 1e-6);
  }
}

TEST_F(PlanningBudgetTest, DetourNearGoalKeepsNonzeroTerminalSpeedEvenOnHotStart)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  auto query = std::make_shared<ClearanceQuery>(&costmap);
  const auto path = makePath({{1, 1}, {2, 1}, {3, 1}, {4, 1}, {4, 4}, {3, 4}, {3, 1.8}});
  for (bool hot_start : {false, true}) {
    MincoPlanner p;
    MincoPlannerTestPeer::initialize(p, node, false);
    if (hot_start) {
      MincoPlannerTestPeer::readyCandidate(p, false, 5.0, 0.8, 0.0, 1.0);
      ASSERT_EQ(p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false),
        std::optional(MincoPlanner::PlanOutcome::COMMITTED));
    }
    const auto trajectory = MincoPlannerTestPeer::optimizePath(p, query, 2.0, path);
    ASSERT_FALSE(trajectory.empty());
    const double duration = trajectory.getTotalDuration();
    EXPECT_NEAR(trajectory.getPos(duration).x(), 3.0, 1e-6);
    EXPECT_NEAR(trajectory.getPos(duration).y(), 1.0, 1e-6);
    const double start_speed = hot_start ? 0.8 : 1.0;
    EXPECT_NEAR(trajectory.getVel(0.0).x(), start_speed, 1e-6);
    EXPECT_NEAR(trajectory.getVel(duration).x(), std::sqrt(start_speed * start_speed + 8.0), 1e-6);
  }
}

TEST_F(PlanningBudgetTest, ShortLocalPathRejectsUnreachableFixedBoundaryAfterRetry)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlanner::PlanOutcome outcome;
  const auto trajectory = MincoPlannerTestPeer::optimizePath(
    p, std::make_shared<ClearanceQuery>(&costmap), 0.5, makePath({{1, 1}, {1.5, 1}, {10, 1}}), &outcome);
  // The fixed terminal speed and zero boundary acceleration force this short
  // quintic above the 1.45 * max_acc gate, even after retiming.
  EXPECT_TRUE(trajectory.empty());
  EXPECT_EQ(outcome, MincoPlanner::PlanOutcome::UNSAFE);
}

TEST_F(PlanningBudgetTest, TurningLocalEndpointRespectsLastSegmentSpeedLimit)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  const auto path = makePath({{1, 1},
    {2, 1},
    {3, 1},
    {4, 1},
    {4, 2},
    {4, 3},
    {4, 4},
    {5, 4},
    {6, 4},
    {7, 4},
    {8, 4},
    {9, 4},
    {10, 4}});
  const auto trajectory =
    MincoPlannerTestPeer::optimizePath(p, std::make_shared<ClearanceQuery>(&costmap), 6.5, path);
  ASSERT_FALSE(trajectory.empty());
  const double end_speed = trajectory.getVel(trajectory.getTotalDuration()).norm();
  EXPECT_GT(end_speed, 0.1);
  EXPECT_LT(end_speed, 2.99);
}

TEST_F(PlanningBudgetTest, TimeAllocationUsesTheRequestedTerminalSpeed)
{
  MincoPlanner p;
  // L=2, v_start=1, a=2, v_end=3: uniform acceleration takes 1 s.
  EXPECT_NEAR(MincoPlannerTestPeer::allocateSingleSegment(p, 3.0), 1.0, 1e-9);
  EXPECT_GT(MincoPlannerTestPeer::allocateSingleSegment(p, 0.0), 1.0);
  const auto speeds = utils::propagateNodeSpeeds(
    Eigen::Vector4d(.25, .25, .25, .25), Eigen::Vector4d(3., 3., 1., 3.), 2., 3., 3.);
  EXPECT_TRUE(speeds.isApprox(
    (Eigen::Vector<double, 5>() << std::sqrt(3.), std::sqrt(2.), 1., 1., std::sqrt(2.)).finished()));
  const auto stop =
    utils::propagateNodeSpeeds(Eigen::Vector2d(.25, .25), Eigen::Vector2d(3., 3.), 2., 0., 0.);
  EXPECT_TRUE(stop.isApprox(Eigen::Vector3d(0., 1., 0.)));
}

TEST_F(PlanningBudgetTest, FinalGoalUsesZeroTerminalVelocity)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  const auto trajectory =
    MincoPlannerTestPeer::optimizeStraightSegment(p, std::make_shared<ClearanceQuery>(&costmap), 6.0);
  ASSERT_FALSE(trajectory.empty());
  const double duration = trajectory.getTotalDuration();
  EXPECT_NEAR(trajectory.getPos(duration).x(), 6.0, 1e-6);
  EXPECT_LT(trajectory.getVel(duration).norm(), 1e-6);
}

TEST_F(PlanningBudgetTest, HotStartReplansFromCurrentPoseWithOldDynamics)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::readyCandidate(p, false, 5.0, 0.5, 0.5, 1.0);
  ASSERT_EQ(p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false),
    std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  setTime(12.0);
  // Elapsed trajectory time is 2 s; spatial progress is only 1.75 s.
  constexpr double progress = 1.75;
  const double x = 1.0 + 0.5 * progress + 0.25 * progress * progress;
  const auto trajectory =
    MincoPlannerTestPeer::optimizeStraightSegment(p, std::make_shared<ClearanceQuery>(&costmap), 6.0, x);
  ASSERT_FALSE(trajectory.empty());
  const double old_time = 2.0 + 0.005;
  EXPECT_NEAR(trajectory.getPos(0.0).x(), x, 1e-6);
  EXPECT_NEAR(trajectory.getVel(0.0).x(), 0.5 + 0.5 * old_time, 1e-6);
  EXPECT_NEAR(trajectory.getAcc(0.0).x(), 0.5, 1e-6);
}

TEST_F(PlanningBudgetTest, HotStartYawTrajectoryInheritsOldYawPositionRateAndAcceleration)
{
  setTime(12.0);
  MincoPlanner p;
  Eigen::MatrixXd position_coefficients = Eigen::MatrixXd::Zero(3, 6);
  position_coefficients(0, 4) = 1.0;
  traj_opt::Trajectory position;
  position.emplace_back(3.0, position_coefficients);

  Eigen::MatrixXd yaw_coefficients = Eigen::MatrixXd::Zero(3, 6);
  yaw_coefficients(0, 5) = 0.4;
  yaw_coefficients(0, 4) = 0.2;
  yaw_coefficients(0, 3) = 0.05;
  traj_opt::Trajectory previous_yaw;
  previous_yaw.emplace_back(8.0, yaw_coefficients);

  const auto yaw = MincoPlannerTestPeer::optimizeYawFromCachedState(p, node, position, previous_yaw);
  ASSERT_FALSE(yaw.empty());
  constexpr double sample_time = 2.0;
  EXPECT_NEAR(yaw.getPos(0.0)(0), previous_yaw.getPos(sample_time)(0), 1e-8);
  EXPECT_NEAR(yaw.getVel(0.0)(0), previous_yaw.getVel(sample_time)(0), 1e-8);
  EXPECT_NEAR(yaw.getAcc(0.0)(0), previous_yaw.getAcc(sample_time)(0), 1e-8);
}

TEST_F(PlanningBudgetTest, HotStartRegeneratesRemainingRouteFromCurrentPose)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::readyCandidate(p, false, 5.0, 0.5, 0.5, 1.0);
  ASSERT_EQ(p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false),
    std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  setTime(12.0);

  // The robot trails its time-indexed reference but the new trajectory starts
  // at its current pose and uses the remaining global-path seed.
  constexpr double progress = 1.75;
  const double robot_x = 1.0 + 0.5 * progress + 0.25 * progress * progress;
  const auto trajectory = MincoPlannerTestPeer::optimizeStraightSegment(
    p, std::make_shared<ClearanceQuery>(&costmap), 6.0, robot_x);
  ASSERT_FALSE(trajectory.empty());
  EXPECT_NEAR(trajectory.getPos(0.0).x(), robot_x, 1e-6);
  double furthest_x = trajectory.getPos(0.0).x();
  double largest_backtrack = 0.0;
  for (double t = 0.0; t <= trajectory.getTotalDuration(); t += 0.025) {
    const double x = trajectory.getPos(t).x();
    furthest_x = std::max(furthest_x, x);
    largest_backtrack = std::max(largest_backtrack, furthest_x - x);
  }
  EXPECT_LT(largest_backtrack, 0.1) << "trajectory turns back from x=" << robot_x;
  EXPECT_NEAR(trajectory.getPos(trajectory.getTotalDuration()).x(), 6.0, 1e-6);
}

TEST_F(PlanningBudgetTest, HotStartNearPreviousEndStillStartsAtCurrentPose)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::readyCandidate(p, false, 2.4, 0.5, 0.5, 1.0);
  ASSERT_EQ(p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false),
    std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  setTime(12.0);
  const double x = 1.0 + 0.5 * 1.75 + 0.25 * 1.75 * 1.75;
  const auto trajectory =
    MincoPlannerTestPeer::optimizeStraightSegment(p, std::make_shared<ClearanceQuery>(&costmap), 6.0, x);
  ASSERT_FALSE(trajectory.empty());
  constexpr double old_time = 2.0 + 0.005;
  EXPECT_NEAR(trajectory.getPos(0.0).x(), x, 1e-6);
  EXPECT_NEAR(trajectory.getVel(0.0).x(), 0.5 + 0.5 * old_time, 1e-6);
  EXPECT_NEAR(trajectory.getAcc(0.0).x(), 0.5, 1e-6);
}

TEST_F(PlanningBudgetTest, DistantRobotRestartsFromMeasuredVelocity)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::readyCandidate(p, false, 5.0, 0.5, 0.0, 1.0);
  ASSERT_EQ(p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false),
    std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  setTime(12.0);
  const auto trajectory =
    MincoPlannerTestPeer::optimizeStraightSegment(p, std::make_shared<ClearanceQuery>(&costmap), 6.0, 4.0);
  ASSERT_FALSE(trajectory.empty());
  EXPECT_NEAR(trajectory.getVel(0.0).x(), 1.0, 1e-6);
  EXPECT_NEAR(trajectory.getAcc(0.0).norm(), 0.0, 1e-6);
}

TEST_F(PlanningBudgetTest, VelocityMismatchRestartsFromMeasuredVelocity)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::readyCandidate(p, false, 5.0, 3.0, 0.0, 1.0);
  ASSERT_EQ(p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false),
    std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  setTime(10.1);
  const auto trajectory =
    MincoPlannerTestPeer::optimizeStraightSegment(p, std::make_shared<ClearanceQuery>(&costmap), 6.0, 1.3);
  ASSERT_FALSE(trajectory.empty());
  EXPECT_NEAR(trajectory.getVel(0.0).x(), 1.0, 1e-6);
}

TEST_F(PlanningBudgetTest, DistantRobotDoesNotSpliceOldTrajectory)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::readyCandidate(p, false, 5.0, 0.5, 0.0, 1.0);
  ASSERT_EQ(p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false),
    std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  setTime(12.0);
  const auto trajectory =
    MincoPlannerTestPeer::optimizeStraightSegment(p, std::make_shared<ClearanceQuery>(&costmap), 6.0, 4.0);
  ASSERT_FALSE(trajectory.empty());
  EXPECT_NEAR(trajectory.getPos(0.0).x(), 4.0, 1e-6);
}

TEST_F(PlanningBudgetTest, TrackingDeviationWaitsForPeriodicReplan)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::followTrajectory(p);
  setTime(0.15);
  for (double x : {1.49, 1.51, 3.0}) {
    MincoPlannerTestPeer::setRobotX(p, x);
    EXPECT_EQ(MincoPlannerTestPeer::usesColdStart(p), x == 3.0);
    MincoPlannerTestPeer::tick(p);
    EXPECT_FALSE(p.planningInProgress());
  }
  setTime(1.01);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(false));
}

TEST_F(PlanningBudgetTest, UnsafeTrajectoryRequestsLocalReplan)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::followTrajectory(p);
  setTime(0.15);
  MincoPlannerTestPeer::markUnsafe(p);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(false));
}

TEST_F(PlanningBudgetTest, ChangedGoalRequestsGlobalSearch)
{
  setTime(10.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::followTrajectory(p);
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = 20.0;
  p.createPlan(goal, goal, {});
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(true));
}

TEST_F(PlanningBudgetTest, PollsReadyResultBeforeNextPeriodicTrigger)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::followTrajectory(p);
  setTime(1.01);
  MincoPlannerTestPeer::tick(p);
  ASSERT_TRUE(p.planningInProgress());
  MincoPlannerTestPeer::readyCandidate(p, false, 5.0);
  setTime(1.06);
  MincoPlannerTestPeer::tick(p);
  EXPECT_FALSE(p.planningInProgress());
  EXPECT_TRUE(MincoPlannerTestPeer::hasTrajectory(p));
  EXPECT_DOUBLE_EQ(MincoPlannerTestPeer::trajectoryStart(p), 1.06);
}

TEST_F(PlanningBudgetTest, ExpiredTrajectoryRevokesReference)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::followTrajectory(p);
  MincoPlannerTestPeer::installSafety(p, std::make_shared<ClearanceQuery>(&costmap));
  setTime(15.01);
  p.safetyTimerCallback();
  EXPECT_FALSE(p.isTrajSafe());
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
  p.safetyTimerCallback();
  EXPECT_FALSE(p.isTrajSafe());
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
}

TEST_F(PlanningBudgetTest, CollisionRevokesReference)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::followTrajectory(p);
  MincoPlannerTestPeer::installSafety(p, std::make_shared<ClearanceQuery>(&costmap));
  costmap.setCost(1, 0, cost_values::LETHAL_OBSTACLE);
  p.safetyTimerCallback();
  EXPECT_FALSE(p.isTrajSafe());
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
}

TEST_F(PlanningBudgetTest, MapMetadataCanChangeWhilePlannerIsComputing)
{
  MincoPlanner p;
  EXPECT_TRUE(MincoPlannerTestPeer::updateDuringComputation(p, false));
  EXPECT_FALSE(MincoPlannerTestPeer::updateDuringComputation(p, true));
}

TEST_F(PlanningBudgetTest, RechecksPendingCandidateAndRetainsOnlyVerifiedPreviousReference)
{
  setTime(10.);
  const geometry_msgs::msg::PoseStamped pose;
  StaticPriorCostmap grid(50, 30, .1, 0., 0.);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::installSafety(p, std::make_shared<ClearanceQuery>(&grid));
  MincoPlannerTestPeer::readyCandidate(p, false, 3., .5, 0., .55);
  ASSERT_EQ(p.planAsync(pose, pose, false), MincoPlanner::PlanOutcome::COMMITTED);

  setTime(11.);
  MincoPlannerTestPeer::readyCandidate(p, false, 2., .5, 0., 1.55);
  grid.setCost(12, 15, cost_values::LETHAL_OBSTACLE);
  EXPECT_EQ(p.planAsync(pose, pose, false), MincoPlanner::PlanOutcome::KEPT_PREVIOUS);
  EXPECT_DOUBLE_EQ(MincoPlannerTestPeer::trajectoryStart(p), 10.);
  EXPECT_TRUE(p.isTrajSafe());
  MincoPlannerTestPeer::readyOutcome(p, MincoPlanner::PlanOutcome::UNSAFE, false);
  EXPECT_EQ(p.planAsync(pose, pose, false), MincoPlanner::PlanOutcome::KEPT_PREVIOUS);

  // The position-based controller may still track this part despite elapsed ROS time.
  grid.setCost(12, 5, cost_values::LETHAL_OBSTACLE);
  MincoPlannerTestPeer::readyOutcome(p, MincoPlanner::PlanOutcome::UNSAFE, false);
  EXPECT_EQ(p.planAsync(pose, pose, false), MincoPlanner::PlanOutcome::UNSAFE);
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
  EXPECT_FALSE(p.isTrajSafe());
}

TEST_F(PlanningBudgetTest, CommitsOnlyCurrentExecutionAndGoal)
{
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  MincoPlannerTestPeer::readyCandidate(p);
  ASSERT_EQ(p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false),
    std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  EXPECT_TRUE(MincoPlannerTestPeer::hasTrajectory(p));

  MincoPlannerTestPeer::readyCandidate(p);
  p.deactivate();
  p.activate();
  MincoPlannerTestPeer::enable(p);
  EXPECT_FALSE(
    p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false).has_value());
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));

  MincoPlannerTestPeer::readyCandidate(p);
  geometry_msgs::msg::PoseStamped goal;
  goal.pose.position.x = 2.0;
  p.createPlan(goal, goal, {});
  EXPECT_FALSE(
    p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false).has_value());
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
}

TEST_F(PlanningBudgetTest, DelayedResultIsResubmittedNotFailed)
{
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::readyCandidate(p, true);
  EXPECT_FALSE(
    p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false).has_value());
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(false));
}

TEST_F(PlanningBudgetTest, StaleResultIsResubmittedInSameTick)
{
  setTime(10.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::readyCandidate(p);
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = 2.0;
  p.createPlan(goal, goal, {});
  EXPECT_FALSE(p.planAsync(goal, goal, true).has_value());
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(true));
}

TEST_F(PlanningBudgetTest, ExpiredFollowTimeoutRetriesLocallyWithoutRecoveryCount)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::followTrajectory(p, 0.5);
  setTime(0.61);
  MincoPlannerTestPeer::tick(p);
  ASSERT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(false));
  MincoPlannerTestPeer::readyOutcome(p, MincoPlanner::PlanOutcome::TIMEOUT, false);
  setTime(0.62);
  MincoPlannerTestPeer::tick(p);
  // Previously a failed expired refresh escalated to GENERATE_TRAJ (global search).
  EXPECT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::FOLLOW_TRAJ);
  EXPECT_EQ(MincoPlannerTestPeer::recoveryFailures(p), 0);
  setTime(0.83);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(false));
}

TEST_F(PlanningBudgetTest, GenerateTimeoutWaitsForCooldownWithoutRecoveryCount)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::generateTrajectory(p);
  MincoPlannerTestPeer::tick(p);
  ASSERT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(true));
  MincoPlannerTestPeer::readyOutcome(p, MincoPlanner::PlanOutcome::TIMEOUT, true);
  setTime(0.15);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::GENERATE_TRAJ);
  EXPECT_EQ(MincoPlannerTestPeer::recoveryFailures(p), 0);
  // Default 0.05 s cooldown blocks the same-mode retry, then lets it through.
  setTime(0.17);
  MincoPlannerTestPeer::tick(p);
  EXPECT_FALSE(MincoPlannerTestPeer::requestedGlobalSearch(p).has_value());
  setTime(0.21);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(true));
}

TEST_F(PlanningBudgetTest, GenerateInfeasibleRetriesEveryTick)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::generateTrajectory(p);
  MincoPlannerTestPeer::tick(p);
  MincoPlannerTestPeer::readyOutcome(p, MincoPlanner::PlanOutcome::INFEASIBLE, true);
  setTime(0.15);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::recoveryFailures(p), 1);
  EXPECT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::GENERATE_TRAJ);
  // The 50 ms cooldown expires exactly at the next 50 ms FSM tick.
  setTime(0.20);
  MincoPlannerTestPeer::tick(p);
  ASSERT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(true));
  MincoPlannerTestPeer::readyOutcome(p, MincoPlanner::PlanOutcome::INFEASIBLE, true);
  setTime(0.25);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::recoveryFailures(p), 2);
  // A global commit ends this streak, just like a successful local refresh.
  setTime(0.35);
  MincoPlannerTestPeer::readyCandidate(p);
  MincoPlannerTestPeer::tick(p);
  ASSERT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::FOLLOW_TRAJ);
  EXPECT_EQ(MincoPlannerTestPeer::recoveryFailures(p), 0);
}

TEST_F(PlanningBudgetTest, NewGoalInterruptsTimeoutCooldown)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::generateTrajectory(p);
  MincoPlannerTestPeer::tick(p);
  MincoPlannerTestPeer::readyOutcome(p, MincoPlanner::PlanOutcome::TIMEOUT, true);
  setTime(0.15);
  MincoPlannerTestPeer::tick(p);
  MincoPlannerTestPeer::tick(p);
  EXPECT_FALSE(MincoPlannerTestPeer::requestedGlobalSearch(p).has_value());
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = 20.0;
  goal.pose.orientation.w = 1.0;
  p.createPlan(goal, goal, {});
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(true));
}

TEST_F(PlanningBudgetTest, KeptPreviousDoesNotResetRecoveryFailures)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::followTrajectory(p);
  MincoPlannerTestPeer::recordRecoveryFailure(p);
  ASSERT_EQ(MincoPlannerTestPeer::recoveryFailures(p), 1);
  setTime(1.01);
  MincoPlannerTestPeer::tick(p);
  MincoPlannerTestPeer::readyOutcome(p, MincoPlanner::PlanOutcome::KEPT_PREVIOUS, false);
  setTime(1.06);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::FOLLOW_TRAJ);
  EXPECT_EQ(MincoPlannerTestPeer::recoveryFailures(p), 1);
  // A committed refresh still clears the count.
  MincoPlannerTestPeer::readyCandidate(p, false, 5.0);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::recoveryFailures(p), 0);
}

TEST_F(PlanningBudgetTest, RepeatedRecoveryWithoutCommitFailsGoal)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::generateTrajectory(p);
  // The recovery cooldown bounds the rate, and the per-goal attempt limit
  // must still terminate repeated escapes without a committed reference.
  const auto failed_at = MincoPlannerTestPeer::failUntilGoalFails(
    p,
    [this](double t) {
      setTime(t);
    },
    0.15,
    30.0);
  ASSERT_TRUE(failed_at.has_value());
  EXPECT_LT(*failed_at, 10.0);
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
  // FAILED is terminal for the goal: no further planning requests.
  for (int i = 0; i < 10; ++i) {
    setTime(*failed_at + 0.05 * (i + 1));
    MincoPlannerTestPeer::tick(p);
  }
  EXPECT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::FAILED);
  EXPECT_FALSE(MincoPlannerTestPeer::requestedGlobalSearch(p).has_value());
}

TEST_F(PlanningBudgetTest, FailedGoalIsRetriedWhenResubmitted)
{
  setTime(0.1);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node, false);
  MincoPlannerTestPeer::generateTrajectory(p);
  const auto failed_at = MincoPlannerTestPeer::failUntilGoalFails(
    p,
    [this](double t) {
      setTime(t);
    },
    0.15,
    30.0);
  ASSERT_TRUE(failed_at.has_value());
  // The BT re-requests the identical goal after recovery; it must not be deduplicated.
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = 10.0;
  goal.pose.orientation.w = 1.0;
  p.createPlan(goal, goal, {});
  setTime(*failed_at + 0.05);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::state(p), MincoFsm::State::GENERATE_TRAJ);
  setTime(*failed_at + 0.10);
  MincoPlannerTestPeer::tick(p);
  EXPECT_EQ(MincoPlannerTestPeer::requestedGlobalSearch(p), std::optional<bool>(true));
}

TEST(RecoverServerTest, StopWithoutEscapeDirectionDoesNotDisableLaterRecovery)
{
  RecoverServer server;
  RecoverServer::Config config;
  config.fail_threshold = 1;
  config.cooldown_sec = 1.0;
  server.configure(config);
  geometry_msgs::msg::PoseStamped pose;
  const auto no_map = [](const Eigen::Vector3d &) {
    return std::numeric_limits<double>::quiet_NaN();
  };
  Eigen::Vector2d escape_vel;
  EXPECT_EQ(server.handleReplanFailure(1.0, pose, no_map, escape_vel),
    RecoverServer::RecoveryDecision::ENTER_EMER_STOP);
  EXPECT_FALSE(server.inRecovery(1.0));
  // Within the cooldown no new recovery starts.
  EXPECT_EQ(
    server.handleReplanFailure(1.5, pose, no_map, escape_vel), RecoverServer::RecoveryDecision::NONE);
  // Previously recovery_active_ leaked and every later decision was NONE.
  EXPECT_EQ(server.handleReplanFailure(2.1, pose, no_map, escape_vel),
    RecoverServer::RecoveryDecision::ENTER_EMER_STOP);
}

TEST_F(PlanningBudgetTest, ExhaustedBudgetReportsTimeout)
{
  setTime(10.0);
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  MincoPlannerTestPeer::configureOptimization(p, std::make_shared<SlowQuery>(&costmap), 6.0);
  MincoPlannerTestPeer::seedStraightGlobalPath(p);
  MincoPlannerTestPeer::setPlanningBudget(p, 0.005);
  geometry_msgs::msg::PoseStamped current;
  current.pose.position.x = current.pose.position.y = 1.0;
  ASSERT_FALSE(p.planAsync(current, current, false).has_value());
  ASSERT_TRUE(MincoPlannerTestPeer::waitForResult(p));
  EXPECT_EQ(p.planAsync(current, current, false), std::optional(MincoPlanner::PlanOutcome::TIMEOUT));
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
}

TEST_F(PlanningBudgetTest, DeactivationDoesNotWaitForLongComputation)
{
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  auto started = MincoPlannerTestPeer::longComputation(p);
  ASSERT_EQ(started.wait_for(1s), std::future_status::ready);
  const auto before = std::chrono::steady_clock::now();
  p.deactivate();
  EXPECT_LT(std::chrono::steady_clock::now() - before, 50ms);
  EXPECT_TRUE(MincoPlannerTestPeer::workerStopped(p));
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
}

TEST_F(PlanningBudgetTest, ExecutionSubscriptionRunsWhilePlanningWithoutParentExecutor)
{
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  auto query = std::make_shared<CountingQuery>(&costmap);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  MincoPlannerTestPeer::readyCandidate(p);
  ASSERT_EQ(p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false),
    std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  MincoPlannerTestPeer::installSafety(p, query);
  MincoPlannerTestPeer::startCallbacks(p, node);
  auto publisher = node->create_publisher<std_msgs::msg::Bool>("/minco/execution_enabled", 10);
  publisher->on_activate();
  const auto discovery_deadline = std::chrono::steady_clock::now() + 1s;
  while (
    publisher->get_subscription_count() == 0 && std::chrono::steady_clock::now() < discovery_deadline) {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_GT(publisher->get_subscription_count(), 0U);
  auto started = MincoPlannerTestPeer::longComputation(p);
  ASSERT_EQ(started.wait_for(1s), std::future_status::ready);
  const auto safety_deadline = std::chrono::steady_clock::now() + 200ms;
  while (query->calls.load() == 0 && std::chrono::steady_clock::now() < safety_deadline) {
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_GT(query->calls.load(), 0);
  EXPECT_TRUE(MincoPlannerTestPeer::workerRunning(p));
  const auto before = std::chrono::steady_clock::now();
  std_msgs::msg::Bool stop;
  stop.data = false;
  publisher->publish(stop);
  while (!MincoPlannerTestPeer::stopped(p) && std::chrono::steady_clock::now() - before < 200ms) {
    std::this_thread::sleep_for(1ms);
  }
  RecordProperty("stop_response_ms",
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before).count());
  EXPECT_TRUE(MincoPlannerTestPeer::stopped(p));
  EXPECT_TRUE(MincoPlannerTestPeer::workerStopped(p));
}

TEST_F(PlanningBudgetTest, SafetyBudgetExhaustionRevokesReference)
{
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  auto query = std::make_shared<SlowQuery>(&costmap);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  MincoPlannerTestPeer::readyCandidate(p);
  ASSERT_EQ(p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false),
    std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  MincoPlannerTestPeer::installSafety(p, query);
  const auto before = std::chrono::steady_clock::now();
  p.safetyTimerCallback();
  EXPECT_LT(std::chrono::steady_clock::now() - before, 100ms);
  EXPECT_GT(query->calls, 0);
  EXPECT_LT(query->calls, 21);
  EXPECT_FALSE(p.isTrajSafe());
  EXPECT_FALSE(MincoPlannerTestPeer::hasTrajectory(p));
}

TEST(PlanningDeadlineTest, AstarChecksCancellationBeforeExpansion)
{
  std::vector<unsigned char> costs(100, 0);
  Astar astar(10, 10);
  astar.setCostmap(costs.data());
  astar.setStart(1, 1);
  astar.setGoal(8, 8);
  astar.setupNavFn(true);
  int calls = 0;
  EXPECT_FALSE(astar.propNavFnAstar(100, [&] {
    ++calls;
    return true;
  }));
  EXPECT_EQ(calls, 1);
}

TEST(PlanningDeadlineTest, MincoQuadratureHonorsDeadlineAndCancellation)
{
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  auto query = std::make_shared<SlowQuery>(&costmap);
  MincoOptimizer::Config cfg;
  cfg.magnitudeBounds = Eigen::Vector3d(0.1, 2.0, 4.0);
  cfg.penaltyWeights = Eigen::VectorXd::Ones(5);
  cfg.print_optimizer_log = false;
  MincoOptimizer optimizer(cfg);
  optimizer.setMap(query);
  const std::vector<Eigen::Vector3d> path{{1, 1, 0}, {5, 1, 0}, {10, 1, 0}};
  Eigen::Matrix3d start = Eigen::Matrix3d::Zero(), end = start;
  start.col(0) = path.front();
  end.col(0) = path.back();
  traj_opt::Trajectory result;
  {
    PlanningDeadline deadline(0.005, [] {
      return false;
    });
    EXPECT_THROW(optimizer.optimize(path, start, end, Eigen::Vector2d(2, 2), result), PlanningInterrupted);
  }
  EXPECT_GT(query->calls, 0);
  EXPECT_LT(query->calls, 34);
  query->calls = 0;
  {
    PlanningDeadline deadline(5.0, [&] {
      return query->calls >= 3;
    });
    EXPECT_THROW(optimizer.optimize(path, start, end, Eigen::Vector2d(2, 2), result), PlanningInterrupted);
  }
  EXPECT_EQ(query->calls, 3);
  EXPECT_NO_THROW(PlanningDeadline::check());  // worker scope has been removed
}

TEST(PlanningTimingBenchmark, LocalMincoP95P99)
{
  StaticPriorCostmap costmap(400, 400, 0.05, -10.0, -10.0);
  auto query = std::make_shared<GridQueryRef>(&costmap);

  MincoOptimizer::Config cfg;
  cfg.safe_dist = 0.35;
  cfg.max_vel = 3.0;
  cfg.max_acc = 2.0;
  cfg.rho = 100.0;
  cfg.smooth_eps = 0.01;
  cfg.magnitudeBounds = Eigen::Vector3d(cfg.safe_dist, cfg.max_vel, cfg.max_acc);
  cfg.penaltyWeights = Eigen::VectorXd(5);
  cfg.penaltyWeights << 50000.0, 1500.0, 1500.0, 100.0, 50.0;
  cfg.time_allocation_iters = 15;
  cfg.integral_res = 16;
  cfg.opt_accuracy = 1.0e-3;
  cfg.print_optimizer_log = false;

  const std::vector<Eigen::Vector3d> path{{0.0, 0.0, 0.0},
    {1.0, 0.2, 0.0},
    {2.0, 0.8, 0.0},
    {3.0, 1.1, 0.0},
    {4.0, 1.0, 0.0},
    {5.0, 0.4, 0.0},
    {6.0, 0.0, 0.0},
    {7.0, -0.2, 0.0},
    {8.0, 0.0, 0.0}};
  Eigen::Matrix3d start = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d end = Eigen::Matrix3d::Zero();
  start.col(0) = path.front();
  end.col(0) = path.back();
  VecDf local_magnitudes = VecDf::Constant(static_cast<int>(path.size()) - 1, cfg.max_vel);

  constexpr int warmup = 10;
  constexpr int samples = 100;
  MincoOptimizer optimizer(cfg);
  optimizer.setMap(query);
  for (int i = 0; i < warmup; ++i) {
    traj_opt::Trajectory output;
    ASSERT_TRUE(std::isfinite(optimizer.optimize(path, start, end, local_magnitudes, output)));
  }

  std::vector<double> durations;
  durations.reserve(samples);
  for (int i = 0; i < samples; ++i) {
    traj_opt::Trajectory output;
    const auto before = std::chrono::steady_clock::now();
    ASSERT_TRUE(std::isfinite(optimizer.optimize(path, start, end, local_magnitudes, output)));
    durations.push_back(
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before).count());
  }

  const double p50 = percentileMs(durations, 0.50);
  const double p95 = percentileMs(durations, 0.95);
  const double p99 = percentileMs(durations, 0.99);
  const double max = *std::max_element(durations.begin(), durations.end());
  RecordProperty("sample_count", samples);
  RecordProperty("p50_ms", p50);
  RecordProperty("p95_ms", p95);
  RecordProperty("p99_ms", p99);
  RecordProperty("max_ms", max);
  std::cout << "LOCAL_MINCO timing_ms p50=" << p50 << " p95=" << p95 << " p99=" << p99 << " max=" << max
            << " samples=" << samples << std::endl;
}

TEST(PlanningTimingBenchmark, GlobalAstarP95P99)
{
  StaticPriorCostmap costmap(200, 200, 0.05, -5.0, -5.0);
  auto query = std::make_shared<GridQueryRef>(&costmap);
  auto clearance = std::make_shared<ClearanceQuery>(&costmap);
  std::vector<unsigned char> values;
  ASSERT_TRUE(query->copyValues(values));
  ASSERT_EQ(values.size(), 200U * 200U);

  constexpr int warmup = 5;
  constexpr int samples = 100;
  std::vector<double> durations;
  durations.reserve(samples);
  for (int sample = -warmup; sample < samples; ++sample) {
    Astar astar(200, 200);
    astar.setMap(query);
    astar.setESDFQuery(clearance);
    astar.setCollisionDistance(0.2);
    astar.setStart(20, 20);
    astar.setGoal(180, 180);
    astar.setCostmap(values.data(), true, false);
    const auto before = std::chrono::steady_clock::now();
    astar.setupNavFn(true);
    const int cycles_per_step = std::max(200 * 200 / 20, 200 + 200);
    int remaining = 200 * 200 * 9999;
    while (remaining > 0 && astar.propNavFnAstar(cycles_per_step)) {
      remaining -= cycles_per_step;
    }
    ASSERT_TRUE(astar.calcPath(200 * 200 / 2));
    if (sample >= 0) {
      durations.push_back(
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before).count());
    }
  }

  const double p50 = percentileMs(durations, 0.50);
  const double p95 = percentileMs(durations, 0.95);
  const double p99 = percentileMs(durations, 0.99);
  const double max = *std::max_element(durations.begin(), durations.end());
  RecordProperty("sample_count", samples);
  RecordProperty("p50_ms", p50);
  RecordProperty("p95_ms", p95);
  RecordProperty("p99_ms", p99);
  RecordProperty("max_ms", max);
  std::cout << "GLOBAL_ASTAR timing_ms p50=" << p50 << " p95=" << p95 << " p99=" << p99 << " max=" << max
            << " samples=" << samples << std::endl;
}

TEST(SmacGoalApproach, PlansToGoalWhenStartAlreadyInsideSearchTolerance)
{
  // The tighter Nav2 goal check still needs a trackable approach path here.
  StaticPriorCostmap costmap(200, 200, 0.05, 0.0, 0.0);
  auto query = std::make_shared<GridQueryRef>(&costmap);
  smac::SmacPlanner2DSimple smac;
  smac.setMap(query);
  smac.setParameters(false, 1000000, 0.3F);
  smac::SmacPlanner2DSimple::CoordinateVector path;
  ASSERT_TRUE(smac.createPath(92, 145, 89, 145, path));
  ASSERT_GE(path.size(), 2U);
  EXPECT_EQ(path.front().x, 89.0F);
  EXPECT_EQ(path.front().y, 145.0F);
  EXPECT_EQ(path.back().x, 92.0F);
  EXPECT_EQ(path.back().y, 145.0F);
}

TEST(PlanningTimingBenchmark, GlobalSmacP95P99)
{
  StaticPriorCostmap costmap(200, 200, 0.05, -5.0, -5.0);
  for (unsigned int y = 0; y < 200; ++y) {
    if (y < 92 || y > 108) {
      costmap.setCost(100, y, cost_values::LETHAL_OBSTACLE);
    }
  }
  for (unsigned int x = 115; x < 185; ++x) {
    if (x < 148 || x > 162) {
      costmap.setCost(x, 100, cost_values::LETHAL_OBSTACLE);
    }
  }
  auto query = std::make_shared<GridQueryRef>(&costmap);
  auto clearance = std::make_shared<ClearanceQuery>(&costmap);
  smac::SmacPlanner2DSimple smac;
  smac.setMap(query);
  smac.setESDFQuery(clearance);
  smac.setCollisionDistance(0.2);
  smac.setParameters(false, 1000000, 0.3F);

  constexpr int warmup = 5;
  constexpr int samples = 100;
  std::vector<double> durations;
  durations.reserve(samples);
  for (int sample = -warmup; sample < samples; ++sample) {
    smac::SmacPlanner2DSimple::CoordinateVector path;
    const auto before = std::chrono::steady_clock::now();
    ASSERT_TRUE(smac.createPath(20, 20, 180, 180, path));
    if (sample >= 0) {
      durations.push_back(
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before).count());
    }
  }

  const double p50 = percentileMs(durations, 0.50);
  const double p95 = percentileMs(durations, 0.95);
  const double p99 = percentileMs(durations, 0.99);
  const double max = *std::max_element(durations.begin(), durations.end());
  RecordProperty("sample_count", samples);
  RecordProperty("p50_ms", p50);
  RecordProperty("p95_ms", p95);
  RecordProperty("p99_ms", p99);
  RecordProperty("max_ms", max);
  std::cout << "GLOBAL_SMAC timing_ms p50=" << p50 << " p95=" << p95 << " p99=" << p99 << " max=" << max
            << " samples=" << samples << std::endl;
}

TEST_F(PlanningBudgetTest, SafetyCheckP95P99)
{
  StaticPriorCostmap costmap(30, 30, 1.0, 0.0, 0.0);
  auto query = std::make_shared<CountingQuery>(&costmap);
  MincoPlanner p;
  MincoPlannerTestPeer::initialize(p, node);
  MincoPlannerTestPeer::readyCandidate(p);
  ASSERT_EQ(p.planAsync(geometry_msgs::msg::PoseStamped{}, geometry_msgs::msg::PoseStamped{}, false),
    std::optional(MincoPlanner::PlanOutcome::COMMITTED));
  MincoPlannerTestPeer::installSafety(p, query);

  constexpr int warmup = 10;
  constexpr int samples = 100;
  for (int i = 0; i < warmup; ++i) {
    p.safetyTimerCallback();
  }
  std::vector<double> durations;
  durations.reserve(samples);
  for (int i = 0; i < samples; ++i) {
    const auto before = std::chrono::steady_clock::now();
    p.safetyTimerCallback();
    durations.push_back(
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before).count());
  }

  const double p50 = percentileMs(durations, 0.50);
  const double p95 = percentileMs(durations, 0.95);
  const double p99 = percentileMs(durations, 0.99);
  const double max = *std::max_element(durations.begin(), durations.end());
  RecordProperty("sample_count", samples);
  RecordProperty("p50_ms", p50);
  RecordProperty("p95_ms", p95);
  RecordProperty("p99_ms", p99);
  RecordProperty("max_ms", max);
  std::cout << "SAFETY_CHECK timing_ms p50=" << p50 << " p95=" << p95 << " p99=" << p99 << " max=" << max
            << " samples=" << samples << std::endl;
}
}  // namespace
}  // namespace minco_planner
