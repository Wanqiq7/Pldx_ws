#include "minco_core/components/planner_mode_context.hpp"
#include "minco_core/components/velocity_field.hpp"
#include "rog_map/query_adapter.hpp"

#include <cctype>
#include <limits>

namespace minco_planner {

void PlannerModeContext::configure(const PlannerModeParams & params,
  const std::shared_ptr<rog_map::MapQueryInterface> & raw_rog_query,
  const std::shared_ptr<rog_map::MapQueryInterface> & static_global_map,
  const std::shared_ptr<tf2_ros::Buffer> & tf,
  const rclcpp::Logger & logger)
{
  params_ = params;
  map_frame_ = params_.map_frame.empty() ? "map" : params_.map_frame;
  rog_frame_ = params_.rog_frame.empty() ? "camera_init" : params_.rog_frame;

  std::string mode_upper = params_.planner_mode;
  std::transform(mode_upper.begin(), mode_upper.end(), mode_upper.begin(), [](unsigned char c) {
    return static_cast<char>(std::toupper(c));
  });

  mode_ = PlannerMode::PRIORMAP;
  if (mode_upper == "EXPLORATION") {
    mode_ = PlannerMode::EXPLORATION;
  } else if (mode_upper != "PRIORMAP") {
    RCLCPP_WARN(logger,
      "[MincoPlanner] Unknown planner_mode='%s', fallback to PRIORMAP.",
      params_.planner_mode.c_str());
  }

  if (mode_ == PlannerMode::PRIORMAP) {
    planning_frame_ = map_frame_;
    output_frame_ = map_frame_;
    direct_odom_pose_ = false;
    if (!params_.priormap_use_static_global_search) {
      RCLCPP_WARN(logger,
        "[MincoPlanner] priormap.use_static_global_search=false is unsupported by planner_mode=PRIORMAP; "
        "forcing static prior map global search to preserve map semantics.");
    }
  } else {
    planning_frame_ = rog_frame_;
    output_frame_ = rog_frame_;
    direct_odom_pose_ = true;
  }

  rebuildQueries(raw_rog_query, static_global_map, tf, logger);
}

bool PlannerModeContext::pinQueries()
{
  if (pinned_) {
    return true;
  }
  if (!dynamic_query_) {
    return mode_ == PlannerMode::PRIORMAP && global_query_;
  }
  auto pinned = PlanningQuery::capture(dynamic_query_);
  if (!pinned.query) {
    return false;
  }
  dynamic_query_ = pinned.query;
  pinned_ = std::make_shared<PlanningQuery>(std::move(pinned));
  if (mode_ == PlannerMode::EXPLORATION) {
    global_query_ = sparsify_query_ = dynamic_query_;
  }
  return true;
}

void PlannerModeContext::bindVelocityField(const std::vector<VelocityTarget> & targets)
{
  if (pinned_ && !targets.empty()) {
    VelocityFieldConfig config;
    config.pred_horizon = 1.5;
    config.max_forward_len = 1.5;
    config.speed_threshold = 0.08;
    config.speed_full = 0.35;
    config.lateral_margin = 0.42;
    config.rear_margin = 0.08;
    config.max_distance_delta = 0.65;
    dynamic_query_ = std::make_shared<VelocityMapQuery>(*pinned_, VelocityField(targets, config));
  }
}

bool PlannerModeContext::hasLiveField() const
{
  return pinned_ && pinned_->field;
}

bool PlannerModeContext::liveLineFree(const Eigen::Vector3d & a, const Eigen::Vector3d & b) const
{
  return !pinned_ || pinned_->edgeClear(a, b, params_.collisionDistance);
}

void PlannerModeContext::logEndpointRejection(
  const rclcpp::Logger & logger, const char * endpoint, const Eigen::Vector3d & point) const
{
  if (!hasLiveField()) {
    return;
  }
  const auto & field = *pinned_->field;
  const auto result = pinned_->query->query(point);
  const Eigen::Vector3d local = pinned_->toField * point;
  unsigned int mx, my;
  const int cost =
    pinned_->query->worldToMap(point.x(), point.y(), mx, my) ? pinned_->query->value(mx, my) : -1;
  // Describe the closest occupied cell in the same snapshot. Interpolation
  // can involve multiple seeds, so the actual clearance is logged separately.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  Eigen::Vector2d seed(nan, nan);
  size_t nearest = field.obstacle_sources.size();
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < field.obstacle_sources.size(); ++i) {
    if (!field.obstacle_sources[i]) {
      continue;
    }
    const Eigen::Vector2d center(field.origin_x + (i % field.width + .5) * field.resolution,
      field.origin_y + (i / field.width + .5) * field.resolution);
    const double d2 = (center - local.head<2>()).squaredNorm();
    if (d2 < best) {
      nearest = i;
      best = d2;
      seed = center;
    }
  }
  const unsigned source = nearest < field.obstacle_sources.size() ? field.obstacle_sources[nearest] : 0;
  using namespace rog_map::obstacle_source;
  RCLCPP_WARN(logger,
    "[MincoPlanner] live endpoint rejected %s world=(%.4f,%.4f) local=(%.4f,%.4f) "
    "status=%s cost=%d distance=%.5f limit=%.5f stamp=%.6f snapshot=%llu projection=%llu mask=%llu "
    "field=%llu "
    "nearest_local=(%.4f,%.4f) prior=%d live=%d held=%d filled=%d terrain=%d height_delta=%.4f",
    endpoint,
    point.x(),
    point.y(),
    local.x(),
    local.y(),
    rog_map::queryStatusName(result.status),
    cost,
    result.distance,
    params_.collisionDistance,
    field.stamp,
    static_cast<unsigned long long>(field.snapshot_sequence),
    static_cast<unsigned long long>(field.projection_sequence),
    static_cast<unsigned long long>(field.mask_sequence),
    static_cast<unsigned long long>(field.field_sequence),
    seed.x(),
    seed.y(),
    bool(source & kPrior),
    bool(source & kLive),
    bool(source & kHeld),
    bool(source & kFilled),
    source && nearest < field.terrain_types.size() ? field.terrain_types[nearest] : -1,
    source && nearest < field.height_deltas.size() ? field.height_deltas[nearest] : nan);
}

void PlannerModeContext::rebuildQueries(const std::shared_ptr<rog_map::MapQueryInterface> & raw_rog_query,
  const std::shared_ptr<rog_map::MapQueryInterface> & static_global_map,
  const std::shared_ptr<tf2_ros::Buffer> & tf,
  const rclcpp::Logger & logger)
{
  pinned_.reset();
  if (mode_ == PlannerMode::PRIORMAP) {
    global_query_ = static_global_map;
    dynamic_query_ = raw_rog_query ? std::make_shared<FrameAwareRogQuery>(
                                       raw_rog_query, tf, map_frame_, rog_frame_, logger)
                                   : nullptr;
    sparsify_query_ = global_query_;
  } else {
    global_query_ = raw_rog_query;
    dynamic_query_ = raw_rog_query;
    sparsify_query_ = raw_rog_query;
  }
}

}  // namespace minco_planner
