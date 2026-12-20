#include "minco_core/header.hpp"
#include "rog_map/query_adapter.hpp"

#include <gtest/gtest.h>

namespace minco_planner {
namespace {

using Smac = smac::SmacPlanner2DSimple;

class PathGeometry : public testing::Test
{
protected:
  const rclcpp::Logger logger{rclcpp::get_logger("PathGeometry")};
  std::shared_ptr<StaticPriorCostmap> map = std::make_shared<StaticPriorCostmap>(32, 24, .05, 0., 0.);
  Smac smac;
  Smac::CoordinateVector path;

  void SetUp() override
  {
    smac.setMap(map);
    smac.setParameters(false, 1000000, .30f);
  }
};

TEST_F(PathGeometry, ReconfiguringSameSizeSearchDoesNotReuseClosedCells)
{
  ASSERT_TRUE(smac.createPath(2, 10, 22, 10, path));
  smac.setMap(std::make_shared<StaticPriorCostmap>(32, 24, .05, 0., 0.));
  EXPECT_TRUE(smac.createPath(2, 10, 22, 10, path));
  smac.setESDFQuery(nullptr);
  EXPECT_TRUE(smac.createPath(2, 10, 22, 10, path));
  smac.setCollisionDistance(.2);
  EXPECT_TRUE(smac.createPath(2, 10, 22, 10, path));
  smac.setMap(std::make_shared<StaticPriorCostmap>(24, 32, .05, 0., 0.));
  EXPECT_TRUE(smac.createPath(2, 10, 22, 10, path));
}

TEST_F(PathGeometry, ExactGoalMustBeReachableEvenInsideSearchTolerance)
{
  PlannerModeContext mode;
  mode.configure({}, nullptr, map, nullptr, logger);
  GlobalPathSearcher search;
  search.configure(nullptr, nullptr, &smac, true, false, .30, logger);
  search.setQuery(map);
  geometry_msgs::msg::Pose start, goal;
  map->mapToWorld(2, 10, start.position.x, start.position.y);
  map->mapToWorld(22, 10, goal.position.x, goal.position.y);
  goal.position.x += .02;
  goal.orientation.z = 1.;
  nav_msgs::msg::Path plan;
  const auto run = [&] {
    return search.makePlan(start, goal, mode, .30, nullptr, plan);
  };

  map->setCost(22, 10, cost_values::LETHAL_OBSTACLE);
  EXPECT_FALSE(run());
  EXPECT_TRUE(plan.poses.empty());
  map->setCost(22, 10, cost_values::FREE_SPACE);
  for (unsigned y = 0; y < map->sizeY(); ++y) {
    map->setCost(19, y, cost_values::LETHAL_OBSTACLE);
  }
  EXPECT_FALSE(run());
  EXPECT_TRUE(plan.poses.empty());

  // A detour through a single open cell must still reach the original pose.
  map->setCost(19, 12, cost_values::FREE_SPACE);
  ASSERT_TRUE(run());
  ASSERT_FALSE(plan.poses.empty());
  EXPECT_EQ(plan.poses.back().pose, goal);
  EXPECT_TRUE(std::any_of(plan.poses.begin(), plan.poses.end(), [](const auto & pose) {
    return pose.pose.position.y > .60;
  }));
  map->setCost(2, 10, cost_values::LETHAL_OBSTACLE);
  EXPECT_FALSE(run());
  EXPECT_TRUE(plan.poses.empty());
}

TEST_F(PathGeometry, DiagonalEdgesCannotClipBlockedCardinalNeighbors)
{
  for (unsigned y = 0; y < map->sizeY(); ++y) {
    map->setCost(y < 10 ? 13 : 12, y, cost_values::LETHAL_OBSTACLE);
  }
  EXPECT_FALSE(smac.createPath(2, 10, 22, 10, path));
  map->setCost(12, 10, cost_values::FREE_SPACE);
  ASSERT_TRUE(smac.createPath(2, 10, 22, 10, path));
  for (size_t i = 1; i < path.size(); ++i) {
    EXPECT_TRUE(map->isFree(path[i].x, path[i - 1].y));
    EXPECT_TRUE(map->isFree(path[i - 1].x, path[i].y));
  }
}

TEST_F(PathGeometry, LocalSeedChecksEveryEdgeAgainstBothMaps)
{
  auto live = std::make_shared<StaticPriorCostmap>(32, 24, .05, 0., 0.);
  PlannerModeParams params;
  params.rog_frame = "map";
  params.collisionDistance = .20;
  params.priormap_rog_boundary_margin = 0.;
  PlannerModeContext mode;
  mode.configure(params, live, map, nullptr, logger);
  LocalPathProcessor processor;
  processor.configure(6., 3., 2., .3, logger);
  std::vector<geometry_msgs::msg::PoseStamped> route(2);
  auto set = [&](size_t i, unsigned x, unsigned y) {
    map->mapToWorld(x, y, route[i].pose.position.x, route[i].pose.position.y);
  };
  set(0, 2, 10);
  set(1, 22, 10);
  const auto seed = [&] {
    return processor.buildSeed(route, route.front(), mode);
  };
  ASSERT_TRUE(seed().valid);
  live->setCost(12, 10, cost_values::LETHAL_OBSTACLE);
  EXPECT_FALSE(seed().valid);
  live->setCost(12, 10, cost_values::FREE_SPACE);
  map->setCost(22, 10, cost_values::LETHAL_OBSTACLE);
  EXPECT_FALSE(seed().valid);
  set(1, 3, 11);
  map->setCost(3, 10, cost_values::LETHAL_OBSTACLE);
  EXPECT_FALSE(seed().valid);
  route.resize(3);
  set(1, 2, 11);
  set(2, 3, 11);
  const auto bend = seed();
  ASSERT_TRUE(bend.valid);
  ASSERT_EQ(bend.sparse_waypoints.size(), 3u);
  EXPECT_NEAR(bend.sparse_waypoints[1].x(), .125, 1e-10);
  EXPECT_NEAR(bend.sparse_waypoints[1].y(), .575, 1e-10);
  auto robot = route.front();
  robot.pose.position.x += .05;
  EXPECT_FALSE(processor.buildSeed(route, robot, mode).valid);
}

TEST_F(PathGeometry, SparseRepairNeverAppendsAnUncheckedCornerOrGoal)
{
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i < 20; ++i) {
    points.emplace_back(.05 * i, .5, 0.);
  }
  const auto wall = [](const auto & a, const auto & b) {
    return a.x() > .84 || b.x() < .84;
  };
  EXPECT_TRUE(utils::getSparseWaypoints(points, 3., 2., true, wall).empty());
}

TEST_F(PathGeometry, OffsetLiveCellsBlockExactGoalsAndCauseDetoursBetweenPriorCentres)
{
  auto live = std::make_shared<rog_map::QueryAdapter>();
  auto clear = std::make_shared<rog_map::MapSnapshot>();
  clear->width = 100;
  clear->height = 50;
  clear->origin_x = .16;
  clear->origin_y = .28;
  clear->resolution = .01;
  clear->values.assign(5000, 0);
  clear->distances.assign(5000, 1.);
  clear->field_stale = false;
  live->update(clear, nullptr);
  PlannerModeContext mode;
  PlannerModeParams params;
  params.rog_frame = "map";
  params.collisionDistance = .20;
  mode.configure(params, live, map, nullptr, logger);
  GlobalPathSearcher search;
  search.configure(nullptr, nullptr, &smac, true, false, .30, logger);
  smac.setCollisionDistance(.20);
  geometry_msgs::msg::Pose start, goal;
  map->mapToWorld(2, 10, start.position.x, start.position.y);
  map->mapToWorld(22, 10, goal.position.x, goal.position.y);
  goal.position.x += .02;
  nav_msgs::msg::Path plan;
  const auto run = [&] {
    return search.makePlan(start, goal, mode, .30, nullptr, plan);
  };
  ASSERT_TRUE(run());  // Start outside the local window still uses the static prior.

  auto blocked = std::make_shared<rog_map::MapSnapshot>(*clear);
  blocked->values[24 * 100 + 98] = cost_values::LETHAL_OBSTACLE;
  live->update(blocked, nullptr);
  EXPECT_FALSE(run());
  EXPECT_TRUE(plan.poses.empty());

  // The exact goal can also be clear when its prior cell centre is not.
  // A route from the right is possible without touching the centre.
  auto centreBlocked = std::make_shared<rog_map::MapSnapshot>(*clear);
  centreBlocked->distances[24 * 100 + 96] = 0.;
  live->update(centreBlocked, nullptr);
  EXPECT_TRUE(run());

  auto obstacle = std::make_shared<rog_map::MapSnapshot>(*clear);
  obstacle->values[24 * 100 + 44] = cost_values::LETHAL_OBSTACLE;
  live->update(obstacle, nullptr);
  ASSERT_TRUE(run());
  EXPECT_TRUE(std::any_of(plan.poses.begin(), plan.poses.end(), [](const auto & p) {
    return std::abs(p.pose.position.y - .525) > .02;
  }));
  auto stale = std::make_shared<rog_map::MapSnapshot>(*clear);
  stale->field_stale = true;
  live->update(stale, nullptr);
  EXPECT_FALSE(run());
}

TEST_F(PathGeometry, OneSearchUsesOneLiveSnapshotAndTheNextSearchObservesTheUpdate)
{
  auto live = std::make_shared<rog_map::QueryAdapter>();
  auto clear = std::make_shared<rog_map::MapSnapshot>();
  clear->width = 32;
  clear->height = 24;
  clear->resolution = .05;
  clear->values.assign(32 * 24, 0);
  clear->distances.assign(32 * 24, 1.);
  clear->field_stale = false;
  auto blocked = std::make_shared<rog_map::MapSnapshot>(*clear);
  for (int i = 0; i < 24; ++i) {
    blocked->distances[32 * i + 12] = 0.;
  }
  live->update(clear, nullptr);
  PlannerModeContext mode;
  PlannerModeParams params;
  params.rog_frame = "map";
  params.collisionDistance = .20;
  mode.configure(params, live, map, nullptr, logger);
  GlobalPathSearcher search;
  search.configure(nullptr, nullptr, &smac, true, false, .30, logger);
  search.setQuery(map);
  smac.setESDFQuery(mode.dynamicQuery());
  smac.setCollisionDistance(.2);
  geometry_msgs::msg::Pose start, goal;
  map->mapToWorld(2, 10, start.position.x, start.position.y);
  map->mapToWorld(22, 10, goal.position.x, goal.position.y);
  nav_msgs::msg::Path plan;
  EXPECT_TRUE(search.makePlan(
    start,
    goal,
    mode,
    .30,
    [&] {
      live->update(blocked, nullptr);
      return false;
    },
    plan));
  EXPECT_FALSE(search.makePlan(start, goal, mode, .30, nullptr, plan));
  live->update(nullptr, nullptr);
  EXPECT_FALSE(search.makePlan(start, goal, mode, .30, nullptr, plan));
}

}  // namespace
}  // namespace minco_planner
