#include "minco_core/static_prior_costmap.hpp"
#include "smac_search/smac_planner_2d_simple.hpp"

#include <gtest/gtest.h>

namespace minco_planner::smac {
TEST(PassageTime, CountsOneCrossingInEachDirection)
{
  PassageTime gate{false, 1., 2., 3., 0.7, 1.2};
  EXPECT_DOUBLE_EQ(gate.delay(.9, 2.2, 1., 2.3) + gate.delay(1., 2.3, 1.1, 2.4), .7);
  EXPECT_DOUBLE_EQ(gate.delay(1.1, 2.4, 1., 2.3) + gate.delay(1., 2.3, .9, 2.2), 1.2);
  EXPECT_DOUBLE_EQ(gate.delay(.9, 1., 1.1, 1.), 0.);
  EXPECT_DOUBLE_EQ(gate.delay(1., 2., 1., 3.), 0.);
  gate.along_y = true;
  EXPECT_DOUBLE_EQ(gate.delay(2.2, .9, 2.4, 1.1), .7);
}

TEST(PassageTime, RejectsInvalidInputs)
{
  EXPECT_THROW(PassageTime::parse({}), std::invalid_argument);
  EXPECT_THROW(PassageTime::parse({0, 1, 2}), std::invalid_argument);
  EXPECT_THROW(PassageTime::parse({2, 1, 2, 3, 1, 0}), std::invalid_argument);
  EXPECT_THROW(PassageTime::parse({0, 1, 2, 3, 0, -1}), std::invalid_argument);
  EXPECT_THROW(PassageTime::parse({0, 1, 2, 3, -1, 0}), std::invalid_argument);
  EXPECT_THROW(PassageTime::parse({0, 1, 3, 2, 1, 0}), std::invalid_argument);
  EXPECT_THROW(PassageTime::parse({0, 1, 2, 3, 1, NAN}), std::invalid_argument);
}

class RouteCost : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  int crossing(const std::string & model, uint8_t cost, double speed = 1., bool close_bypass = false)
  {
    auto map = std::make_shared<StaticPriorCostmap>(9, 7, 1., 0., 0.);
    for (unsigned int i = 0; i < 7; ++i) {
      map->setCost(4, i, 253);
    }
    map->setCost(4, 3, cost);
    if (!close_bypass) {
      map->setCost(4, 1, 0);
    }
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("route_cost_test");
    if (!model.empty()) {
      node->declare_parameter("planner.smac_2d.route_model", model);
    }
    node->declare_parameter("planner.smac_2d.cruise_mps", speed);
    node->declare_parameter("planner.smac_2d.passages", std::vector<double>{0, 4.5, 3., 4., 1., .5});
    SmacPlanner2DSimple planner;
    planner.configure(node, "planner.");
    planner.setMap(map);
    planner.setParameters(false, 10000, 0.);
    SmacPlanner2DSimple::CoordinateVector path;
    if (planner.createPath(0, 3, 8, 3, path)) {
      for (const auto & point : path) {
        if (point.x == 4) {
          return static_cast<int>(point.y);
        }
      }
    }
    return -1;
  }
};

TEST_F(RouteCost, RemovesThresholdSwitchButKeepsHardExclusions)
{
  EXPECT_EQ(crossing("", 129), 1);
  EXPECT_THROW(crossing("typo", 129), std::invalid_argument);
  EXPECT_EQ(crossing("legacy", 128), 3);
  EXPECT_EQ(crossing("legacy", 129), 1);
  EXPECT_EQ(crossing("smooth", 128), 3);
  EXPECT_EQ(crossing("smooth", 129), 3);
  for (auto model : {"legacy", "smooth", "time"}) {
    EXPECT_EQ(crossing(model, 253), 1);
    EXPECT_EQ(crossing(model, 253, 1., true), -1);
    EXPECT_EQ(crossing(model, 254, 1., true), -1);
    EXPECT_EQ(crossing(model, 255, 1., true), -1);
    EXPECT_EQ(crossing(model, 252, 1., true), 3);
  }
}

TEST_F(RouteCost, TradesOneSecondAgainstBypassTravelTime)
{
  EXPECT_EQ(crossing("time", 0, 1.), 3);
  EXPECT_EQ(crossing("time", 0, 3.), 1);
  EXPECT_THROW(crossing("time", 0, NAN), std::invalid_argument);
  EXPECT_THROW(crossing("time", 0, 0.), std::invalid_argument);
}
}  // namespace minco_planner::smac
