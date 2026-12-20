#include "minco_core/header.hpp"
#include "minco_core/planning_deadline.hpp"
#include "rog_map/query_adapter.hpp"

#include <gtest/gtest.h>

namespace minco_planner {
namespace {

class ReferenceClearance : public testing::Test
{
protected:
  TrajectorySafetyChecker checker;
  std::shared_ptr<rog_map::QueryAdapter> query = std::make_shared<rog_map::QueryAdapter>();

  void SetUp() override
  {
    auto field = std::make_shared<rog_map::DynamicLayer>();
    auto snap = std::make_shared<rog_map::MapSnapshot>();
    snap->width = snap->height = 41;
    snap->resolution = .05;
    snap->origin_x = snap->origin_y = -1.025;
    snap->interpolation = rog_map::InterpolationMode::QUADRATIC;
    snap->values.assign(41 * 41, 0);
    std::vector<uint8_t> mask(41 * 41, 1);
    mask[20 * 41 + 20] = 0;
    snap->values[20 * 41 + 20] = cost_values::LETHAL_OBSTACLE;
    field->update(41, 41, .05, {-1.025, -1.025}, mask, 0., 3., -1., true, snap->interpolation);
    snap->distances = field->distances();
    snap->field_stale = false;
    query->update(snap, field);
    checker.configure(.321, .05, rclcpp::get_logger("ReferenceClearance"));
    checker.setQuery(query);
  }

  static traj_opt::Trajectory straight(double y)
  {
    Eigen::MatrixXd c = Eigen::MatrixXd::Zero(3, 6);
    c(0, 5) = -.375;
    c(0, 4) = 3.;
    c(1, 5) = y;
    traj_opt::Trajectory result;
    result.emplace_back(.25, c);
    return result;
  }
};

TEST_F(ReferenceClearance, CollisionBetweenSafeSamplesInvalidatesTheWholeSegment)
{
  const auto path = straight(.317);
  ASSERT_TRUE(checker.checkPoint(path.getPos(.10)));
  ASSERT_FALSE(checker.checkPoint(path.getPos(.125)));
  ASSERT_TRUE(checker.checkPoint(path.getPos(.15)));
  EXPECT_FALSE(checker.checkTrajectory(path));
  EXPECT_TRUE(checker.checkTrajectory(path, .16));
  EXPECT_TRUE(checker.checkTrajectory(straight(.322)));
}

TEST_F(ReferenceClearance, ChecksShortCurvedPiecesEvenWhenBothEndsAndMidpointAreClear)
{
  // y = .317 + 100 (t - .01)^2. No collision at 0, .025 or .05.
  Eigen::MatrixXd c = Eigen::MatrixXd::Zero(3, 6);
  c(1, 5) = .327;
  c(1, 4) = -2.;
  c(1, 3) = 100.;
  traj_opt::Trajectory path;
  path.emplace_back(.05, c);
  EXPECT_FALSE(checker.checkTrajectory(path));
}

TEST_F(ReferenceClearance, ChecksMpcCubicThroughTheNominalLastInterval)
{
  // Actual endpoint is at .334. MPC can still evaluate P/V/A/J to .05, reaching .31.
  Eigen::MatrixXd c = Eigen::MatrixXd::Zero(3, 6);
  c(1, 5) = .35;
  c(1, 4) = -.8;
  traj_opt::Trajectory path;
  path.emplace_back(.02, c);
  ASSERT_TRUE(checker.checkPoint(path.getPos(.02)));
  EXPECT_FALSE(checker.checkTrajectory(path));
}

TEST_F(ReferenceClearance, GridDistanceCannotHideBlockedEndpointAcrossCellBoundary)
{
  auto grid = std::make_shared<StaticPriorCostmap>(4, 4, .5, 0., 0.);
  checker.setQuery(grid);
  Eigen::MatrixXd c = Eigen::MatrixXd::Zero(3, 6);
  c(0, 5) = .475;
  c(0, 4) = .6;
  c(1, 5) = .25;
  traj_opt::Trajectory path;
  path.emplace_back(.05, c);
  ASSERT_TRUE(checker.checkTrajectory(path));
  grid->setCost(1, 0, cost_values::LETHAL_OBSTACLE);
  EXPECT_FALSE(checker.checkTrajectory(path));
}

TEST_F(ReferenceClearance, MpcRotatesVerticalVelocityBeforeProjectingToXY)
{
  auto tf = std::make_shared<tf2_ros::Buffer>(std::make_shared<rclcpp::Clock>());
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "field";
  transform.child_frame_id = "map";
  transform.transform.rotation.x = std::sin(.25);
  transform.transform.rotation.w = std::cos(.25);
  ASSERT_TRUE(tf->setTransform(transform, "test", true));
  checker.setQuery(std::make_shared<FrameAwareRogQuery>(
    query, tf, "map", "field", rclcpp::get_logger("ReferenceClearance")));
  Eigen::MatrixXd c = Eigen::MatrixXd::Zero(3, 6);
  c(1, 5) = .4;
  c(2, 4) = 2.;
  traj_opt::Trajectory path;
  path.emplace_back(.01, c);
  ASSERT_TRUE(checker.checkPoint({0., .4, 0.}));
  EXPECT_FALSE(checker.checkTrajectory(path));

  // A seventh-degree piece can finish clear in 3D but the controller holds
  // the last transmitted position at z=0 after the cubic interval.
  Eigen::MatrixXd end = Eigen::MatrixXd::Zero(3, 8);
  end(1, 7) = .4;
  end(1, 0) = -.05 / std::pow(.05, 7);
  end(2, 0) = -.2 / std::pow(.05, 7);
  traj_opt::Trajectory finalSample;
  finalSample.emplace_back(.05, end);
  ASSERT_TRUE(checker.checkPoint(finalSample.getPos(.05)));
  EXPECT_FALSE(checker.checkPoint({0., .35, 0.}));
  EXPECT_FALSE(checker.checkTrajectory(finalSample));
}

TEST_F(ReferenceClearance, MissingEvidenceAndExpiredBudgetNeverApproveAReference)
{
  const auto path = straight(.40);
  EXPECT_FALSE(checker.checkTrajectory(traj_opt::Trajectory{}));
  EXPECT_FALSE(checker.checkTrajectory(path, NAN));
  EXPECT_FALSE(checker.checkTrajectory(straight(1.03)));
  {
    PlanningDeadline expired(0., [] {
      return false;
    });
    EXPECT_THROW(checker.checkTrajectory(path), PlanningInterrupted);
  }
  query->update(nullptr, nullptr);
  EXPECT_FALSE(checker.checkTrajectory(path));
}

}  // namespace
}  // namespace minco_planner
