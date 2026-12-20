#include "minco_core/components/velocity_field.hpp"

#include <gtest/gtest.h>
#include <rog_map/query_adapter.hpp>

#include <cmath>

namespace minco_planner {
namespace {

TEST(VelocityField, AnalyticGradientsAndFrozenQuery)
{
  const VelocityTarget moving{{0., 0.}, {0.65, 0.}};
  const VelocityTarget still{{0., 0.}, {0., 0.}};
  const VelocityField field({moving});
  const VelocityField still_field({still});
  constexpr double step = 1e-7;
  for (const Eigen::Vector2d point : {Eigen::Vector2d(.3, .15), {0., .15}, {.975, 0.}, {-.5, 0.}}) {
    const auto sample = field.sampleVelocityDelta(point);
    for (int axis = 0; axis < 2; ++axis) {
      const Eigen::Vector2d offset = step * Eigen::Vector2d::Unit(axis);
      const double difference = (field.sampleVelocityDelta(point + offset).delta -
                                  field.sampleVelocityDelta(point - offset).delta) /
                                (2. * step);
      EXPECT_NEAR(sample.gradient[axis], difference, 1e-6);
    }
  }
  EXPECT_GT(field.sampleVelocityDelta({.6, 0.}).delta, .2);
  EXPECT_GT(field.sampleVelocityDelta({1.1, 0.}).delta, 0.);
  EXPECT_DOUBLE_EQ(field.sampleVelocityDelta({1.475, 0.}).delta, 0.);
  EXPECT_DOUBLE_EQ(field.sampleVelocityDelta({-.6, 0.}).delta, 0.);
  EXPECT_DOUBLE_EQ(still_field.sampleVelocityDelta({.3, .15}).delta, 0.);

  auto snapshot = std::make_shared<rog_map::MapSnapshot>();
  snapshot->width = snapshot->height = 8;
  snapshot->resolution = .5;
  snapshot->origin_x = snapshot->origin_y = -2.;
  snapshot->values.assign(64, 0);
  snapshot->distances.resize(64);
  snapshot->field_stale = false;
  snapshot->snapshot_sequence = 4;
  for (int y = 0; y < 8; ++y) {
    for (int x = 0; x < 8; ++x) {
      snapshot->distances[y * 8 + x] = .3 + .1 * (y - 3.5) * snapshot->resolution;
    }
  }
  auto raw = std::make_shared<rog_map::QueryAdapter>();
  raw->update(snapshot, nullptr);
  auto tf = std::make_shared<tf2_ros::Buffer>(std::make_shared<rclcpp::Clock>());
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "field";
  transform.child_frame_id = "planning";
  transform.transform.rotation.x = std::sin(.25);
  transform.transform.rotation.w = std::cos(.25);
  transform.transform.translation.x = .2;
  ASSERT_TRUE(tf->setTransform(transform, "test", true));
  const auto framed = std::make_shared<FrameAwareRogQuery>(
    raw, tf, "planning", "field", rclcpp::get_logger("VelocityFieldTest"));
  const auto frozen = PlanningQuery::capture(framed);
  ASSERT_TRUE(frozen.query);
  raw->update(nullptr, nullptr);

  const VelocityMapQuery query(frozen, field);
  const VelocityMapQuery still_query(frozen, still_field);
  const VelocityMapQuery passthrough(frozen, VelocityField({}));
  const auto query_point = [&](const Eigen::Vector3d & point) -> Eigen::Vector3d {
    return frozen.toField.inverse() * point;
  };
  // Sample both SDFs in the smooth minimum transition.
  const Eigen::Vector3d point = query_point({.65, .15, 0.});
  const auto result = query.query(point);
  ASSERT_TRUE(result.ok);
  for (int axis = 0; axis < 3; ++axis) {
    const Eigen::Vector3d offset = step * Eigen::Vector3d::Unit(axis);
    const double difference =
      (query.query(point + offset).distance - query.query(point - offset).distance) / (2. * step);
    EXPECT_NEAR(result.gradient[axis], difference, 1e-7);
  }
  EXPECT_LT(query.query(query_point({.6, 0., 0.})).distance,
    still_query.query(query_point({.6, 0., 0.})).distance - .2);
  EXPECT_DOUBLE_EQ(query.query(query_point({-.6, 0., 0.})).distance,
    still_query.query(query_point({-.6, 0., 0.})).distance);
  EXPECT_NEAR(still_query.query(query_point({0., 0., 0.})).distance, -.35, 1e-12);
  const auto base = frozen.query->query(point);
  const auto unchanged = passthrough.query(point);
  EXPECT_EQ(unchanged.status, base.status);
  EXPECT_EQ(unchanged.snapshot_sequence, base.snapshot_sequence);
  EXPECT_EQ(unchanged.distance, base.distance);
  EXPECT_EQ(unchanged.gradient, base.gradient);
  EXPECT_EQ(query.isFree(3, 4), frozen.query->isFree(3, 4));
  EXPECT_EQ(query.value(3, 4), frozen.query->value(3, 4));

  std::vector<float> grid;
  query.sampleVelocityDeltaGrid(*snapshot, grid);
  ASSERT_EQ(grid.size(), snapshot->values.size());
  EXPECT_FLOAT_EQ(grid[4 * 8 + 4], field.sampleVelocityDelta({.25, .25}).delta);
}

}  // namespace
}  // namespace minco_planner
