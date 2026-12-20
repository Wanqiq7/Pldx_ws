#include <gtest/gtest.h>
#include <rog_map_ros/rog_map_ros2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace rog_map {
namespace {
using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;
using Grid = nav_msgs::msg::OccupancyGrid;

TEST(RogMapVisualization, PublishesOneCoherentSnapshotAtInputTime)
{
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args",
    "-r",
    "/rog_map/field:=test_field",
    "-r",
    "/rog_map/occupied:=test_occupied",
    "-r",
    "/rog_map/layer_value:=test_grid"});
  auto node = std::make_shared<rclcpp::Node>("test_rog_map_visualization", options);
  node->declare_parameter("rog_map.decay.clear_time", 1.2);
  node->declare_parameter("rog_map.map_size", std::vector<double>{4.0, 4.0, 1.5});
  Config cfg;
  cfg.loadFromRosNode(node, "rog_map");
  cfg.ros_callback_en = true;
  cfg.odom_timeout = 2.0;
  cfg.visualization_en = true;
  cfg.visualization_rate = 0.25;  // First snapshot must arrive before the 4 s timer fires.
  cfg.odom_topic = "test_odom";
  cfg.cloud_topic = "test_cloud";
  ROGMapROS map(node, cfg);

  auto odom = node->create_publisher<nav_msgs::msg::Odometry>(cfg.odom_topic, 1);
  auto scans = node->create_publisher<Cloud>(cfg.cloud_topic, 1);
  auto qos = rclcpp::SensorDataQoS();
  Cloud::SharedPtr field, occupied;
  Grid::SharedPtr grid;
  auto fields = node->create_subscription<Cloud>("/rog_map/field", qos, [&](Cloud::SharedPtr msg) {
    field = msg;
  });
  auto obstacles = node->create_subscription<Cloud>("/rog_map/occupied", qos, [&](Cloud::SharedPtr msg) {
    occupied = msg;
  });
  auto grids = node->create_subscription<Grid>("/rog_map/layer_value", qos, [&](Grid::SharedPtr msg) {
    grid = msg;
  });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto wait = [&](auto predicate) {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!predicate() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_once(10ms);
    }
    return predicate();
  };
  ASSERT_TRUE(wait([&] {
    return odom->get_subscription_count() && scans->get_subscription_count() &&
           fields->get_publisher_count() && obstacles->get_publisher_count() &&
           grids->get_publisher_count();
  }));
  nav_msgs::msg::Odometry pose;
  pose.pose.pose.orientation.w = 1.0;
  pose.header.stamp = node->now() - rclcpp::Duration::from_seconds(0.2);
  odom->publish(pose);
  ASSERT_TRUE(wait([&] {
    return map.getRobotState().rcv;
  }));
  PointCloud points;
  points.push_back(pcl::PointXYZI(1.0f, 0.0f, 0.0f, 1.0f));
  Cloud scan;
  pcl::toROSMsg(points, scan);
  scan.header.stamp = pose.header.stamp;
  scans->publish(scan);
  ASSERT_TRUE(wait([&] {
    return field && occupied && grid;
  }));
  EXPECT_EQ(field->header.stamp, scan.header.stamp);
  EXPECT_EQ(occupied->header.stamp, scan.header.stamp);
  EXPECT_EQ(grid->header.stamp, scan.header.stamp);
  EXPECT_EQ(field->point_step, 4 * sizeof(float));
  ASSERT_EQ(field->width * field->height, grid->info.width * grid->info.height);
  sensor_msgs::PointCloud2ConstIterator<float> x(*field, "x"), y(*field, "y"), d(*field, "intensity");
  EXPECT_NEAR(*x, grid->info.origin.position.x + 0.5 * grid->info.resolution, 1e-5);
  EXPECT_NEAR(*y, grid->info.origin.position.y + 0.5 * grid->info.resolution, 1e-5);
  EXPECT_TRUE(std::isfinite(*d));
  rclcpp::shutdown();
}
}  // namespace
}  // namespace rog_map
