#include "navi2/nav_executor_node.hpp"

#include "lifecycle_msgs/msg/state.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "ros_interfaces/action/follow_waypoints.hpp"
#include "ros_interfaces/action/navigate_through_poses.hpp"
#include "ros_interfaces/action/navigate_to_pose.hpp"
#include "ros_interfaces/msg/speed_limit.hpp"
#include "ros_interfaces/srv/load_map.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <thread>

namespace navi2 {
namespace {

using namespace std::chrono_literals;

TEST(NavExecutorTest, DefaultPriorMatchesSurveyedGrid)
{
  const auto map = minco_planner::StaticPriorCostmap::loadFromYaml(DEFAULT_PRIOR_MAP, 0.2, 0.8, 6.0);
  ASSERT_NE(map, nullptr);
  EXPECT_EQ(map->sizeX(), 341u);
  EXPECT_EQ(map->sizeY(), 497u);
  EXPECT_DOUBLE_EQ(map->resolution(), 0.05);
  EXPECT_DOUBLE_EQ(map->originX(), -5.94);
  EXPECT_DOUBLE_EQ(map->originY(), -3.79);
}

TEST(NavExecutorTest, ConfiguresPublishesPriorMapAndServesNativeInterfaces)
{
  rclcpp::init(0, nullptr);
  const auto temp_dir = std::filesystem::temp_directory_path() / "test_nav_executor_map";
  std::filesystem::create_directories(temp_dir);
  const auto pgm_path = temp_dir / "map.pgm";
  const auto yaml_path = temp_dir / "map.yaml";
  const auto pgm2_path = temp_dir / "map2.pgm";
  const auto yaml2_path = temp_dir / "map2.yaml";
  {
    std::ofstream pgm(pgm_path);
    pgm << "P2\n10 10\n255\n";
    for (int i = 0; i < 100; ++i) {
      pgm << "254 ";
    }
    pgm << "\n";
  }
  {
    std::ofstream yaml(yaml_path);
    yaml << "image: map.pgm\n"
         << "resolution: 0.5\n"
         << "origin: [0.0, 0.0, 0.0]\n"
         << "negate: 0\n"
         << "occupied_thresh: 0.65\n"
         << "free_thresh: 0.25\n";
  }
  {
    std::ofstream pgm(pgm2_path);
    pgm << "P2\n12 12\n255\n";
    for (int i = 0; i < 144; ++i) {
      pgm << "254 ";
    }
    pgm << "\n";
  }
  {
    std::ofstream yaml(yaml2_path);
    yaml << "image: map2.pgm\n"
         << "resolution: 0.5\n"
         << "origin: [0.0, 0.0, 0.0]\n"
         << "negate: 0\n"
         << "occupied_thresh: 0.65\n"
         << "free_thresh: 0.25\n";
  }

  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      {"autostart", true},
      {"global_frame", "map"},
      {"odom_frame", "camera_init"},
      {"controller_frequency", 50.0},
      {"prior_map.yaml_filename", yaml_path.string()},
      {"prior_map.robot_radius", 0.2},
      {"prior_map.inflation_radius", 0.4},
      {"prior_map.cost_scaling_factor", 3.0},
      {"goal_checker.xy_goal_tolerance", 0.2},
      {"goal_checker.yaw_goal_tolerance", 0.5},
      {"planner.planner_mode", "PRIORMAP"},
      {"planner.rog_map.projection.prior_map.enable", true},
      {"planner.rog_map.projection.prior_map.yaml_path", yaml2_path.string()},
      {"planner.rog_map.map_size", std::vector<double>{2.0, 2.0, 2.0}},
      {"planner.rog_map.resolution", 0.5},
      {"planner.rog_map.inflation_resolution", 0.5},
      {"planner.rog_map.decay.clear_time", 1.0},
      {"planner.rog_map.ros_callback.enable", false},
      {"planner.performance.enable", false},
      {"planner.performance.print_enable", false},
      {"controller.performance.enable", false},
      {"controller.performance.print_enable", false},
    });
    auto executor_node = std::make_shared<NavExecutorNode>(options);
    ASSERT_EQ(executor_node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(executor_node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    const auto expectPrior = [&](const auto & path) {
      EXPECT_EQ(executor_node->get_parameter("prior_map.yaml_filename").as_string(), path.string());
      EXPECT_EQ(executor_node->get_parameter("planner.rog_map.projection.prior_map.yaml_path").as_string(),
        path.string());
    };
    expectPrior(yaml_path);

    auto client_node = std::make_shared<rclcpp::Node>("test_nav_executor_client");
    tf2_ros::TransformBroadcaster tf_broadcaster(client_node);
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = client_node->now();
    tf_msg.header.frame_id = "map";
    tf_msg.child_frame_id = "base_link";
    tf_msg.transform.translation.x = 2.0;
    tf_msg.transform.translation.y = 2.0;
    tf_msg.transform.rotation.w = 1.0;
    EXPECT_EQ(executor_node->get_parameter("robot_base_frame").as_string(), "base_link");
    auto odom_pub = client_node->create_publisher<nav_msgs::msg::Odometry>("/chassis/odom", 10);
    std::atomic<bool> aligned{false}, publish_odom{true}, publish_tf{true};
    auto state_timer = client_node->create_wall_timer(10ms, [&] {
      tf_msg.header.stamp = client_node->now();
      const double half_yaw = aligned ? 0. : .5;
      tf_msg.transform.rotation.z = std::sin(half_yaw);
      tf_msg.transform.rotation.w = std::cos(half_yaw);
      if (publish_tf) {
        tf_broadcaster.sendTransform(tf_msg);
      }
      if (publish_odom) {
        nav_msgs::msg::Odometry odom;
        odom.header = tf_msg.header;
        odom.header.frame_id = "camera_init";
        odom.child_frame_id = "base_link";
        odom.pose.pose.position.x = odom.pose.pose.position.y = 2.;
        odom.pose.pose.orientation = tf_msg.transform.rotation;
        odom_pub->publish(odom);
      }
    });

    std::atomic<uint32_t> latest_map_width{0u};
    auto map_sub = client_node->create_subscription<nav_msgs::msg::OccupancyGrid>("/map",
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [&](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        if (msg) {
          latest_map_width.store(msg->info.width);
        }
      });

    auto to_pose_client =
      rclcpp_action::create_client<ros_interfaces::action::NavigateToPose>(client_node, "navigate_to_pose");
    auto through_poses_client = rclcpp_action::create_client<ros_interfaces::action::NavigateThroughPoses>(
      client_node, "navigate_through_poses");
    auto follow_waypoints_client = rclcpp_action::create_client<ros_interfaces::action::FollowWaypoints>(
      client_node, "follow_waypoints");
    auto load_map_client = client_node->create_client<ros_interfaces::srv::LoadMap>("map_server/load_map");
    auto speed_limit_pub =
      client_node->create_publisher<ros_interfaces::msg::SpeedLimit>("/speed_limit", rclcpp::QoS(10));

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions{}, 2);
    exec.add_node(executor_node->get_node_base_interface());
    exec.add_node(client_node);
    std::thread spin_thread([&exec] {
      exec.spin();
    });

    const auto map_deadline = std::chrono::steady_clock::now() + 3s;
    while (latest_map_width.load() != 10u && std::chrono::steady_clock::now() < map_deadline) {
      std::this_thread::sleep_for(20ms);
    }
    EXPECT_EQ(latest_map_width.load(), 10u);

    ASSERT_TRUE(to_pose_client->wait_for_action_server(3s));
    ASSERT_TRUE(through_poses_client->wait_for_action_server(3s));
    ASSERT_TRUE(follow_waypoints_client->wait_for_action_server(3s));
    ASSERT_TRUE(load_map_client->wait_for_service(3s));

    // 1) Publish a SpeedLimit message and verify executor stays healthy.
    ros_interfaces::msg::SpeedLimit limit_msg;
    limit_msg.header.stamp = client_node->now();
    limit_msg.percentage = true;
    limit_msg.speed_limit = 50.0;
    speed_limit_pub->publish(limit_msg);

    // 2) NavigateToPose at robot's current pose succeeds with error_code=NONE.
    geometry_msgs::msg::PoseStamped at_robot;
    at_robot.header.frame_id = "map";
    at_robot.pose.position.x = 2.0;
    at_robot.pose.position.y = 2.0;
    at_robot.pose.orientation.w = 1.0;

    {
      ros_interfaces::action::NavigateToPose::Goal goal;
      goal.pose = at_robot;
      auto goal_future = to_pose_client->async_send_goal(goal);
      ASSERT_EQ(goal_future.wait_for(3s), std::future_status::ready);
      auto goal_handle = goal_future.get();
      ASSERT_NE(goal_handle, nullptr);

      auto result_future = to_pose_client->async_get_result(goal_handle);
      // Position alone cannot finish a turn. Neither a stale odometry
      // sample nor a stale aligned TF can confirm arrival.
      EXPECT_EQ(result_future.wait_for(200ms), std::future_status::timeout);
      publish_odom = false;
      EXPECT_EQ(result_future.wait_for(500ms), std::future_status::timeout);
      aligned = true;
      EXPECT_EQ(result_future.wait_for(150ms), std::future_status::timeout);
      publish_tf = false;
      EXPECT_EQ(result_future.wait_for(300ms), std::future_status::timeout);
      publish_odom = true;
      EXPECT_EQ(result_future.wait_for(150ms), std::future_status::timeout);
      publish_tf = true;
      ASSERT_EQ(result_future.wait_for(3s), std::future_status::ready);
      const auto wrapped = result_future.get();
      EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
      EXPECT_EQ(wrapped.result->error_code, ros_interfaces::action::NavigateToPose::Result::NONE);
    }

    // 3) NavigateThroughPoses at robot's current pose succeeds.
    {
      ros_interfaces::action::NavigateThroughPoses::Goal goal;
      goal.poses = {at_robot, at_robot};
      auto goal_future = through_poses_client->async_send_goal(goal);
      ASSERT_EQ(goal_future.wait_for(3s), std::future_status::ready);
      auto goal_handle = goal_future.get();
      ASSERT_NE(goal_handle, nullptr);

      auto result_future = through_poses_client->async_get_result(goal_handle);
      ASSERT_EQ(result_future.wait_for(3s), std::future_status::ready);
      const auto wrapped = result_future.get();
      EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
      EXPECT_EQ(wrapped.result->error_code, ros_interfaces::action::NavigateThroughPoses::Result::NONE);
    }

    // 4) FollowWaypoints at robot's current pose succeeds with no missed waypoints.
    {
      ros_interfaces::action::FollowWaypoints::Goal goal;
      goal.poses = {at_robot};
      auto goal_future = follow_waypoints_client->async_send_goal(goal);
      ASSERT_EQ(goal_future.wait_for(3s), std::future_status::ready);
      auto goal_handle = goal_future.get();
      ASSERT_NE(goal_handle, nullptr);

      auto result_future = follow_waypoints_client->async_get_result(goal_handle);
      ASSERT_EQ(result_future.wait_for(3s), std::future_status::ready);
      const auto wrapped = result_future.get();
      EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
      EXPECT_TRUE(wrapped.result->missed_waypoints.empty());
      EXPECT_EQ(wrapped.result->error_code, ros_interfaces::action::FollowWaypoints::Result::NONE);
    }

    // 5) LoadMap service rejects empty path and dynamically reloads a valid map.
    {
      auto bad_req = std::make_shared<ros_interfaces::srv::LoadMap::Request>();
      auto bad_future = load_map_client->async_send_request(bad_req);
      ASSERT_EQ(bad_future.wait_for(3s), std::future_status::ready);
      EXPECT_EQ(
        bad_future.get()->result, ros_interfaces::srv::LoadMap::Response::RESULT_INVALID_MAP_METADATA);

      ros_interfaces::action::NavigateToPose::Goal moving;
      moving.pose = at_robot;
      moving.pose.pose.position.x = 4.0;
      auto pending = to_pose_client->async_send_goal(moving);
      ASSERT_EQ(pending.wait_for(3s), std::future_status::ready);
      const auto handle = pending.get();
      ASSERT_NE(handle, nullptr);
      auto completion = to_pose_client->async_get_result(handle);

      const auto broken = temp_dir / "invalid.yaml";
      std::ofstream(broken) << "image: map.pgm\nresolution: 0.5\norigin: [0,0,0]\n"
                            << "negate: 0\noccupied_thresh: 0.1\nfree_thresh: 0.5\n";
      bad_req->map_url = broken.string();
      auto invalid = load_map_client->async_send_request(bad_req);
      ASSERT_EQ(invalid.wait_for(3s), std::future_status::ready);
      EXPECT_NE(invalid.get()->result, ros_interfaces::srv::LoadMap::Response::RESULT_SUCCESS);
      expectPrior(yaml_path);
      EXPECT_EQ(completion.wait_for(20ms), std::future_status::timeout);

      auto ok_req = std::make_shared<ros_interfaces::srv::LoadMap::Request>();
      ok_req->map_url = yaml2_path.string();
      auto ok_future = load_map_client->async_send_request(ok_req);
      ASSERT_EQ(ok_future.wait_for(3s), std::future_status::ready);
      const auto ok_resp = ok_future.get();
      EXPECT_EQ(ok_resp->result, ros_interfaces::srv::LoadMap::Response::RESULT_SUCCESS);
      EXPECT_EQ(ok_resp->map.info.width, 12u);
      EXPECT_EQ(ok_resp->map.info.height, 12u);
      expectPrior(yaml2_path);
      if (completion.wait_for(1s) == std::future_status::ready) {
        auto result = completion.get();
        EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
        EXPECT_EQ(result.result->error_code, ros_interfaces::action::NavigateToPose::Result::PREEMPTED);
      } else {
        ADD_FAILURE() << "Old navigation task survived a map change";
      }
    }

    exec.cancel();
    spin_thread.join();
    ASSERT_EQ(executor_node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(executor_node->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  }

  std::filesystem::remove_all(temp_dir);
  rclcpp::shutdown();
}

}  // namespace
}  // namespace navi2
