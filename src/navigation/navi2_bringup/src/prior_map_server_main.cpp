#include "minco_core/static_prior_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros_interfaces/srv/load_map.hpp"

#include <memory>
#include <mutex>
#include <string>

namespace navi2 {
namespace {

class PriorMapServerNode : public rclcpp::Node
{
public:
  explicit PriorMapServerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("prior_map_server", options)
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    topic_name_ = declare_parameter<std::string>("topic_name", "/map");
    track_unknown_space_ = declare_parameter<bool>("track_unknown_space", true);
    const auto yaml_filename = declare_parameter<std::string>("yaml_filename", "");

    const auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(topic_name_, map_qos);

    load_map_srv_ = create_service<ros_interfaces::srv::LoadMap>("map_server/load_map",
      std::bind(&PriorMapServerNode::handleLoadMap, this, std::placeholders::_1, std::placeholders::_2));

    if (!yaml_filename.empty()) {
      nav_msgs::msg::OccupancyGrid grid;
      if (loadAndPublish(yaml_filename, grid)) {
        RCLCPP_INFO(get_logger(),
          "[PriorMapServer] Published map '%s' (%ux%u @ %.3fm) on %s",
          yaml_filename.c_str(),
          grid.info.width,
          grid.info.height,
          grid.info.resolution,
          topic_name_.c_str());
      } else {
        RCLCPP_ERROR(
          get_logger(), "[PriorMapServer] Failed to load initial map YAML '%s'", yaml_filename.c_str());
      }
    } else {
      RCLCPP_INFO(get_logger(),
        "[PriorMapServer] Started without initial map; call map_server/load_map to load a YAML map.");
    }
  }

private:
  bool loadAndPublish(const std::string & yaml_path, nav_msgs::msg::OccupancyGrid & grid_out)
  {
    try {
      auto map =
        minco_planner::StaticPriorCostmap::loadFromYaml(yaml_path, 0.0, 0.0, 0.0, track_unknown_space_);
      grid_out = map->toRawOccupancyGrid(now(), frame_id_);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        static_map_ = std::move(map);
      }
      map_pub_->publish(grid_out);
      return true;
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(
        get_logger(), "[PriorMapServer] Failed to load map '%s': %s", yaml_path.c_str(), ex.what());
      return false;
    }
  }

  void handleLoadMap(const std::shared_ptr<ros_interfaces::srv::LoadMap::Request> request,
    std::shared_ptr<ros_interfaces::srv::LoadMap::Response> response)
  {
    if (!request || request->map_url.empty()) {
      response->result = ros_interfaces::srv::LoadMap::Response::RESULT_INVALID_MAP_METADATA;
      return;
    }
    nav_msgs::msg::OccupancyGrid grid;
    if (!loadAndPublish(request->map_url, grid)) {
      response->result = ros_interfaces::srv::LoadMap::Response::RESULT_MAP_DOES_NOT_EXIST;
      return;
    }
    response->map = std::move(grid);
    response->result = ros_interfaces::srv::LoadMap::Response::RESULT_SUCCESS;
  }

  std::string frame_id_{"map"};
  std::string topic_name_{"/map"};
  bool track_unknown_space_{true};
  std::mutex mutex_;
  std::shared_ptr<minco_planner::StaticPriorCostmap> static_map_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Service<ros_interfaces::srv::LoadMap>::SharedPtr load_map_srv_;
};

}  // namespace
}  // namespace navi2

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<navi2::PriorMapServerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
