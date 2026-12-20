#include "navi2/nav_executor_node.hpp"

#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<navi2::NavExecutorNode>();

  const auto configured = node->configure();
  if (configured.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    RCLCPP_FATAL(node->get_logger(), "[NavExecutor] Failed to configure; exiting.");
    rclcpp::shutdown();
    return 1;
  }

  if (node->autostartEnabled()) {
    const auto activated = node->activate();
    if (activated.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      RCLCPP_FATAL(node->get_logger(), "[NavExecutor] Failed to activate; exiting.");
      rclcpp::shutdown();
      return 1;
    }
  } else {
    RCLCPP_INFO(node->get_logger(),
      "[NavExecutor] Configured with autostart=false; waiting for lifecycle activation.");
  }

  // Two threads allow action/service/subscription callbacks to run concurrently
  // with the 100 Hz control timer callback group.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 2);
  executor.add_node(node->get_node_base_interface());
  executor.spin();

  if (rclcpp::ok()) {
    if (node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      node->deactivate();
    }
    if (node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      node->cleanup();
    }
  }

  rclcpp::shutdown();
  return 0;
}
