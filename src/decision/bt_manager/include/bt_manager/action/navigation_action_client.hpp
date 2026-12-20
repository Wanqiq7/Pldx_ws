#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ros_interfaces/action/navigate_to_pose.hpp>

namespace Sentry_BT {

// Navigation-only ROS adapter. The node's existing executor services this client;
// callbacks never access a BT leaf or its blackboard.
class NavigationActionClient
{
public:
  using Action = ros_interfaces::action::NavigateToPose;
  using Client = rclcpp_action::Client<Action>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;

  struct Request
  {
    std::mutex mutex;
    bool responded{false};
    bool accepted{false};
    bool cancel_requested{false};
    std::optional<rclcpp_action::ResultCode> result;
    std::weak_ptr<GoalHandle> handle;
  };

  struct Status
  {
    bool responded;
    bool accepted;
    std::optional<rclcpp_action::ResultCode> result;
  };

  NavigationActionClient(const rclcpp::Node::SharedPtr & node, const std::string & action_name)
  : group_(node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)),
    client_(rclcpp_action::create_client<Action>(node, action_name, group_))
  {
  }

  bool ready() const { return client_->action_server_is_ready(); }

  std::shared_ptr<Request> send(const Action::Goal & goal)
  {
    auto request = std::make_shared<Request>();
    const std::weak_ptr<Client> client = client_;
    Client::SendGoalOptions options;
    options.goal_response_callback = [request, client](GoalHandle::SharedPtr handle) {
      bool cancel;
      {
        const std::lock_guard<std::mutex> lock(request->mutex);
        request->responded = true;
        request->accepted = static_cast<bool>(handle);
        request->handle = handle;
        cancel = request->cancel_requested;
      }
      // The request may have been halted, replaced or timed out before acceptance.
      // It must still cancel its own UUID, even after the leaf has been destroyed.
      if (cancel && handle) {
        if (const auto live_client = client.lock()) {
          cancelGoal(live_client, handle);
        }
      }
    };
    options.result_callback = [request](const GoalHandle::WrappedResult & result) {
      const std::lock_guard<std::mutex> lock(request->mutex);
      request->result = result.code;
      request->handle.reset();
    };
    client_->async_send_goal(goal, options);
    return request;
  }

  Status status(const std::shared_ptr<Request> & request) const
  {
    const std::lock_guard<std::mutex> lock(request->mutex);
    return {request->responded, request->accepted, request->result};
  }

  void cancel(const std::shared_ptr<Request> & request) const
  {
    if (!request) {
      return;
    }
    GoalHandle::SharedPtr handle;
    {
      const std::lock_guard<std::mutex> lock(request->mutex);
      request->cancel_requested = true;
      if (!request->result) {
        handle = request->handle.lock();
      }
    }
    if (handle) {
      cancelGoal(client_, handle);
    }
  }

private:
  static void cancelGoal(const Client::SharedPtr & client, const GoalHandle::SharedPtr & handle)
  {
    try {
      client->async_cancel_goal(handle, [](const Client::CancelResponse::SharedPtr response) {
        if (response->return_code != Client::CancelResponse::ERROR_NONE) {
          RCLCPP_WARN(rclcpp::get_logger("navigation_action_client"),
            "Navigation cancellation was not accepted (code %d)",
            response->return_code);
        }
      });
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // A result can win the race with halt or replacement.
    } catch (const std::exception & error) {
      RCLCPP_WARN(rclcpp::get_logger("navigation_action_client"),
        "Could not request navigation cancellation: %s",
        error.what());
    }
  }

  rclcpp::CallbackGroup::SharedPtr group_;
  Client::SharedPtr client_;
};

}  // namespace Sentry_BT
