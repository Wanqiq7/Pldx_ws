#include <atomic>
#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "bt_manager/action/nav_action.hpp"
#include <behaviortree_cpp/bt_factory.h>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace {
using namespace std::chrono_literals;
using Sentry_BT::Point2D;
using NavigateToPose = ros_interfaces::action::NavigateToPose;
using GoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;
using RetryState = Sentry_BT::NavigateToPoseAction::NavigationRetryState;
constexpr const char * kRetryKey = "navigation_abort_retry";

class NavActionTest : public testing::TestWithParam<rclcpp_action::ResultCode>
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("test_nav_action");
    server_node_ = std::make_shared<rclcpp::Node>("test_nav_action_server");
    server_ = createServer("navigate_to_pose");
    // Complete cancellation after rclcpp_action has entered CANCELING, not
    // inside the cancel request callback before the state transition occurs.
    cancel_timer_ = server_node_->create_wall_timer(5ms, [this]() {
      const std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & handle : handles_) {
        if (handle->is_canceling()) {
          handle->canceled(std::make_shared<NavigateToPose::Result>());
        }
      }
    });
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(server_node_);
    executor_->add_node(node_);
    spinner_ = std::thread([this]() {
      executor_->spin();
    });

    board_ = BT::Blackboard::create();
    board_->set("node", node_);
    board_->set("current_mode", Sentry_BT::NavMode::MANUAL);
    board_->set("bt_loop_duration", 10ms);
    board_->set("wait_for_service_timeout", 2000ms);
    board_->set("server_timeout", 1000ms);
    board_->set("cancel_timeout", 1000ms);
    board_->set("nav_goal", Point2D(1.0, 2.0));
    factory_.registerBuilder<Sentry_BT::NavigateToPoseAction>(
      "NavigateToPoseAction", [](const std::string & name, const BT::NodeConfiguration & config) {
        return std::make_unique<Sentry_BT::NavigateToPoseAction>(name, "navigate_to_pose", config);
      });
  }

  rclcpp_action::Server<NavigateToPose>::SharedPtr createServer(const std::string & action_name)
  {
    return rclcpp_action::create_server<NavigateToPose>(
      server_node_,
      action_name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal> goal) {
        {
          const std::lock_guard<std::mutex> lock(mutex_);
          goals_.emplace_back(goal->pose.pose.position.x, goal->pose.pose.position.y);
          received_goals_.push_back(*goal);
        }
        while (hold_response_) {
          std::this_thread::sleep_for(1ms);
        }
        return reject_goals_ ? rclcpp_action::GoalResponse::REJECT
                             : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<GoalHandle>) {
        return reject_cancel_ ? rclcpp_action::CancelResponse::REJECT
                              : rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> handle) {
        const std::lock_guard<std::mutex> lock(mutex_);
        handles_.push_back(handle);
      });
  }

  void TearDown() override
  {
    hold_response_ = false;
    for (auto & tree : trees_) {
      tree->haltTree();
    }
    trees_.clear();
    executor_->cancel();
    if (spinner_.joinable()) {
      spinner_.join();
    }
    executor_.reset();
    cancel_timer_.reset();
    server_.reset();
    server_node_.reset();
    board_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  void addTree(const std::string & attributes = "")
  {
    const auto xml = "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Test\">"
                     "<NavigateToPoseAction " +
                     attributes + "/></BehaviorTree></root>";
    trees_.push_back(std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, board_)));
  }

  bool waitUntil(
    const std::function<bool()> & condition, size_t tree = 0, std::chrono::milliseconds timeout = 3s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      last_status_ = trees_.at(tree)->tickExactlyOnce();
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  bool waitForGoal(size_t count, size_t tree = 0)
  {
    return waitUntil(
      [this, count]() {
        const std::lock_guard<std::mutex> lock(mutex_);
        return goals_.size() == count && handles_.size() == count;
      },
      tree);
  }

  bool waitWithoutTick(const std::function<bool()> & condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < deadline) {
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  bool goalFinished(size_t index)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    return index < handles_.size() && !handles_[index]->is_active();
  }

  void completeGoal(size_t index, rclcpp_action::ResultCode result)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    ASSERT_LT(index, handles_.size());
    const auto message = std::make_shared<NavigateToPose::Result>();
    if (result == rclcpp_action::ResultCode::SUCCEEDED) {
      handles_[index]->succeed(message);
    } else {
      ASSERT_EQ(result, rclcpp_action::ResultCode::ABORTED);
      handles_[index]->abort(message);
    }
  }

  bool waitForStatus(BT::NodeStatus wanted, size_t tree = 0)
  {
    return waitUntil(
      [this, wanted]() {
        return last_status_ == wanted;
      },
      tree);
  }

  size_t goalCount()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    return goals_.size();
  }

  void assertNoGoalFor(std::chrono::milliseconds duration, size_t tree = 0)
  {
    const auto count = goalCount();
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      EXPECT_EQ(trees_.at(tree)->tickExactlyOnce(), BT::NodeStatus::FAILURE);
      ASSERT_EQ(goalCount(), count);
      std::this_thread::sleep_for(5ms);
    }
  }

  RetryState retryState()
  {
    RetryState state;
    EXPECT_TRUE(board_->get(kRetryKey, state));
    return state;
  }

  void expireRetry()
  {
    auto state = retryState();
    // Skip wall-clock waiting only; keep the goal and abort history intact.
    state.retry_not_before = node_->now() - rclcpp::Duration::from_seconds(1.0);
    board_->set(kRetryKey, state);
  }

  rclcpp::Node::SharedPtr node_, server_node_;
  rclcpp_action::Server<NavigateToPose>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr cancel_timer_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spinner_;
  BT::Blackboard::Ptr board_;
  BT::BehaviorTreeFactory factory_;
  std::vector<std::unique_ptr<BT::Tree>> trees_;
  BT::NodeStatus last_status_{BT::NodeStatus::IDLE};
  std::mutex mutex_;
  std::atomic_bool hold_response_{false}, reject_goals_{false}, reject_cancel_{false};
  std::vector<NavigateToPose::Goal> received_goals_;
  std::vector<Point2D> goals_;
  std::vector<std::shared_ptr<GoalHandle>> handles_;
};

TEST_F(NavActionTest, BackoffIsSharedAcrossActionInstances)
{
  addTree("name=\"first\" abort_backoff_initial_sec=\"0.3\"");
  addTree("name=\"second\" abort_backoff_initial_sec=\"0.3\"");
  ASSERT_TRUE(waitForGoal(1));
  completeGoal(0, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
  trees_[0]->haltTree();
  assertNoGoalFor(100ms, 1);
  ASSERT_EQ(goalCount(), 1U);
  ASSERT_TRUE(waitForGoal(2, 1));
  completeGoal(1, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE, 1));
  EXPECT_EQ(retryState().consecutive_aborts, 2U);
  EXPECT_NEAR((retryState().retry_not_before - node_->now()).seconds(), 0.6, 0.1);
}

TEST_F(NavActionTest, MissingServerDoesNotBlockTreeConstructionOrTick)
{
  board_->set("wait_for_service_timeout", 150ms);
  const auto start = std::chrono::steady_clock::now();
  ASSERT_NO_THROW(addTree("server_name=\"unavailable_navigation\""));
  EXPECT_EQ(trees_[0]->tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 100ms);
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
  EXPECT_FALSE(board_->getEntry(kRetryKey));
  EXPECT_EQ(goalCount(), 0U);
}

TEST_F(NavActionTest, WaitingForServerUsesLatestBlackboardGoal)
{
  addTree("server_name=\"late_navigation\"");
  ASSERT_EQ(trees_[0]->tickExactlyOnce(), BT::NodeStatus::RUNNING);
  board_->set("nav_goal", Point2D(9.0, 10.0));
  server_ = createServer("late_navigation");
  ASSERT_TRUE(waitForGoal(1));
  const std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_DOUBLE_EQ(goals_[0].x, 9.0);
  EXPECT_DOUBLE_EQ(goals_[0].y, 10.0);
}

TEST_F(NavActionTest, HaltBeforeAcceptanceCancelsAfterLeafDestruction)
{
  hold_response_ = true;
  addTree();
  ASSERT_TRUE(waitUntil([this]() {
    return goalCount() == 1;
  }));
  const auto start = std::chrono::steady_clock::now();
  trees_[0]->haltTree();
  trees_.clear();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 100ms);
  hold_response_ = false;
  ASSERT_TRUE(waitWithoutTick([this]() {
    return goalFinished(0);
  }));
  EXPECT_EQ(goalCount(), 1U);
  EXPECT_FALSE(board_->getEntry(kRetryKey));
}

TEST_F(NavActionTest, AcceptanceTimeoutCancelsLateGoalWithoutAbortBackoff)
{
  hold_response_ = true;
  addTree("server_timeout=\"50\"");
  ASSERT_TRUE(waitUntil([this]() {
    return goalCount() == 1;
  }));
  const auto start = std::chrono::steady_clock::now();
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
  EXPECT_LT(std::chrono::steady_clock::now() - start, 300ms);
  EXPECT_FALSE(board_->getEntry(kRetryKey));
  hold_response_ = false;
  ASSERT_TRUE(waitWithoutTick([this]() {
    return goalFinished(0);
  }));
  EXPECT_EQ(goalCount(), 1U);
}

TEST_F(NavActionTest, RejectionDoesNotStartAbortBackoff)
{
  reject_goals_ = true;
  addTree();
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
  EXPECT_EQ(goalCount(), 1U);
  EXPECT_FALSE(board_->getEntry(kRetryKey));
  reject_goals_ = false;
  // A rejected request has no server goal handle; the next accepted request does.
  ASSERT_TRUE(waitUntil([this]() {
    const std::lock_guard<std::mutex> lock(mutex_);
    return goals_.size() == 2 && handles_.size() == 1;
  }));
  completeGoal(0, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::SUCCESS));
}

TEST_F(NavActionTest, ServerCanceledResultClearsPreviousAbortHistory)
{
  addTree();
  ASSERT_TRUE(waitForGoal(1));
  completeGoal(0, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
  expireRetry();
  ASSERT_TRUE(waitForGoal(2));
  const auto operator_client = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
  ASSERT_TRUE(operator_client->wait_for_action_server(2s));
  operator_client->async_cancel_all_goals();
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
  EXPECT_TRUE(goalFinished(1));
  EXPECT_FALSE(board_->getEntry(kRetryKey));
}

TEST_F(NavActionTest, ReplacedGoalFeedbackAndAbortCannotFinishCurrentGoal)
{
  reject_cancel_ = true;  // Keep the old goal alive to deliver a deliberately late result.
  addTree();
  ASSERT_TRUE(waitForGoal(1));
  board_->set("nav_goal", Point2D(3.0, 4.0));
  ASSERT_TRUE(waitForGoal(2));
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    handles_[0]->publish_feedback(std::make_shared<NavigateToPose::Feedback>());
  }
  completeGoal(0, rclcpp_action::ResultCode::ABORTED);
  const auto deadline = std::chrono::steady_clock::now() + 100ms;
  while (std::chrono::steady_clock::now() < deadline) {
    EXPECT_EQ(trees_[0]->tickExactlyOnce(), BT::NodeStatus::RUNNING);
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_FALSE(board_->getEntry(kRetryKey));
  completeGoal(1, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::SUCCESS));
}

TEST_F(NavActionTest, InputPortRetainsMapPoseContractAndIgnoresSubcentimeterChanges)
{
  board_->unset("nav_goal");
  board_->set("target", Point2D(5.0, 6.0));
  addTree("nav_goal=\"{target}\"");
  ASSERT_TRUE(waitForGoal(1));
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    EXPECT_DOUBLE_EQ(goals_[0].x, 5.0);
    EXPECT_DOUBLE_EQ(goals_[0].y, 6.0);
    EXPECT_EQ(received_goals_[0].pose.header.frame_id, "map");
    EXPECT_DOUBLE_EQ(received_goals_[0].pose.pose.orientation.w, 1.0);
  }
  board_->set("target", Point2D(5.005, 6.0));
  const auto deadline = std::chrono::steady_clock::now() + 100ms;
  while (std::chrono::steady_clock::now() < deadline) {
    EXPECT_EQ(trees_[0]->tickExactlyOnce(), BT::NodeStatus::RUNNING);
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_EQ(goalCount(), 1U);
}

TEST_F(NavActionTest, PatrolTimeoutAdvancesExistingTacticalBranchAfterThirtySeconds)
{
  board_->set("current_mode", Sentry_BT::NavMode::PATROL);
  board_->set("tactical_mode", Sentry_BT::TacticalMode::DEFENSIVE);
  board_->set("patrol_branch", 1);
  board_->set("patrol_index", 1);
  addTree();
  ASSERT_TRUE(waitForGoal(1));
  const auto start = std::chrono::steady_clock::now();
  ASSERT_TRUE(waitUntil(
    [this]() {
      return goalCount() == 2;
    },
    0,
    32s));
  EXPECT_GE(std::chrono::steady_clock::now() - start, 29s);
  EXPECT_EQ(board_->get<int>("patrol_index"), 2);
  EXPECT_EQ(board_->get<Sentry_BT::NavMode>("current_mode"), Sentry_BT::NavMode::PATROL);
  const auto expected = Sentry_BT::normal_patrol_branches.at(1).at(1).position;
  const std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_DOUBLE_EQ(goals_[1].x, expected.x);
  EXPECT_DOUBLE_EQ(goals_[1].y, expected.y);
}

TEST_F(NavActionTest, DefaultExponentialBackoffIsCapped)
{
  addTree();
  const std::vector<double> delays{2.0, 4.0, 8.0, 16.0, 16.0};
  for (size_t i = 0; i < delays.size(); ++i) {
    ASSERT_TRUE(waitForGoal(i + 1));
    completeGoal(i, rclcpp_action::ResultCode::ABORTED);
    ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
    const auto state = retryState();
    EXPECT_EQ(state.consecutive_aborts, i + 1);
    EXPECT_NEAR((state.retry_not_before - node_->now()).seconds(), delays[i], 0.1);
    assertNoGoalFor(20ms);
    expireRetry();
  }
  EXPECT_EQ(goalCount(), delays.size());
}

TEST_F(NavActionTest, RealTimeBackoffSuppressesGoalsUntilDeadline)
{
  addTree("abort_backoff_initial_sec=\"0.3\" abort_backoff_max_sec=\"1.0\"");
  ASSERT_TRUE(waitForGoal(1));
  completeGoal(0, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
  const auto deadline = retryState().retry_not_before;
  assertNoGoalFor(100ms);
  ASSERT_EQ(goalCount(), 1U);
  ASSERT_TRUE(waitForGoal(2));
  EXPECT_GE(node_->now(), deadline);
}

TEST_F(NavActionTest, ChangedGoalSendsImmediatelyAndResetsAbortCount)
{
  addTree("abort_backoff_initial_sec=\"5.0\"");
  ASSERT_TRUE(waitForGoal(1));
  completeGoal(0, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
  const auto deadline = retryState().retry_not_before;
  board_->set("nav_goal", Point2D(3.0, 4.0));
  ASSERT_TRUE(waitForGoal(2));
  EXPECT_LT(node_->now(), deadline);
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    EXPECT_DOUBLE_EQ(goals_[1].x, 3.0);
    EXPECT_DOUBLE_EQ(goals_[1].y, 4.0);
  }
  completeGoal(1, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
  EXPECT_EQ(retryState().consecutive_aborts, 1U);
}

TEST_F(NavActionTest, InvalidBackoffParametersUseSafeDefaults)
{
  addTree("abort_backoff_initial_sec=\"{initial}\" abort_backoff_max_sec=\"{maximum}\"");
  const std::vector<double> invalid{
    0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()};
  for (size_t i = 0; i < invalid.size(); ++i) {
    board_->set("initial", invalid[i]);
    board_->set("maximum", invalid[i]);
    board_->set("nav_goal", Point2D(1.0 + i, 2.0));
    ASSERT_TRUE(waitForGoal(i + 1));
    completeGoal(i, rclcpp_action::ResultCode::ABORTED);
    ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
    EXPECT_NEAR((retryState().retry_not_before - node_->now()).seconds(), 2.0, 0.1);
  }
}

TEST_P(NavActionTest, SuccessAndCancelClearPreviousAbortHistory)
{
  addTree();
  ASSERT_TRUE(waitForGoal(1));
  completeGoal(0, rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(waitForStatus(BT::NodeStatus::FAILURE));
  expireRetry();
  ASSERT_TRUE(waitForGoal(2));
  ASSERT_EQ(retryState().consecutive_aborts, 1U);
  if (GetParam() == rclcpp_action::ResultCode::CANCELED) {
    trees_[0]->haltTree();
    ASSERT_TRUE(waitWithoutTick([this]() {
      return goalFinished(1);
    }));
  } else {
    completeGoal(1, GetParam());
    ASSERT_TRUE(waitForStatus(BT::NodeStatus::SUCCESS));
  }
  EXPECT_FALSE(board_->getEntry(kRetryKey));
  ASSERT_TRUE(waitForGoal(3));
  EXPECT_EQ(goalCount(), 3U);
}

INSTANTIATE_TEST_SUITE_P(NoBackoffResults,
  NavActionTest,
  testing::Values(rclcpp_action::ResultCode::SUCCEEDED, rclcpp_action::ResultCode::CANCELED));
}  // namespace
