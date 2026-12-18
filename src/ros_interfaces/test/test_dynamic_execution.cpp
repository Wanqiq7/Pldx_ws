#include "ros_interfaces/dynamic_execution.hpp"
#include <gtest/gtest.h>

TEST(DynamicExecution, OnlyCurrentReferenceCanMoveInsidePermitLifetime)
{
  ros_interfaces::DynamicExecution gate;
  gate.grant(12, 1., 1., 1.09, [](const auto & command) {
    return command.vx >= 0;
  });
  auto run = [&](uint32_t id, double now, double vx) {
    bool allowed = false;
    gate.publish(id, 1., now, .2, vx, 0., [&](bool ok) {
      allowed = ok;
    });
    return allowed;
  };
  EXPECT_FALSE(run(11, 1.05, 1.));

  EXPECT_TRUE(run(12, 1.05, 1.));
  EXPECT_DOUBLE_EQ(gate.progress(12).progress, .2);
  EXPECT_FALSE(run(12, 1.1, 1.));
  EXPECT_TRUE(gate.denied());
  EXPECT_FALSE(run(12, 1.05, 1.));
  gate.revoke();
  gate.grant(12, 1., 1., 1.09, [](const auto & command) {
    return command.vx >= 0;
  });
  EXPECT_FALSE(run(12, 1.05, -1.));
  gate.revoke();
  EXPECT_FALSE(run(12, 1.05, 1.));
}

TEST(DynamicExecution, DelayedRenewalCannotReviveARevokedReference)
{
  ros_interfaces::DynamicExecution gate;
  const auto allow = [](const auto &) {
    return true;
  };
  gate.grant(4, 1., 1., 1.09, allow);
  gate.revoke();
  gate.grant(4, 1., 1.04, 1.13, allow);
  bool moving = false;
  gate.publish(4, 1., 1.05, .1, .2, 0., [&](bool ok) {
    moving = ok;
  });
  EXPECT_FALSE(moving);
  gate.grant(5, 1.06, 1.06, 1.15, allow);
  gate.publish(5, 1.06, 1.07, .1, .2, 0., [&](bool ok) {
    moving = ok;
  });
  EXPECT_TRUE(moving);
}

TEST(DynamicExecution, ReorderedGrantCannotReplaceANewerTrajectory)
{
  ros_interfaces::DynamicExecution gate;
  const auto allow = [](const auto &) {
    return true;
  };
  ASSERT_TRUE(gate.grant(8, 1., 1., 1.09, allow));
  ASSERT_TRUE(gate.grant(9, 1.02, 1.02, 1.11, allow));
  EXPECT_FALSE(gate.grant(8, 1., 1.04, 1.13, allow));
  gate.publish(8, 1., 1.05, .1, .2, 0., [](bool ok) {
    EXPECT_FALSE(ok);
  });
  gate.publish(9, 1.02, 1.05, .1, .2, 0., [](bool ok) {
    EXPECT_TRUE(ok);
  });
}
