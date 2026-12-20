#include "ros_interfaces/dynamic_execution.hpp"
#include <gtest/gtest.h>
#include <vector>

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

TEST(DynamicExecution, SerializedPermitAndMotionStream)
{
  using Gate = ros_interfaces::DynamicExecution;
  using Event = Gate::Event;
  Gate gate;
  std::vector<Event> events;
  gate.setSink([&](Event & event) {
    events.push_back(event);
  });
  auto grant = [&](uint32_t id, double now) {
    return gate.grant(
      id,
      1.,
      now,
      now + .08,
      [](const auto & command) {
        return command.vx >= 0.;
      },
      17,
      4,
      5);
  };
  auto send = [&](uint32_t id, double vx, bool expected) {
    gate.publish(
      id,
      1.,
      1.05,
      .03,
      vx,
      -.2,
      [&](bool ok) {
        EXPECT_EQ(ok, expected);
      },
      .7);
    ASSERT_FALSE(events.empty());
    EXPECT_EQ(events.back().x, expected ? vx : 0.);
    EXPECT_EQ(events.back().y, expected ? -.2 : 0.);
    EXPECT_EQ(events.back().yaw, expected ? .7 : 0.);
    EXPECT_EQ(events.back().rejected_id, expected ? 0 : id);
    EXPECT_EQ(events.back().rejected_reference_ns, expected ? 0 : 1000000000);
  };
  ASSERT_TRUE(grant(7, 1.));
  send(7, .2, true);
  ASSERT_TRUE(grant(7, 1.02));
  ASSERT_TRUE(grant(8, 1.04));
  send(7, .2, false);
  send(8, .2, true);
  send(8, -.1, false);
  send(8, .2, false);
  gate.stop([] {
  });
  EXPECT_EQ(events.back().kind, Event::STOP);
  gate.revoke();
  const std::vector<uint8_t> kinds{Event::GRANT,
    Event::COMMAND,
    Event::GRANT,
    Event::GRANT,
    Event::MISMATCH,
    Event::COMMAND,
    Event::DENY,
    Event::DENY,
    Event::STOP,
    Event::REVOKE};
  ASSERT_EQ(events.size(), kinds.size());
  uint64_t permit = 0;
  for (size_t i = 0; i < kinds.size(); ++i) {
    const auto & e = events[i];
    EXPECT_EQ(e.sequence, i + 1);
    EXPECT_EQ(e.kind, kinds[i]);
    if (e.kind == Event::GRANT)
      permit = e.sequence;
    EXPECT_EQ(e.permit, permit);
    EXPECT_EQ(e.instance, 17u);
    EXPECT_EQ(e.epoch, 4u);
    EXPECT_EQ(e.generation, 5u);
    EXPECT_EQ(e.trajectory_id, i < 3 ? 7u : 8u);
    EXPECT_EQ(e.reference_ns, 1000000000);
    EXPECT_EQ(e.until_ns - e.issued_ns, 80000000);
    if (e.kind == Event::COMMAND) {
      EXPECT_EQ(e.stamp_ns, 1050000000);
      EXPECT_DOUBLE_EQ(e.progress, .03);
    }
  }
}
