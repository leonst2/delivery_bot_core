// Forwarding, clamping and the watchdog of the safety supervisor's command gate (delivery_bot_core#61).

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "delivery_bot_safety/command_gate.hpp"

using delivery_bot_safety::Command;
using delivery_bot_safety::CommandGate;
using delivery_bot_safety::GateParams;

namespace
{

constexpr std::int64_t kMs = 1'000'000;

}  // namespace

TEST(CommandGate, ForwardsCommandsWithinTheLimits)
{
  CommandGate gate;
  const Command out = gate.forward({1.2, -0.2}, 0);
  EXPECT_DOUBLE_EQ(out.speed, 1.2);
  EXPECT_DOUBLE_EQ(out.steering_angle, -0.2);
}

TEST(CommandGate, ClampsToTheRobotLimits)
{
  CommandGate gate;
  EXPECT_DOUBLE_EQ(gate.forward({3.0, 1.0}, 0).speed, 2.0);
  EXPECT_DOUBLE_EQ(gate.forward({3.0, 1.0}, 0).steering_angle, 0.3735);
  EXPECT_DOUBLE_EQ(gate.forward({-1.0, -1.0}, 0).speed, -0.6);
  EXPECT_DOUBLE_EQ(gate.forward({-1.0, -1.0}, 0).steering_angle, -0.3735);
  const Command nan = gate.forward({std::nan(""), std::numeric_limits<double>::infinity()}, 0);
  EXPECT_DOUBLE_EQ(nan.speed, 0.0);
  EXPECT_DOUBLE_EQ(nan.steering_angle, 0.0);
}

TEST(CommandGate, WatchdogStopsOnceWhenCommandsStop)
{
  CommandGate gate;
  EXPECT_FALSE(gate.check(0).has_value());  // nothing received yet
  gate.forward({1.0, 0.1}, 0);
  EXPECT_FALSE(gate.check(199 * kMs).has_value());
  const auto stop = gate.check(200 * kMs);
  ASSERT_TRUE(stop.has_value());
  EXPECT_DOUBLE_EQ(stop.value_or(Command{}).speed, 0.0);
  EXPECT_DOUBLE_EQ(stop.value_or(Command{}).steering_angle, 0.1);  // steering held
  EXPECT_TRUE(gate.stopped_by_watchdog());
  EXPECT_FALSE(gate.check(400 * kMs).has_value());  // once, not a stream
  gate.forward({0.5, 0.0}, 500 * kMs);
  EXPECT_FALSE(gate.stopped_by_watchdog());
}

TEST(CommandGate, NoWatchdogStopAfterTheControllerStopped)
{
  CommandGate gate;
  gate.forward({1.0, 0.0}, 0);
  gate.forward({0.0, 0.0}, 10 * kMs);  // the step controller's own stop
  EXPECT_FALSE(gate.check(1000 * kMs).has_value());
}

TEST(CommandGate, RejectsInvalidParams)
{
  GateParams params;
  params.max_reverse_speed = 0.0;
  EXPECT_THROW(CommandGate{params}, std::invalid_argument);
}
