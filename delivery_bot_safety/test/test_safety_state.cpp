// The safety supervisor's state machine (delivery_bot_core#20).

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "delivery_bot_safety/safety_state.hpp"

using delivery_bot_safety::Command;
using delivery_bot_safety::SafetyState;
using delivery_bot_safety::SafetyZones;
using delivery_bot_safety::State;
using delivery_bot_safety::ZoneParams;

namespace
{

constexpr std::int64_t kMs = 1'000'000;
constexpr double kFront = 0.625;  // padded footprint front edge

SafetyState make() { return {SafetyZones(delivery_bot_collision::FootprintParams{}.make(), ZoneParams{}), {}}; }

std::vector<Eigen::Vector2d> ahead(double gap) { return {{kFront + gap, 0.0}}; }
std::vector<Eigen::Vector2d> nothing() { return {}; }

}  // namespace

TEST(SafetyState, ForwardsWithAClearScan)
{
  auto s = make();
  EXPECT_FALSE(s.scan(nothing(), 0).has_value());
  const Command out = s.command({1.0, 0.1}, 10 * kMs);
  EXPECT_DOUBLE_EQ(out.speed, 1.0);
  EXPECT_DOUBLE_EQ(out.steering_angle, 0.1);
  EXPECT_EQ(s.state(), State::kForwarding);
}

TEST(SafetyState, NothingMovesWithoutAScan)
{
  auto s = make();
  EXPECT_DOUBLE_EQ(s.command({1.0, 0.0}, 0).speed, 0.0);
  EXPECT_EQ(s.state(), State::kNoScan);
  s.scan(nothing(), 10 * kMs);
  EXPECT_DOUBLE_EQ(s.command({1.0, 0.0}, 20 * kMs).speed, 1.0);
  // The scans stop: the next command is held, and the tick stops a moving robot.
  EXPECT_DOUBLE_EQ(s.command({1.0, 0.0}, 600 * kMs).speed, 0.0);
  EXPECT_EQ(s.state(), State::kNoScan);
}

TEST(SafetyState, TickStopsOnceWhenTheScansStop)
{
  auto s = make();
  s.scan(nothing(), 0);
  s.scan(nothing(), 400 * kMs);
  EXPECT_DOUBLE_EQ(s.command({1.0, 0.0}, 890 * kMs).speed, 1.0);  // last scan 490 ms ago: still fresh
  const auto stop = s.tick(910 * kMs);                            // 510 ms: stale, the robot is driving
  ASSERT_TRUE(stop.has_value());
  EXPECT_DOUBLE_EQ(stop.value_or(Command{1.0, 0.0}).speed, 0.0);
  EXPECT_EQ(s.state(), State::kNoScan);
  EXPECT_FALSE(s.tick(930 * kMs).has_value());  // once
}

TEST(SafetyState, SlowsDownInTheSlowDownZone)
{
  auto s = make();
  s.odom(1.0);
  s.scan(ahead(1.2), 0);
  const Command out = s.command({1.0, 0.0}, 10 * kMs);
  EXPECT_GT(out.speed, 0.0);
  EXPECT_LT(out.speed, 1.0);
  EXPECT_EQ(s.state(), State::kSlowing);
}

TEST(SafetyState, StopWhileMovingLatchesUntilRelease)
{
  auto s = make();
  s.scan(nothing(), 0);
  s.odom(1.0);
  EXPECT_DOUBLE_EQ(s.command({1.0, 0.05}, 10 * kMs).speed, 1.0);
  // A cyclist appears 0.2 m in front: the scan itself stops the robot.
  const auto stop = s.scan(ahead(0.2), 20 * kMs);
  ASSERT_TRUE(stop.has_value());
  EXPECT_DOUBLE_EQ(stop.value_or(Command{1.0, 0.0}).speed, 0.0);
  EXPECT_DOUBLE_EQ(stop.value_or(Command{}).steering_angle, 0.05);  // steering held
  EXPECT_TRUE(s.latched());
  EXPECT_EQ(s.state(), State::kStoppedLatched);
  // The cyclist is gone and the robot stands, but the stop stays latched.
  s.odom(0.0);
  s.scan(nothing(), 120 * kMs);
  EXPECT_DOUBLE_EQ(s.command({0.5, 0.0}, 130 * kMs).speed, 0.0);
  std::string reason;
  EXPECT_TRUE(s.release(reason));
  EXPECT_EQ(reason, "released");
  EXPECT_DOUBLE_EQ(s.command({0.5, 0.0}, 140 * kMs).speed, 0.5);
}

TEST(SafetyState, ReleaseRefusedWhileTheObstacleIsInTheMargin)
{
  auto s = make();
  s.scan(nothing(), 0);
  s.odom(1.0);
  s.command({1.0, 0.0}, 10 * kMs);
  s.scan(ahead(0.05), 20 * kMs);
  ASSERT_TRUE(s.latched());
  s.odom(0.0);
  std::string reason;
  EXPECT_FALSE(s.release(reason));
  EXPECT_EQ(reason, "obstacle within the stop margin ahead");
  EXPECT_TRUE(s.latched());
}

TEST(SafetyState, AtRestACommandIntoTheStopZoneIsBlockedNotLatched)
{
  auto s = make();
  s.scan(ahead(0.08), 0);
  EXPECT_DOUBLE_EQ(s.command({0.3, 0.0}, 10 * kMs).speed, 0.0);
  EXPECT_EQ(s.state(), State::kBlocked);
  EXPECT_FALSE(s.latched());
  EXPECT_DOUBLE_EQ(s.command({-0.3, 0.0}, 20 * kMs).speed, -0.3);  // away from it
  EXPECT_EQ(s.state(), State::kForwarding);
}

TEST(SafetyState, WatchdogStopsOnce)
{
  auto s = make();
  s.scan(nothing(), 0);
  s.command({1.0, 0.2}, 0);
  s.scan(nothing(), 100 * kMs);
  EXPECT_FALSE(s.tick(150 * kMs).has_value());
  const auto stop = s.tick(200 * kMs);
  ASSERT_TRUE(stop.has_value());
  EXPECT_DOUBLE_EQ(stop.value_or(Command{1.0, 0.0}).speed, 0.0);
  EXPECT_DOUBLE_EQ(stop.value_or(Command{}).steering_angle, 0.2);
  EXPECT_EQ(s.state(), State::kWatchdogStop);
  EXPECT_FALSE(s.tick(220 * kMs).has_value());
}

TEST(SafetyState, ClampsCommands)
{
  auto s = make();
  s.scan(nothing(), 0);
  const Command out = s.command({5.0, 1.0}, 0);
  EXPECT_DOUBLE_EQ(out.speed, 2.0);
  EXPECT_DOUBLE_EQ(out.steering_angle, 0.3735);
}
