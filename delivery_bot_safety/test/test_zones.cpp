// Stop and slow-down zones (delivery_bot_core#20).

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>

#include <Eigen/Core>

#include "delivery_bot_safety/zones.hpp"

using delivery_bot_safety::SafetyZones;
using delivery_bot_safety::Zone;
using delivery_bot_safety::ZoneParams;

namespace
{

SafetyZones zones() { return {delivery_bot_collision::FootprintParams{}.make(), ZoneParams{}}; }

// The padded footprint's front edge is at 0.575 + 0.05 = 0.625 m (+ sample_step / 2 of sweep padding).
constexpr double kFront = 0.625;
constexpr double kBack = -0.135;

}  // namespace

TEST(Zones, StopDistanceGrowsWithSpeed)
{
  const auto z = zones();
  EXPECT_DOUBLE_EQ(z.stop_distance(0.0), 0.10);
  EXPECT_NEAR(z.stop_distance(1.0), 0.15 + 1.0 / 6.0 + 0.10, 1e-12);
  EXPECT_GT(z.stop_distance(2.0), z.stop_distance(1.0));
  EXPECT_DOUBLE_EQ(z.stop_distance(-1.0), z.stop_distance(1.0));
}

TEST(Zones, ObstacleAheadInsideTheStopZoneStops)
{
  const auto z = zones();
  const double stop = z.stop_distance(1.0);  // 0.417 m
  const auto r = z.evaluate({{kFront + stop - 0.05, 0.0}}, {1.0, 0.0});
  EXPECT_EQ(r.zone, Zone::kStop);
  EXPECT_DOUBLE_EQ(r.scale, 0.0);
  EXPECT_LE(r.hit, stop);
}

TEST(Zones, ObstacleJustBeyondTheStopZoneSlowsDown)
{
  const auto z = zones();
  const double stop = z.stop_distance(1.0);
  const auto near = z.evaluate({{kFront + stop + 0.2, 0.0}}, {1.0, 0.0});
  const auto far = z.evaluate({{kFront + stop + 1.2, 0.0}}, {1.0, 0.0});
  EXPECT_EQ(near.zone, Zone::kSlow);
  EXPECT_EQ(far.zone, Zone::kSlow);
  EXPECT_GT(near.scale, 0.0);
  EXPECT_LT(near.scale, far.scale);
  EXPECT_LT(far.scale, 1.0);
  EXPECT_EQ(z.evaluate({{kFront + stop + 1.7, 0.0}}, {1.0, 0.0}).zone, Zone::kClear);
}

TEST(Zones, SweepFollowsTheArc)
{
  const auto z = zones();
  const double kappa = 0.8;  // turning radius 1.25 m, to the left
  // A point just in front of the footprint's front edge after driving 1 m along the left-turning arc.
  const double s = 1.0;
  const double theta = kappa * s;
  const Eigen::Vector2d on_arc(
    std::sin(theta) / kappa + (kFront + 0.01) * std::cos(theta),
    (1.0 - std::cos(theta)) / kappa + (kFront + 0.01) * std::sin(theta));
  EXPECT_NEAR(z.first_hit({on_arc}, {1.0, kappa}, 2.0), s, 0.06);
  // Turning right, the robot passes it far away.
  EXPECT_GT(z.first_hit({on_arc}, {1.0, -kappa}, 2.0), s + 0.3);
}

TEST(Zones, ReverseSweepsBackwards)
{
  const auto z = zones();
  const Eigen::Vector2d behind(kBack - 0.15, 0.0);
  const Eigen::Vector2d ahead(kFront + 0.15, 0.0);
  EXPECT_EQ(z.evaluate({behind}, {-0.5, 0.0}).zone, Zone::kStop);
  EXPECT_EQ(z.evaluate({ahead}, {-0.5, 0.0}).zone, Zone::kClear);
  EXPECT_EQ(z.evaluate({behind}, {0.5, 0.0}).zone, Zone::kClear);
}

TEST(Zones, BesideTheSweepIsClear)
{
  const auto z = zones();
  EXPECT_EQ(z.evaluate({{1.5, 0.45}, {1.5, -0.45}}, {1.0, 0.0}).zone, Zone::kClear);
}

TEST(Zones, NoMotionIsClear)
{
  const auto z = zones();
  const auto r = z.evaluate({{kFront + 0.02, 0.0}}, {0.0, 0.0});
  EXPECT_EQ(r.zone, Zone::kClear);
  EXPECT_FALSE(std::isfinite(r.hit));
}

TEST(Zones, RejectsInvalidParams)
{
  ZoneParams p;
  p.decel = 0.0;
  EXPECT_THROW((SafetyZones{delivery_bot_collision::FootprintParams{}.make(), p}), std::invalid_argument);
}

TEST(Zones, ScanCheckIsFast)
{
  const auto z = zones();
  // A 360-beam scan of a corridor 1.2 m wide: every beam returns, many close to the sweep.
  std::vector<Eigen::Vector2d> points;
  for (int i = 0; i < 360; ++i) {
    const double a = (i - 180) * M_PI / 180.0;
    const double r = std::min(0.6 / std::max(std::abs(std::sin(a)), 1e-3), 12.0);
    points.emplace_back(0.455 + r * std::cos(a), r * std::sin(a));
  }
  double best = 1e9;
  for (int run = 0; run < 20; ++run) {
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = z.evaluate(points, {2.0, 0.05});
    const std::chrono::duration<double, std::milli> ms = std::chrono::steady_clock::now() - t0;
    best = std::min(best, ms.count());
    ASSERT_NE(r.zone, Zone::kStop);
  }
  std::printf("360-beam zone check at 2 m/s: %.3f ms\n", best);
#ifdef __OPTIMIZE__
  if (std::getenv("CI") != nullptr) {  // NOLINT(concurrency-mt-unsafe): read once, no thread changes the environment
    GTEST_SKIP() << "CI: time not asserted on shared runners";
  }
  EXPECT_LT(best, 1.0);
#else
  GTEST_SKIP() << "unoptimised build: time not asserted";
#endif
}
