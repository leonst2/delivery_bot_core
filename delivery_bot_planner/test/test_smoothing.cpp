#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <vector>

#include "delivery_bot_geometry/angle.hpp"
#include "delivery_bot_geometry/path.hpp"
#include "delivery_bot_geometry/se2.hpp"
#include "delivery_bot_planner/hybrid_astar.hpp"
#include "delivery_bot_planner/path_metrics.hpp"
#include "delivery_bot_planner/smoothing.hpp"
#include "test_maps.hpp"

namespace dbg = delivery_bot_geometry;
namespace dbp = delivery_bot_planner;

namespace
{

constexpr double kRMin = 1.25;

// What every smoothed path must satisfy: same ends, drivable, not more expensive.
void expect_smoothed(const dbp::HybridAStar & planner, const dbg::Path & raw, const dbg::Path & smoothed)
{
  EXPECT_TRUE(dbg::approx_equal(smoothed.start(), raw.start(), 0.0));
  EXPECT_TRUE(dbg::approx_equal(smoothed.end(), raw.end(), 1e-9));
  EXPECT_TRUE(dbp::validate(planner.checker(), smoothed, kRMin));
  EXPECT_LE(planner.path_cost(smoothed), planner.path_cost(raw) + 1e-9);
}

// The zig-zag a lattice search produces on a straight street: alternating gentle left and right primitives.
dbg::Path zig_zag(const dbg::Pose2 & start, int pairs)
{
  std::vector<dbg::Segment> segments;
  for (int k = 0; k < pairs; ++k) {
    segments.push_back(dbg::Segment::left(0.5, 2.5));
    segments.push_back(dbg::Segment::right(0.5, 2.5));
  }
  return {start, segments};
}

}  // namespace

TEST(Smoothing, StraightPathIsUnchanged)
{
  const dbp::HybridAStar planner(dbp::test::MapBuilder(30.0, 10.0).border().checker());
  const dbg::Path raw({2.0, 5.0, 0.0}, std::vector<dbg::Segment>(20, dbg::Segment::straight(0.5)));
  const dbg::Path smoothed = dbp::smooth(planner, raw);
  ASSERT_EQ(smoothed.segments().size(), raw.segments().size());
  for (std::size_t k = 0; k < raw.segments().size(); ++k) {
    EXPECT_EQ(smoothed.segments()[k].curvature, raw.segments()[k].curvature);
    EXPECT_EQ(smoothed.segments()[k].length, raw.segments()[k].length);
  }
}

TEST(Smoothing, ZigZagBecomesFewerSegments)
{
  const dbp::HybridAStar planner(dbp::test::MapBuilder(30.0, 10.0).border().checker());
  const dbg::Path raw = zig_zag({2.0, 5.0, 0.0}, 10);
  const dbg::Path smoothed = dbp::smooth(planner, raw);
  expect_smoothed(planner, raw, smoothed);
  EXPECT_LT(smoothed.segments().size(), raw.segments().size() / 2);
  EXPECT_LT(planner.path_cost(smoothed), planner.path_cost(raw) - 0.1);
  EXPECT_EQ(smoothed.cusp_count(), 0U);
}

TEST(Smoothing, ShortcutsStayOutOfObstacles)
{
  // An S-bend between two walls: the direct curve from start to end would cut through the walls.
  const auto checker =
    dbp::test::MapBuilder(30.0, 12.0).border().box(9.0, 0.0, 10.0, 7.0).box(18.0, 5.0, 19.0, 12.0).checker();
  dbp::HybridAStar planner(checker);
  const dbg::Pose2 a{3.0, 3.0, 0.0};
  const dbg::Pose2 b{26.0, 3.0, 0.0};
  const auto r = planner.plan(a, b);
  ASSERT_EQ(r.error, dbp::PlanError::kNone);
  const dbg::Path smoothed = dbp::smooth(planner, r.path);
  expect_smoothed(planner, r.path, smoothed);
  for (const auto & seg : smoothed.segments()) {
    EXPECT_LE(std::abs(seg.curvature), 1.0 / kRMin + 1e-12);
  }
}

TEST(Smoothing, UTurnKeepsTheNeededCusps)
{
  const auto checker = dbp::test::MapBuilder(20.0, 10.0)
                         .border()
                         .box(0.0, 0.0, 20.0, 3.5)
                         .box(0.0, 6.5, 20.0, 10.0)
                         .box(15.0, 0.0, 20.0, 10.0)
                         .checker();
  dbp::HybridAStar planner(checker);
  const auto r = planner.plan({4.0, 5.0, 0.0}, {4.0, 5.0, dbg::kPi});
  ASSERT_EQ(r.error, dbp::PlanError::kNone);
  const dbg::Path smoothed = dbp::smooth(planner, r.path);
  expect_smoothed(planner, r.path, smoothed);
  EXPECT_GE(smoothed.cusp_count(), 1U);  // 3 m is too narrow to turn without reversing
}

TEST(Smoothing, NextToAWall)
{
  // Start 3 cm from a wall: the first shortcut needs the refined swept check, as in the search.
  const auto checker = dbp::test::MapBuilder(30.0, 10.0).border().box(0.0, 0.0, 30.0, 2.0).checker();
  dbp::HybridAStar planner(checker);
  const dbg::Pose2 a{3.0, 2.0 + 0.32 + 0.03, 0.0};
  const auto r = planner.plan(a, {25.0, 6.0, 0.0});
  ASSERT_EQ(r.error, dbp::PlanError::kNone);
  expect_smoothed(planner, r.path, dbp::smooth(planner, r.path));
}

TEST(Smoothing, DeterministicAndStable)
{
  const dbp::HybridAStar planner(dbp::test::MapBuilder(30.0, 10.0).border().checker());
  const dbg::Path raw = zig_zag({2.0, 5.0, 0.1}, 12);
  const dbg::Path once = dbp::smooth(planner, raw);
  const dbg::Path again = dbp::smooth(planner, raw);
  ASSERT_EQ(once.segments().size(), again.segments().size());
  for (std::size_t k = 0; k < once.segments().size(); ++k) {
    EXPECT_EQ(once.segments()[k].curvature, again.segments()[k].curvature);
    EXPECT_EQ(once.segments()[k].length, again.segments()[k].length);
  }
  // Smoothing a smoothed path again never makes it worse.
  const dbg::Path twice = dbp::smooth(planner, once);
  expect_smoothed(planner, once, twice);
}

TEST(Smoothing, Params)
{
  const dbp::HybridAStar planner(dbp::test::MapBuilder(30.0, 10.0).border().checker());
  const dbg::Path raw = zig_zag({2.0, 5.0, 0.0}, 4);
  dbp::SmoothParams off;
  off.passes = 0;
  EXPECT_EQ(dbp::smooth(planner, raw, off).segments().size(), raw.segments().size());
  dbp::SmoothParams bad;
  bad.window = 1;
  EXPECT_THROW((void)dbp::smooth(planner, raw, bad), std::invalid_argument);
  // Without reverse the smoother uses Dubins curves: no reverse segment appears.
  dbp::PlannerParams forward_only;
  forward_only.motion.allow_reverse = false;
  const dbp::HybridAStar forward(dbp::test::MapBuilder(30.0, 10.0).border().checker(), forward_only);
  const dbg::Path forward_path = dbp::smooth(forward, raw);
  for (const auto & seg : forward_path.segments()) {
    EXPECT_GT(seg.length, 0.0);
  }
}

TEST(Smoothing, NoMicroRunsOnTheBenchmarkQuery)
{
  // #43: in the benchmark's city maps, this query produced a 0.178 m run before the cusp (from a Reeds-Shepp shot),
  // and smoothing another query left a 0.207 m one: steps the robot can't drive. The query is planned and smoothed on
  // every benchmark map; where it is plannable, neither path may have a run below min_run_length.
  const dbg::Pose2 start{86.12, 40.51, 1.791};
  const dbg::Pose2 goal{22.88, 84.64, -1.725};
  int planned = 0;
  for (std::uint32_t seed = 100; seed < 104; ++seed) {
    auto checker = std::make_shared<const delivery_bot_collision::CollisionChecker>(
      dbp::test::city(seed), delivery_bot_collision::FootprintParams{}.make());
    if (checker->in_collision(start) || checker->in_collision(goal)) {
      continue;
    }
    dbp::HybridAStar planner(checker);
    const auto result = planner.plan(start, goal);
    if (result.error != dbp::PlanError::kNone) {
      continue;
    }
    ++planned;
    const double min_run = planner.params().min_run_length;
    EXPECT_FALSE(dbp::has_short_run(result.path.segments(), min_run, true)) << "seed " << seed;
    const dbg::Path smoothed = dbp::smooth(planner, result.path);
    EXPECT_FALSE(dbp::has_short_run(smoothed.segments(), min_run, true)) << "seed " << seed;
    EXPECT_TRUE(dbp::validate(planner.checker(), smoothed, kRMin, min_run)) << "seed " << seed;
  }
  EXPECT_GE(planned, 1);
}
