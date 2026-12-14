#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_collision/footprint.hpp"
#include "delivery_bot_geometry/angle.hpp"
#include "delivery_bot_geometry/path.hpp"
#include "delivery_bot_geometry/se2.hpp"
#include "delivery_bot_planner/hybrid_astar.hpp"
#include "delivery_bot_planner/replan.hpp"
#include "test_maps.hpp"

namespace dbc = delivery_bot_collision;
namespace dbg = delivery_bot_geometry;
namespace dbp = delivery_bot_planner;

TEST(Replan, Suffix)
{
  const dbg::Path path(
    {1.0, 2.0, 0.3}, {dbg::Segment::left(1.0, 1.25), dbg::Segment::straight(-2.0), dbg::Segment::right(0.7, 1.25)});
  for (const double s : {0.0, 0.4, 1.0, 1.7, 3.0, 3.69}) {
    const dbg::Path rest = dbp::suffix(path, s);
    EXPECT_TRUE(dbg::approx_equal(rest.start(), path.pose_at(s), 1e-12)) << s;
    EXPECT_TRUE(dbg::approx_equal(rest.end(), path.end(), 1e-9)) << s;
    EXPECT_NEAR(rest.length(), path.length() - s, 1e-12) << s;
  }
  EXPECT_TRUE(dbp::suffix(path, 10.0).empty());
}

TEST(Replan, ReusesThePreviousPathAfterDrivingOn)
{
  const auto checker = std::make_shared<const dbc::CollisionChecker>(dbp::test::city(7), dbc::FootprintParams{}.make());
  dbp::HybridAStar planner(checker);
  const dbg::Pose2 start{4.0, 4.0, 0.0};
  const dbg::Pose2 goal{64.0, 44.0, dbg::kPi / 2.0};
  const auto first = planner.plan(start, goal);
  ASSERT_EQ(first.error, dbp::PlanError::kNone);

  // The robot drove 1 m and is a little off the path.
  const dbg::Pose2 now = first.path.pose_at(1.0) * dbg::Pose2(0.02, 0.08, 0.05);
  const auto t0 = std::chrono::steady_clock::now();
  const auto reused = dbp::reuse_previous(planner, first.path, goal, now, goal);
  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - t0;
  ASSERT_TRUE(reused.path.has_value()) << reused.reason;
  EXPECT_TRUE(reused.reason.empty());
  const dbg::Path path = reused.path.value_or(dbg::Path{});
  EXPECT_LT(elapsed.count(), 0.2);  // the card: re-planning while the previous path is valid < 200 ms
  EXPECT_TRUE(dbg::approx_equal(path.start(), now, 1e-12));
  EXPECT_TRUE(dbg::approx_equal(path.end(), first.path.end(), 1e-9));
  EXPECT_FALSE(checker->path_in_collision(path, {true, true}));
  EXPECT_EQ(path.cusp_count(), first.path.cusp_count());
  EXPECT_LT(path.length(), first.path.length());
}

TEST(Replan, FallsBackWhenThePreviousPathDoesNotFit)
{
  auto builder = dbp::test::MapBuilder(30.0, 12.0).border();
  const auto open = builder.checker();
  dbp::HybridAStar planner(open);
  const dbg::Pose2 start{2.0, 6.0, 0.0};
  const dbg::Pose2 goal{27.0, 6.0, 0.0};
  const auto first = planner.plan(start, goal);
  ASSERT_EQ(first.error, dbp::PlanError::kNone);
  const dbg::Pose2 now = first.path.pose_at(2.0);
  ASSERT_TRUE(dbp::reuse_previous(planner, first.path, goal, now, goal).path.has_value());
  // No previous path, a different goal, or too far off the path: each with its reason.
  EXPECT_EQ(dbp::reuse_previous(planner, dbg::Path{}, goal, now, goal).reason, "first plan");
  EXPECT_EQ(dbp::reuse_previous(planner, first.path, goal, now, {27.0, 5.0, 0.0}).reason, "goal changed");
  const auto beside = dbp::reuse_previous(planner, first.path, goal, now * dbg::Pose2(0.0, 0.5, 0.0), goal);
  EXPECT_FALSE(beside.path.has_value());
  EXPECT_EQ(beside.reason.rfind("off the path (0.50 m", 0), 0U) << beside.reason;
  const auto turned = dbp::reuse_previous(planner, first.path, goal, now * dbg::Pose2(0.0, 0.0, 0.5), goal);
  EXPECT_FALSE(turned.path.has_value());
  EXPECT_EQ(turned.reason.rfind("off the path", 0), 0U) << turned.reason;
  EXPECT_EQ(dbp::reuse_previous(planner, first.path, goal, first.path.end(), goal).reason, "at the goal");
}

// delivery_bot_core#67: only the stretch ahead is checked, so the route is kept until an obstacle comes close.
TEST(Replan, OnlyObstaclesCloseAheadForceASearch)
{
  auto builder = dbp::test::MapBuilder(30.0, 12.0).border();
  dbp::HybridAStar planner(builder.checker());
  const dbg::Pose2 goal{27.0, 6.0, 0.0};
  const auto first = planner.plan({2.0, 6.0, 0.0}, goal);
  ASSERT_EQ(first.error, dbp::PlanError::kNone);
  const dbg::Pose2 now = first.path.pose_at(2.0);  // about x = 4
  // An obstacle on the route about 11 m ahead: beyond the 5 m window, the route is kept.
  const dbp::HybridAStar far(builder.box(15.0, 5.0, 15.5, 7.0).checker());
  const auto kept = dbp::reuse_previous(far, first.path, goal, now, goal);
  ASSERT_TRUE(kept.path.has_value()) << kept.reason;
  // With a wider window it is seen.
  dbp::ReuseParams wide;
  wide.check_window = 15.0;
  const auto seen = dbp::reuse_previous(far, first.path, goal, now, goal, wide);
  EXPECT_FALSE(seen.path.has_value());
  EXPECT_EQ(seen.reason.rfind("blocked ", 0), 0U) << seen.reason;
  // Once the robot is within the window of it: a search, and the reason says where.
  const dbg::Pose2 closer = first.path.pose_at(9.0);  // about x = 11
  const auto blocked = dbp::reuse_previous(far, first.path, goal, closer, goal);
  EXPECT_FALSE(blocked.path.has_value());
  EXPECT_EQ(blocked.reason.rfind("blocked ", 0), 0U) << blocked.reason;
  EXPECT_NE(blocked.reason.find(" m ahead"), std::string::npos) << blocked.reason;
}

// The kept route is the previous path itself from the join on: it doesn't drift from request to request.
TEST(Replan, TheKeptRouteDoesNotDrift)
{
  auto builder = dbp::test::MapBuilder(30.0, 12.0).border();
  dbp::HybridAStar planner(builder.checker());
  const dbg::Pose2 goal{27.0, 6.0, 0.0};
  const auto first = planner.plan({2.0, 6.0, 0.0}, goal);
  ASSERT_EQ(first.error, dbp::PlanError::kNone);
  dbg::Path route = first.path;
  for (const double s : {0.5, 1.0, 1.5, 2.0}) {
    const auto reused = dbp::reuse_previous(planner, route, goal, route.pose_at(s), goal);
    ASSERT_TRUE(reused.path.has_value()) << reused.reason;
    // From 1.5 m ahead on, the poses are the previous route's.
    const dbg::Path next = reused.path.value_or(dbg::Path{});
    const double tail = 3.0;
    EXPECT_TRUE(dbg::approx_equal(next.pose_at(next.length() - tail), route.pose_at(route.length() - tail), 1e-9));
    EXPECT_TRUE(dbg::approx_equal(next.end(), first.path.end(), 1e-9));
    route = next;
  }
}

// Close to the goal the join moves up to the goal instead of giving up (no search on the last metre).
TEST(Replan, JoinsUpToTheGoal)
{
  auto builder = dbp::test::MapBuilder(30.0, 12.0).border();
  dbp::HybridAStar planner(builder.checker());
  const dbg::Pose2 goal{27.0, 6.0, 0.0};
  const auto first = planner.plan({2.0, 6.0, 0.0}, goal);
  ASSERT_EQ(first.error, dbp::PlanError::kNone);
  const dbg::Pose2 near_goal = first.path.pose_at(first.path.length() - 1.0);
  const auto reused = dbp::reuse_previous(planner, first.path, goal, near_goal, goal);
  ASSERT_TRUE(reused.path.has_value()) << reused.reason;
  EXPECT_TRUE(dbg::approx_equal(reused.path.value_or(dbg::Path{}).end(), goal, 1e-9));
}

TEST(Replan, PrefixAndFirstCollision)
{
  const dbg::Path path({0.0, 0.0, 0.0}, {dbg::Segment::straight(2.0), dbg::Segment::left(1.0, 1.25)});
  EXPECT_NEAR(dbp::prefix(path, 1.5).length(), 1.5, 1e-12);
  EXPECT_NEAR(dbp::prefix(path, 2.5).length(), 2.5, 1e-12);
  EXPECT_TRUE(dbg::approx_equal(dbp::prefix(path, 2.5).end(), path.pose_at(2.5), 1e-12));
  EXPECT_NEAR(dbp::prefix(path, 10.0).length(), path.length(), 1e-12);
}
