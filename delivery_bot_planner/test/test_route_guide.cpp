// Route guide for goals outside the costmap window (delivery_bot_core#65, #73): the 2D route on the coarse map, the
// subgoal in the window, Hybrid A* only there.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <vector>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_collision/footprint.hpp"
#include "delivery_bot_collision/grid.hpp"
#include "delivery_bot_geometry/angle.hpp"
#include "delivery_bot_planner/coarse_route.hpp"
#include "delivery_bot_planner/hybrid_astar.hpp"
#include "delivery_bot_planner/route_guide.hpp"

namespace dbc = delivery_bot_collision;
namespace dbg = delivery_bot_geometry;
namespace dbp = delivery_bot_planner;

namespace
{

std::shared_ptr<const dbc::CollisionChecker> checker(const dbc::Grid & grid)
{
  dbc::CheckerParams params;
  params.rule.occupied_threshold = 100;  // as the planner runs on the costmap (common.yaml)
  return std::make_shared<const dbc::CollisionChecker>(grid, dbc::FootprintParams{}.make(), params);
}

// A sidewalk network like the one that trapped the coarse search (2 m strips, forbidden ground around them): a strip
// along y in [19, 21] m from x = 2 m, which jogs at x = 150 m to y in [20.5, 22.5] m. The 0.5 m overlap at the jog
// is open for the 2D route (its centroid cells keep the inscribed radius minus half a cell diagonal) but far too
// narrow for the 0.64 m wide robot, so a kinematic search of the whole strip explores everything before the jog.
dbc::Grid strip(double resolution, double width_m, double height_m)
{
  const auto w = static_cast<int>(std::lround(width_m / resolution));
  const auto h = static_cast<int>(std::lround(height_m / resolution));
  dbc::Grid grid(w, h, resolution, 0.0, 0.0, std::int8_t{100});
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const double cx = (x + 0.5) * resolution;
      const double cy = (y + 0.5) * resolution;
      const bool before = cx > 2.0 && cx < 150.0 && cy > 19.0 && cy < 21.0;
      const bool after = cx >= 150.0 && cx < 198.0 && cy > 20.5 && cy < 22.5;
      if (before || after) {
        grid.set(x, y, 0);
      }
    }
  }
  return grid;
}

struct Corridor
{
  std::vector<Eigen::Vector2d> line;  // centre line
  double width;
};

double distance_to_line(const Eigen::Vector2d & p, const std::vector<Eigen::Vector2d> & line)
{
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 1; i < line.size(); ++i) {
    const Eigen::Vector2d d = line[i] - line[i - 1];
    const double t = std::clamp((p - line[i - 1]).dot(d) / d.squaredNorm(), 0.0, 1.0);
    best = std::min(best, (p - (line[i - 1] + t * d)).norm());
  }
  return best;
}

// Two ways from the start (5, 12) to the goal (14.8, 70) above the window (x and y in [0, 60] m), as
// polyline corridors with a cost rising from 0 on the centre line to 50 at the walls (as an inflation would):
// - A, the short one: off the 1.4 m main corridor at 20 degrees, a 1 m corridor with a 120 degree bend at (24, 16.4).
//   The 2D route passes it (its centroid cells keep the inscribed radius minus half a cell diagonal), the robot with
//   its 1.25 m turning radius doesn't.
// - B, the long one: straight on along the main corridor out of the window, then north and back west to the goal.
// The map is 80 x 80 m; `width_m` x `height_m` of it from the origin (the window, or all of it). `gap_in_b`: a wall
// across the main corridor at x = 36 m with a 0.5 m gap, which the 2D route passes and the robot doesn't.
dbc::Grid two_corridors(double resolution, double width_m, double height_m, bool gap_in_b = false)
{
  const double deg = dbg::kPi / 180.0;
  const Eigen::Vector2d bend{24.0, 12.0 + 12.0 * std::tan(20.0 * deg)};
  const Eigen::Vector2d leg2 = bend + 12.0 * Eigen::Vector2d{std::cos(140.0 * deg), std::sin(140.0 * deg)};
  const std::vector<Corridor> corridors{
    {{{2.0, 12.0}, {78.0, 12.0}, {78.0, 72.0}}, 1.4},     // main, then B
    {{{78.0, 70.0}, {10.0, 70.0}}, 3.0},                  // B back west to the goal
    {{{12.0, 12.0}, bend, leg2, {leg2.x(), 72.0}}, 1.0},  // A
  };
  const auto w = static_cast<int>(std::lround(width_m / resolution));
  const auto h = static_cast<int>(std::lround(height_m / resolution));
  dbc::Grid grid(w, h, resolution, 0.0, 0.0, std::int8_t{100});
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const Eigen::Vector2d c{(x + 0.5) * resolution, (y + 0.5) * resolution};
      double relative = 2.0;  // distance to the centre line / half the width, the smallest over the corridors
      for (const Corridor & corridor : corridors) {
        relative = std::min(relative, distance_to_line(c, corridor.line) / (corridor.width / 2.0));
      }
      if (relative < 1.0) {
        grid.set(x, y, static_cast<std::int8_t>(std::lround(50.0 * relative)));
      }
      if (gap_in_b && std::abs(c.x() - 36.0) < 0.1 && std::abs(c.y() - 12.0) > 0.25) {
        grid.set(x, y, 100);
      }
    }
  }
  return grid;
}

}  // namespace

TEST(RouteGuide, RouteOnAnOpenFieldEndsExactly)
{
  const dbc::Grid open(80, 80, 0.25, 0.0, 0.0, std::int8_t{0});
  const auto map = checker(open);
  const dbp::Route2D route = dbp::route_2d(*map, {2.1, 3.3}, {17.2, 15.9}, 0.32, 1.0);
  ASSERT_GE(route.points.size(), 2U);
  EXPECT_DOUBLE_EQ(route.points.front().x(), 2.1);
  EXPECT_DOUBLE_EQ(route.points.back().y(), 15.9);
  const double straight = std::hypot(17.2 - 2.1, 15.9 - 3.3);
  EXPECT_GT(route.length(), straight - 0.5);
  EXPECT_LT(route.length(), straight * 1.09);  // octile
  // Unreachable: a wall across the map.
  dbc::Grid walled = open;
  for (int y = 0; y < 80; ++y) {
    walled.set(40, y, 100);
  }
  EXPECT_TRUE(dbp::route_2d(*checker(walled), {2.1, 3.3}, {17.2, 15.9}, 0.32, 1.0).points.empty());
}

TEST(RouteGuide, RouteKeepsToTheMiddleOfACostlyCorridor)
{
  // A 4 m corridor along x (y in [1, 5] m) whose cost rises towards its walls: the route runs along its middle.
  dbc::Grid grid(160, 24, 0.25, 0.0, 0.0, std::int8_t{100});
  for (int y = 4; y < 20; ++y) {
    for (int x = 0; x < 160; ++x) {
      grid.set(x, y, static_cast<std::int8_t>(std::min(60, 8 * std::abs(2 * y - 23))));
    }
  }
  const dbp::Route2D route = dbp::route_2d(*checker(grid), {2.0, 1.6}, {38.0, 1.4}, 0.32, 1.0);
  ASSERT_FALSE(route.points.empty());
  double farthest = 0.0;
  for (const auto & p : route.points) {
    farthest = std::max(farthest, p.y());
  }
  EXPECT_GT(farthest, 2.6);  // pulled to the middle (y = 3 m) in between, not along the wall
}

TEST(RouteGuide, RoutePosesFaceAlongTheRouteWithTheCentroidOnIt)
{
  dbp::Route2D route;
  for (int i = 0; i <= 40; ++i) {
    route.points.emplace_back(0.25 * i, 1.0);
  }
  const Eigen::Vector2d centre{0.245, 0.0};
  const auto poses = dbp::route_poses(route, centre, 2.0);
  ASSERT_EQ(poses.size(), route.points.size());
  for (std::size_t i = 0; i < poses.size(); ++i) {
    EXPECT_NEAR(poses[i].yaw, 0.0, 1e-12);
    EXPECT_NEAR(poses[i].x, route.points[i].x() - 0.245, 1e-12);
    EXPECT_NEAR(poses[i].y, 1.0, 1e-12);
  }
}

// The trap of the live Augsburg runs: the whole-map Hybrid A* explores the strip before the jog until its time limit;
// with the route guide, Hybrid A* only runs in the window, to a subgoal on the 2D route.
TEST(RouteGuide, GoalBehindAKinematicTrapPlansOnlyInTheWindow)  // NOLINT(readability-function-cognitive-complexity)
{
  const dbc::Grid coarse = strip(0.25, 200.0, 40.0);
  const dbc::Grid fine = strip(0.05, 60.0, 40.0);  // the window: x in [0, 60] m
  ASSERT_TRUE(dbp::nests(coarse, fine));
  const auto route_map = checker(dbp::overlay(coarse, fine));
  const dbg::Pose2 start{5.0, 20.0, 0.0};
  const dbg::Pose2 goal{190.0, 21.5, 0.0};

  dbp::PlanLimits limits;
  limits.deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  dbp::HybridAStar whole(route_map);
  const auto old = whole.plan(start, goal, limits);
  std::printf("whole coarse map: error %d after %zu expansions\n", static_cast<int>(old.error), old.expanded);
  EXPECT_NE(old.error, dbp::PlanError::kNone);  // the jog is impassable: it can only fail, here after 1 s

  const auto plan = [&] {
    dbp::HybridAStar window(checker(fine));
    dbp::PlanLimits l;
    l.deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    const auto t0 = std::chrono::steady_clock::now();
    dbp::GuidedPlan guided = dbp::plan_guided(window, *route_map, start, goal, dbp::RouteGuideParams{}, l);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf(
      "route guide: error %d, subgoal (%.2f, %.2f), %.1f m kinematic, %zu expansions, %zu route poses, %.0f ms\n",
      static_cast<int>(guided.kinematic.error), guided.subgoal.x, guided.subgoal.y, guided.kinematic.path.length(),
      guided.kinematic.expanded, guided.route.size(), ms);
    return guided;
  };
  const dbp::GuidedPlan guided = plan();
  ASSERT_EQ(guided.kinematic.error, dbp::PlanError::kNone);
  EXPECT_EQ(guided.attempts, 1U);
  EXPECT_LT(guided.kinematic.expanded, 5000U);
  // The subgoal: 10 m inside the window edge, on the strip, facing along it.
  EXPECT_GT(guided.subgoal.x, 45.0);
  EXPECT_LE(guided.subgoal.x + 0.245, 50.0 + 1e-9);
  EXPECT_NEAR(guided.subgoal.y, 20.0, 0.7);
  EXPECT_NEAR(guided.subgoal.yaw, 0.0, 0.1);
  const auto end = guided.kinematic.path.end();
  EXPECT_LE(std::hypot(end.x - guided.subgoal.x, end.y - guided.subgoal.y), 0.2 + 1e-9);
  // Kinematic and collision-free in the window.
  const auto window_checker = checker(fine);
  EXPECT_FALSE(window_checker->path_in_collision(guided.kinematic.path, {true, true}));
  // The route guide continues past the window to the goal, exactly.
  ASSERT_FALSE(guided.route.empty());
  EXPECT_GT(guided.route.front().x, guided.subgoal.x);
  EXPECT_DOUBLE_EQ(guided.route.back().x, goal.x);
  EXPECT_DOUBLE_EQ(guided.route.back().y, goal.y);

  // Deterministic: a second planner gives the same plan.
  const dbp::GuidedPlan again = plan();
  ASSERT_EQ(again.kinematic.path.segments().size(), guided.kinematic.path.segments().size());
  for (std::size_t i = 0; i < guided.kinematic.path.segments().size(); ++i) {
    EXPECT_EQ(again.kinematic.path.segments()[i].length, guided.kinematic.path.segments()[i].length);
    EXPECT_EQ(again.kinematic.path.segments()[i].curvature, guided.kinematic.path.segments()[i].curvature);
  }
  ASSERT_EQ(again.route.size(), guided.route.size());
  for (std::size_t i = 0; i < guided.route.size(); ++i) {
    EXPECT_EQ(again.route[i].x, guided.route[i].x);
    EXPECT_EQ(again.route[i].yaw, guided.route[i].yaw);
  }
}

TEST(RouteGuide, NoRouteNoPathAndARouteInsideTheWindowIsReported)
{
  const dbc::Grid coarse = strip(0.25, 200.0, 40.0);
  const dbc::Grid fine = strip(0.05, 60.0, 40.0);
  const auto route_map = checker(dbp::overlay(coarse, fine));
  dbp::HybridAStar window(checker(fine));
  // A goal off the strip can't be routed to.
  const auto off = dbp::plan_guided(window, *route_map, {5.0, 20.0, 0.0}, {100.0, 5.0, 0.0}, {});
  EXPECT_EQ(off.kinematic.error, dbp::PlanError::kNoPath);
  EXPECT_FALSE(off.route_in_window);
  EXPECT_EQ(off.attempts, 0U);
  // A goal whose route stays in the window: nothing for the route guide to do.
  const auto inside = dbp::plan_guided(window, *route_map, {5.0, 20.0, 0.0}, {40.0, 20.0, 0.0}, {});
  EXPECT_EQ(inside.kinematic.error, dbp::PlanError::kNoPath);
  EXPECT_TRUE(inside.route_in_window);
}

TEST(RouteGuide, AFailedSubgoalIsRetriedFurtherBack)
{
  // A wall across the strip at x = 47 m, only in the fine window (an obstacle the coarse map doesn't know), a
  // 0.5 m gap left in it: the 2D route passes, the robot doesn't, so the subgoal behind it fails and the next one,
  // 5 m back, is in front of the wall.
  const dbc::Grid coarse = strip(0.25, 200.0, 40.0);
  dbc::Grid fine = strip(0.05, 60.0, 40.0);
  for (int y = 0; y < fine.height(); ++y) {
    const double cy = (y + 0.5) * 0.05;
    if (cy < 19.75 || cy > 20.25) {
      for (int x = 940; x < 944; ++x) {
        fine.set(x, y, 100);
      }
    }
  }
  const auto route_map = checker(dbp::overlay(coarse, fine));
  dbp::HybridAStar window(checker(fine));
  const auto guided = dbp::plan_guided(window, *route_map, {5.0, 20.0, 0.0}, {190.0, 21.5, 0.0}, {});
  ASSERT_EQ(guided.kinematic.error, dbp::PlanError::kNone);
  EXPECT_GE(guided.attempts, 2U);
  EXPECT_LT(guided.subgoal.x, 47.0 - 0.6);
}

namespace
{

struct TwoCorridors
{
  dbc::Grid coarse = two_corridors(0.25, 80.0, 80.0);
  dbc::Grid fine;
  std::shared_ptr<const dbc::CollisionChecker> route_map;
  dbg::Pose2 start{5.0, 12.0, 0.0};
  dbg::Pose2 goal{0.0, 0.0, dbg::kPi / 2.0};  // set on corridor A's last leg, at y = 70 m

  explicit TwoCorridors(bool gap_in_b = false)
  : fine(two_corridors(0.05, 60.0, 60.0, gap_in_b)),
    route_map(checker(dbp::overlay(coarse, fine)))
  {
    const double deg = dbg::kPi / 180.0;
    goal.x = 24.0 + 12.0 * std::cos(140.0 * deg);
    goal.y = 70.0;
  }

  [[nodiscard]] dbp::GuidedPlan plan(
    const dbp::RouteGuideParams & params, const std::vector<dbp::BlockedDisk> & blocked,
    std::chrono::steady_clock::duration time_limit = std::chrono::seconds(20)) const
  {
    dbp::HybridAStar window(checker(fine));
    dbp::PlanLimits limits;
    limits.deadline = std::chrono::steady_clock::now() + time_limit;
    const auto t0 = std::chrono::steady_clock::now();
    dbp::GuidedPlan guided = dbp::plan_guided(window, *route_map, start, goal, params, limits, blocked);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf(
      "two corridors: error %d, %zu reroute(s), %zu attempt(s), subgoal (%.2f, %.2f), %zu expansions, %.0f ms\n",
      static_cast<int>(guided.kinematic.error), guided.reroutes, guided.attempts, guided.subgoal.x, guided.subgoal.y,
      guided.kinematic.expanded, ms);
    return guided;
  }
};

}  // namespace

// The 2D route takes the short corridor, whose bend the robot can't drive: every subgoal on it fails, so the route
// guide blocks the bend and routes through the long corridor (delivery_bot_core#77).
TEST(RouteGuide, ABendTheRobotCantDriveIsRoutedAround)  // NOLINT(readability-function-cognitive-complexity)
{
  const TwoCorridors map;
  ASSERT_TRUE(dbp::nests(map.coarse, map.fine));
  const auto centre = dbp::HybridAStar(checker(map.fine)).footprint_centre();
  const dbp::Route2D first =
    dbp::route_2d(*map.route_map, map.start.transform(centre), map.goal.transform(centre), 0.32, 1.0);
  ASSERT_FALSE(first.points.empty());
  EXPECT_LT(first.length(), 100.0);  // through A (about 85 m), not B (about 200 m)

  // Without reroutes, as before: every subgoal on A fails.
  dbp::RouteGuideParams no_reroute;
  no_reroute.max_reroutes = 0;
  const dbp::GuidedPlan stuck = map.plan(no_reroute, {});
  EXPECT_EQ(stuck.kinematic.error, dbp::PlanError::kNoPath);
  EXPECT_EQ(stuck.attempts, 3U);
  EXPECT_EQ(stuck.reroutes, 0U);
  EXPECT_TRUE(stuck.blocked.empty());

  const dbp::GuidedPlan guided = map.plan({}, {});
  ASSERT_EQ(guided.kinematic.error, dbp::PlanError::kNone);
  EXPECT_EQ(guided.reroutes, 1U);
  ASSERT_EQ(guided.blocked.size(), 1U);
  EXPECT_EQ(guided.blocked[0].radius, 2.0);
  // The disk covers A's bend and stays clear of the main corridor.
  EXPECT_LT((guided.blocked[0].centre - Eigen::Vector2d{24.0, 16.37}).norm(), 2.0);
  EXPECT_GT(guided.blocked[0].centre.y(), 12.7 + 2.0);
  // Through B: the subgoal on the main corridor near the window edge, the route guide out east and back.
  EXPECT_NEAR(guided.subgoal.y, 12.0, 0.4);
  EXPECT_GT(guided.subgoal.x, 45.0);
  EXPECT_FALSE(checker(map.fine)->path_in_collision(guided.kinematic.path, {true, true}));
  ASSERT_FALSE(guided.route.empty());
  double east = 0.0;
  for (const auto & pose : guided.route) {
    east = std::max(east, pose.x);
  }
  EXPECT_GT(east, 75.0);
  EXPECT_DOUBLE_EQ(guided.route.back().x, map.goal.x);
  EXPECT_DOUBLE_EQ(guided.route.back().y, map.goal.y);

  // With the disk passed in (the node keeps it for the goal), the first route already goes through B.
  const dbp::GuidedPlan kept = map.plan({}, guided.blocked);
  ASSERT_EQ(kept.kinematic.error, dbp::PlanError::kNone);
  EXPECT_EQ(kept.reroutes, 0U);
  EXPECT_EQ(kept.attempts, 1U);
  EXPECT_TRUE(kept.blocked.empty());

  // Deterministic: the same inputs give the same plan.
  const dbp::GuidedPlan again = map.plan({}, {});
  ASSERT_EQ(again.blocked.size(), 1U);
  EXPECT_EQ(again.blocked[0].centre, guided.blocked[0].centre);
  EXPECT_EQ(again.attempts, guided.attempts);
  ASSERT_EQ(again.kinematic.path.segments().size(), guided.kinematic.path.segments().size());
  for (std::size_t i = 0; i < guided.kinematic.path.segments().size(); ++i) {
    EXPECT_EQ(again.kinematic.path.segments()[i].length, guided.kinematic.path.segments()[i].length);
    EXPECT_EQ(again.kinematic.path.segments()[i].curvature, guided.kinematic.path.segments()[i].curvature);
  }
  ASSERT_EQ(again.route.size(), guided.route.size());
  for (std::size_t i = 0; i < guided.route.size(); ++i) {
    EXPECT_EQ(again.route[i].x, guided.route[i].x);
    EXPECT_EQ(again.route[i].y, guided.route[i].y);
    EXPECT_EQ(again.route[i].yaw, guided.route[i].yaw);
  }
}

TEST(RouteGuide, NoRerouteWhenTheFirstRouteWorks)
{
  // The strip of GoalBehindAKinematicTrapPlansOnlyInTheWindow: its jog is outside the window, so the first subgoal
  // is reached and nothing is blocked.
  const dbc::Grid coarse = strip(0.25, 200.0, 40.0);
  const dbc::Grid fine = strip(0.05, 60.0, 40.0);
  const auto route_map = checker(dbp::overlay(coarse, fine));
  dbp::HybridAStar window(checker(fine));
  const auto guided = dbp::plan_guided(window, *route_map, {5.0, 20.0, 0.0}, {190.0, 21.5, 0.0}, {});
  ASSERT_EQ(guided.kinematic.error, dbp::PlanError::kNone);
  EXPECT_EQ(guided.attempts, 1U);
  EXPECT_EQ(guided.reroutes, 0U);
  EXPECT_TRUE(guided.blocked.empty());
}

TEST(RouteGuide, ABlockedDiskClosesTheRouteCells)
{
  // An open field: a disk across the straight line makes the route go around it; one over the start doesn't close
  // the start's cell.
  const dbc::Grid open(80, 40, 0.25, 0.0, 0.0, std::int8_t{0});
  const auto map = checker(open);
  const dbp::Route2D straight = dbp::route_2d(*map, {2.0, 5.0}, {18.0, 5.0}, 0.32, 1.0);
  const dbp::Route2D around = dbp::route_2d(*map, {2.0, 5.0}, {18.0, 5.0}, 0.32, 1.0, {{{10.0, 5.0}, 2.0}});
  ASSERT_FALSE(around.points.empty());
  EXPECT_GT(around.length(), straight.length() + 0.5);
  for (const auto & p : around.points) {
    EXPECT_GT((p - Eigen::Vector2d{10.0, 5.0}).norm(), 2.0);
  }
  // A 1 m disk just behind the start closes the start's cell and its neighbours behind it: the start stays open and
  // the route leaves it forwards.
  const dbp::Route2D behind = dbp::route_2d(*map, {2.0, 5.0}, {18.0, 5.0}, 0.32, 1.0, {{{1.1, 5.0}, 1.0}});
  ASSERT_GE(behind.points.size(), 2U);
  EXPECT_LE((behind.points.front() - Eigen::Vector2d{1.1, 5.0}).norm(), 1.0);
  for (std::size_t i = 1; i < behind.points.size(); ++i) {
    EXPECT_GT((behind.points[i] - Eigen::Vector2d{1.1, 5.0}).norm(), 1.0) << i;
  }
  // A disk over the goal closes it off.
  EXPECT_TRUE(dbp::route_2d(*map, {2.0, 5.0}, {18.0, 5.0}, 0.32, 1.0, {{{18.0, 5.0}, 1.0}}).points.empty());
}

// The node keeps one workspace for every route (route_2d's scratch memory): each route must be the one a fresh
// workspace gives, whatever the routes before it blocked or reached, and leave every distance unreached.
TEST(RouteGuide, AKeptWorkspaceGivesTheRoutesOfAFreshOne)  // NOLINT(readability-function-cognitive-complexity)
{
  // 20 x 10 m: a wall with a gap across the middle and soft costs in a fixed pattern.
  dbc::Grid grid(80, 40, 0.25, 0.0, 0.0, std::int8_t{0});
  for (int y = 0; y < grid.height(); ++y) {
    for (int x = 0; x < grid.width(); ++x) {
      grid.set(x, y, static_cast<std::int8_t>((3 * x + 7 * y) % 40));
    }
    if (y < 24 || y > 30) {
      grid.set(40, y, 100);
    }
  }
  const auto map = checker(grid);
  dbp::RouteWorkspace workspace;
  struct Query
  {
    Eigen::Vector2d start;
    Eigen::Vector2d goal;
    std::vector<dbp::BlockedDisk> blocked;
  };
  const std::vector<Query> queries{
    {{2.0, 5.0}, {18.0, 5.0}, {}},
    {{2.0, 5.0}, {18.0, 5.0}, {{{10.0, 5.0}, 2.0}}},
    {{18.0, 5.0}, {2.0, 5.0}, {{{1.1, 5.0}, 1.0}}},
    {{2.0, 5.0}, {18.0, 5.0}, {{{18.0, 5.0}, 1.0}}},  // no route
    {{2.0, 5.0}, {18.0, 5.0}, {}},
  };
  for (int pass = 0; pass < 2; ++pass) {
    for (std::size_t q = 0; q < queries.size(); ++q) {
      const Query & query = queries[q];
      const dbp::Route2D fresh = dbp::route_2d(*map, query.start, query.goal, 0.32, 1.0, query.blocked);
      const dbp::Route2D kept = dbp::route_2d(*map, query.start, query.goal, 0.32, 1.0, query.blocked, &workspace);
      EXPECT_EQ(kept.points, fresh.points) << "pass " << pass << ", query " << q;
      EXPECT_TRUE(workspace.touched.empty());
      EXPECT_EQ(
        std::count(workspace.distances.begin(), workspace.distances.end(), std::numeric_limits<std::uint32_t>::max()),
        static_cast<std::ptrdiff_t>(workspace.distances.size()));
    }
  }
}

TEST(RouteGuide, BlockedDisksAreKeptPerGoal)
{
  dbp::RouteBlocks blocks;
  const dbg::Pose2 goal{30.0, 70.0, 1.0};
  EXPECT_TRUE(blocks.for_goal(goal).empty());
  blocks.add(goal, {{{24.0, 12.0}, 2.0}}, 8);
  blocks.add(goal, {{{40.0, 12.0}, 2.0}}, 8);
  ASSERT_EQ(blocks.for_goal(goal).size(), 2U);
  EXPECT_EQ(blocks.for_goal(goal)[1].centre.x(), 40.0);
  EXPECT_EQ(blocks.for_goal({30.0, 70.0, 1.0 + 1e-9}).size(), 2U);  // the same goal
  // A new goal clears them, and they don't come back for the old one.
  EXPECT_TRUE(blocks.for_goal({31.0, 70.0, 1.0}).empty());
  EXPECT_TRUE(blocks.for_goal(goal).empty());
  // Adding for another goal starts over.
  blocks.add(goal, {{{24.0, 12.0}, 2.0}}, 8);
  blocks.add({0.0, 0.0, 0.0}, {{{5.0, 5.0}, 1.0}}, 8);
  ASSERT_EQ(blocks.for_goal({0.0, 0.0, 0.0}).size(), 1U);
  EXPECT_EQ(blocks.for_goal({0.0, 0.0, 0.0})[0].radius, 1.0);
  // At most max_disks: the oldest go first.
  for (int i = 0; i < 5; ++i) {
    blocks.add(goal, {{{1.0 * i, 0.0}, 2.0}, {{1.0 * i, 1.0}, 2.0}}, 4);
  }
  ASSERT_EQ(blocks.for_goal(goal).size(), 4U);
  EXPECT_EQ(blocks.for_goal(goal)[0].centre, (Eigen::Vector2d{3.0, 0.0}));
  EXPECT_EQ(blocks.for_goal(goal)[3].centre, (Eigen::Vector2d{4.0, 1.0}));
  // A new coarse map clears them for every goal and counts the generation on.
  const std::uint64_t generation = blocks.generation();
  blocks.clear();
  EXPECT_TRUE(blocks.for_goal(goal).empty());
  EXPECT_EQ(blocks.generation(), generation + 1);
}

// delivery_bot_core#77: a failed search reports the expanded node closest to the goal; a successful one doesn't.
TEST(RouteGuide, AFailedSearchReportsItsClosestNode)
{
  // Two rooms joined by a 0.7 m corridor with a right-angle turn, which the 2D heuristic passes and the robot doesn't.
  dbc::Grid rooms(160, 160, 0.05, 0.0, 0.0, std::int8_t{100});
  for (int y = 0; y < 160; ++y) {
    for (int x = 0; x < 160; ++x) {
      const double cx = (x + 0.5) * 0.05;
      const double cy = (y + 0.5) * 0.05;
      const bool first = cx > 0.5 && cx < 3.5 && cy > 0.5 && cy < 3.5;
      const bool second = cx > 3.0 && cx < 7.0 && cy > 5.0 && cy < 8.0;
      const bool east = cx >= 3.5 && cx < 5.0 && cy > 1.65 && cy < 2.35;
      const bool north = cx > 4.3 && cx < 5.0 && cy > 1.65 && cy <= 5.0;
      if (first || second || east || north) {
        rooms.set(x, y, 0);
      }
    }
  }
  const auto map = checker(rooms);
  const dbg::Pose2 start{1.2, 2.0, 0.0};
  dbp::HybridAStar planner(map);
  const dbp::PlanResult failed = planner.plan(start, {5.0, 6.5, 0.0});
  ASSERT_EQ(failed.error, dbp::PlanError::kNoPath);
  ASSERT_TRUE(failed.closest.has_value());
  const dbg::Pose2 closest = failed.closest.value_or(start);
  EXPECT_GT(closest.x, start.x + 0.5);  // towards the corridor
  // Deterministic, ties included (the first expanded node wins): a second planner reports the same node.
  dbp::HybridAStar other(map);
  const dbp::PlanResult again = other.plan(start, {5.0, 6.5, 0.0});
  ASSERT_TRUE(again.closest.has_value());
  const dbg::Pose2 same = again.closest.value_or(start);
  EXPECT_EQ(same.x, closest.x);
  EXPECT_EQ(same.y, closest.y);
  EXPECT_EQ(same.yaw, closest.yaw);
  // Found: no closest node.
  const dbp::PlanResult found = planner.plan(start, {2.5, 2.0, 0.0});
  ASSERT_EQ(found.error, dbp::PlanError::kNone);
  EXPECT_FALSE(found.closest.has_value());
}

// After max_reroutes reroutes the plan fails with the disks it blocked: here the long corridor has a gap the robot
// can't pass either.
TEST(RouteGuide, ReroutesEndAfterMaxReroutes)
{
  const TwoCorridors map(true);
  dbp::RouteGuideParams params;
  params.max_reroutes = 1;
  const dbp::GuidedPlan guided = map.plan(params, {});
  EXPECT_EQ(guided.kinematic.error, dbp::PlanError::kNoPath);
  EXPECT_EQ(guided.reroutes, 1U);
  EXPECT_EQ(guided.attempts, 6U);
  ASSERT_EQ(guided.blocked.size(), 1U);  // the bend's; the gap's would only be blocked for another reroute
  EXPECT_LT((guided.blocked[0].centre - Eigen::Vector2d{24.0, 16.37}).norm(), 2.0);
}

TEST(RouteGuide, NoDiskNextToTheStartAndNoDiskAfterATimeout)
{
  // A wall with a 0.5 m gap 2 m ahead of the start on the strip: the fine heuristic is closed there, so the searches
  // expand nothing and fail at the gap, next to the start: nothing is blocked.
  const dbc::Grid coarse = strip(0.25, 200.0, 40.0);
  dbc::Grid fine = strip(0.05, 60.0, 40.0);
  for (int y = 0; y < fine.height(); ++y) {
    const double cy = (y + 0.5) * 0.05;
    if (cy < 19.75 || cy > 20.25) {
      for (int x = 140; x < 144; ++x) {
        fine.set(x, y, 100);
      }
    }
  }
  const auto route_map = checker(dbp::overlay(coarse, fine));
  dbp::HybridAStar window(checker(fine));
  const auto near = dbp::plan_guided(window, *route_map, {5.0, 20.0, 0.0}, {190.0, 21.5, 0.0}, {});
  EXPECT_EQ(near.kinematic.error, dbp::PlanError::kNoPath);
  EXPECT_GE(near.attempts, 1U);
  EXPECT_EQ(near.reroutes, 0U);
  EXPECT_TRUE(near.blocked.empty());

  // A search that runs out of time says nothing about the passage: no disk, no reroute.
  const TwoCorridors map;
  const dbp::GuidedPlan timed_out = map.plan({}, {}, std::chrono::milliseconds(0));
  EXPECT_EQ(timed_out.kinematic.error, dbp::PlanError::kTimeout);
  EXPECT_EQ(timed_out.reroutes, 0U);
  EXPECT_TRUE(timed_out.blocked.empty());
}

TEST(RouteGuide, KeptDisksThatCloseEveryRouteAreDropped)
{
  // The strip has a single route; a kept disk across it closes it: planned again without the kept disks.
  const dbc::Grid coarse = strip(0.25, 200.0, 40.0);
  const dbc::Grid fine = strip(0.05, 60.0, 40.0);
  const auto route_map = checker(dbp::overlay(coarse, fine));
  dbp::HybridAStar window(checker(fine));
  const auto guided =
    dbp::plan_guided(window, *route_map, {5.0, 20.0, 0.0}, {190.0, 21.5, 0.0}, {}, {}, {{{100.0, 20.0}, 3.0}});
  ASSERT_EQ(guided.kinematic.error, dbp::PlanError::kNone);
  EXPECT_TRUE(guided.dropped_kept);
  EXPECT_EQ(guided.reroutes, 0U);
  EXPECT_TRUE(guided.blocked.empty());
  // A kept disk that leaves a route is used, not dropped.
  const auto kept =
    dbp::plan_guided(window, *route_map, {5.0, 20.0, 0.0}, {190.0, 21.5, 0.0}, {}, {}, {{{100.0, 10.0}, 3.0}});
  ASSERT_EQ(kept.kinematic.error, dbp::PlanError::kNone);
  EXPECT_FALSE(kept.dropped_kept);
}
