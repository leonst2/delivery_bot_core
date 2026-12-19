// Route guide for goals outside the costmap window (delivery_bot_core#65, #73): the 2D route on the coarse map, the
// subgoal in the window, Hybrid A* only there.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_collision/footprint.hpp"
#include "delivery_bot_collision/grid.hpp"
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
