// Route guide for goals outside the costmap window (delivery_bot_core#65, #73).
//
// A kinematic search over the whole coarse map gets trapped by hard zones (narrow sidewalks, jogs at side-street
// mouths) far from the robot, which the 2D heuristic doesn't see. So the coarse map only gives a 2D route: an
// 8-connected Dijkstra from the goal for the footprint centroid, its cost the length weighted with the cell costs as
// the planner weights them. Hybrid A* then runs only in the fine window, from the start to a subgoal on that route
// near the window edge, and the rest of the route is appended as poses without kinematics. The robot moves only one
// step per plan, so it only ever drives the kinematic part; the node re-plans before that part runs out.

#ifndef DELIVERY_BOT_PLANNER_ROUTE_GUIDE_HPP_
#define DELIVERY_BOT_PLANNER_ROUTE_GUIDE_HPP_

#include <cstddef>
#include <vector>

#include <Eigen/Core>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_geometry/se2.hpp"
#include "delivery_bot_planner/hybrid_astar.hpp"

namespace delivery_bot_planner
{

struct RouteGuideParams
{
  bool enabled{true};
  double window_margin{10.0};        // m, the subgoal lies at least this far inside the window edge (see plan_guided)
  double min_kinematic_ahead{20.0};  // m, a kept route needs this much kinematic path ahead of the robot (the node)
  double min_subgoal_distance{5.0};  // m along the route from the start: no subgoal closer (the reuse check window)
  double heading_window{2.0};        // m, a route pose's heading is the direction over this stretch of the route
  double retry_step{5.0};            // m, a failed subgoal is retried this far back along the route ...
  int attempts{3};                   // ... this many subgoals in all
};

/// A 2D route of the footprint centroid, from the start's cell to the goal's (both ends exact).
struct Route2D
{
  std::vector<Eigen::Vector2d> points;  // empty: the goal is unreachable
  [[nodiscard]] double length() const;
};

/// The cheapest 8-connected route on the checker's grid from `start` to `goal` (centroid positions). Cells closer to
/// an obstacle than `clearance` minus half a cell diagonal are blocked, as in DistanceHeuristic; a step costs its
/// length times (1 + cost_weight × mean cell cost / 100), so the route keeps to the middle of inflated corridors.
/// Deterministic: Dial's algorithm with integer costs and fixed neighbour order, and the descent from the start takes
/// the first cheapest neighbour.
Route2D route_2d(
  const delivery_bot_collision::CollisionChecker & checker, const Eigen::Vector2d & start, const Eigen::Vector2d & goal,
  double clearance, double cost_weight);

/// The robot poses along a centroid route: heading = route direction over `heading_window`, base_link placed so that
/// the footprint centroid (`centre`, in base_link) lies on the route.
std::vector<delivery_bot_geometry::Pose2> route_poses(
  const Route2D & route, const Eigen::Vector2d & centre, double heading_window);

struct GuidedPlan
{
  PlanResult kinematic;  // from the start to the subgoal on the fine window (error: of the whole plan)
  delivery_bot_geometry::Pose2 subgoal;
  std::vector<delivery_bot_geometry::Pose2> route;  // after the subgoal, ending exactly on the goal; no kinematics
  std::size_t attempts{0};                          // fine searches run
  bool route_in_window{false};  // the 2D route never leaves the window: no subgoal (kinematic.error kNoPath)
};

/// Plans to a goal outside `fine`'s window (or one the fine search couldn't reach in it): the 2D route on `route_map`
/// (the coarse costs with the window laid over them), a subgoal on it inside the window (the farthest route point at
/// least `window_margin`, at most a quarter of the window's smaller side, inside the window edge, before the route
/// first leaves the window, with a collision-free pose on the fine map; walked back cell by cell), and Hybrid A* on
/// `fine` from `start` to it. A failed fine search is retried `retry_step` m further back, `attempts` times in all.
/// kNoPath if the route doesn't exist, has no usable subgoal or every attempt fails.
GuidedPlan plan_guided(
  HybridAStar & fine, const delivery_bot_collision::CollisionChecker & route_map,
  const delivery_bot_geometry::Pose2 & start, const delivery_bot_geometry::Pose2 & goal,
  const RouteGuideParams & params, const PlanLimits & limits = {});

}  // namespace delivery_bot_planner

#endif  // DELIVERY_BOT_PLANNER_ROUTE_GUIDE_HPP_
