// Route guide for goals outside the costmap window (delivery_bot_core#65, #73).
//
// A kinematic search over the whole coarse map gets trapped by hard zones (narrow sidewalks, jogs at side-street
// mouths) far from the robot, which the 2D heuristic doesn't see. So the coarse map only gives a 2D route: an
// 8-connected Dijkstra from the goal for the footprint centroid, its cost the length weighted with the cell costs as
// the planner weights them. Hybrid A* then runs only in the fine window, from the start to a subgoal on that route
// near the window edge, and the rest of the route is appended as poses without kinematics. The robot moves only one
// step per plan, so it only ever drives the kinematic part; the node re-plans before that part runs out.
//
// The 2D route only knows the footprint clearance, not the turning radius. If Hybrid A* can't reach any subgoal, the
// route goes through a passage the robot can't drive (a tight bend, a jog): plan_guided blocks a disk around it and
// routes again (delivery_bot_core#77). The node keeps the blocked disks per goal, so later plans avoid it too.

#ifndef DELIVERY_BOT_PLANNER_ROUTE_GUIDE_HPP_
#define DELIVERY_BOT_PLANNER_ROUTE_GUIDE_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_geometry/se2.hpp"
#include "delivery_bot_planner/coarse_route.hpp"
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
  int max_reroutes{2};               // every subgoal failed: route around the failing passage this many times at most
  double block_radius{2.0};          // m, the disk of route cells blocked around it (at least a route cell diagonal)
  int max_blocked{8};                // the node keeps at most this many disks per goal (the oldest go first)
};

/// Route cells closed for the footprint centroid: every cell whose centre is within `radius` of `centre`.
struct BlockedDisk
{
  Eigen::Vector2d centre{0.0, 0.0};
  double radius{0.0};
};

/// The disks blocked for one goal (kept by the node): a new goal or a new coarse map clears them.
class RouteBlocks
{
public:
  /// The disks for `goal` (equal within 1e-6, as the reuse check compares goals); clears them for another goal.
  const std::vector<BlockedDisk> & for_goal(const delivery_bot_geometry::Pose2 & goal);
  /// Adds disks for `goal` (starts over if it is another goal) and keeps the newest `max_disks` of them.
  void add(const delivery_bot_geometry::Pose2 & goal, const std::vector<BlockedDisk> & disks, std::size_t max_disks);
  /// The disks kept (for the last goal asked for).
  [[nodiscard]] const std::vector<BlockedDisk> & disks() const { return disks_; }
  /// Drops all disks (they belong to the coarse map they were found on) and counts a generation on.
  void clear();
  /// Counted on by clear(): disks found before it must not be added after it.
  [[nodiscard]] std::uint64_t generation() const { return generation_; }

private:
  std::optional<delivery_bot_geometry::Pose2> goal_;
  std::vector<BlockedDisk> disks_;
  std::uint64_t generation_{0};
};

/// A 2D route of the footprint centroid, from the start's cell to the goal's (both ends exact).
struct Route2D
{
  std::vector<Eigen::Vector2d> points;  // empty: the goal is unreachable
  [[nodiscard]] double length() const;
};

/// Scratch memory of route_2d, kept between calls (the planner node holds one): a distance per coarse cell, all
/// unreached between calls, and the cells a call changed, which it resets before it returns. A fresh distance per cell
/// would cost more than the search on a large coarse map (about 0.3 s for 8000 x 7200 cells). One route at a time.
struct RouteWorkspace
{
  std::vector<std::uint32_t> distances;
  std::vector<std::size_t> touched;
};

/// The cheapest 8-connected route on the map's grid from `start` to `goal` (centroid positions). Cells closer to
/// an obstacle than `clearance` minus half a cell diagonal are blocked, as in DistanceHeuristic; a step costs its
/// length times (1 + cost_weight × mean cell cost / 100), so the route keeps to the middle of inflated corridors.
/// Cells in a `blocked` disk are closed too (the start's cell stays open). Deterministic: A* with Dial's buckets on
/// integer costs (an octile heuristic) and fixed neighbour order, and the descent from the start takes the first
/// cheapest neighbour. With a `workspace` only the cells the search reaches are touched, so on a large coarse map it
/// stays well inside a plan's time limit; without one it allocates a distance per cell. The route doesn't depend on
/// the workspace.
Route2D route_2d(
  const RouteMap & map, const Eigen::Vector2d & start, const Eigen::Vector2d & goal, double clearance,
  double cost_weight, const std::vector<BlockedDisk> & blocked = {}, RouteWorkspace * workspace = nullptr);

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
  bool route_in_window{false};       // the 2D route never leaves the window: no subgoal (kinematic.error kNoPath)
  std::size_t reroutes{0};           // routes recomputed around a failing passage
  std::vector<BlockedDisk> blocked;  // the disks this plan added (one per reroute), not the ones passed in
  bool dropped_kept{false};          // the disks passed in closed every route: planned without them
};

/// Plans to a goal outside `fine`'s window (or one the fine search couldn't reach in it): the 2D route on `route_map`
/// (the coarse costs with the window laid over them), a subgoal on it inside the window (the farthest route point at
/// least `window_margin`, at most a quarter of the window's smaller side, inside the window edge, before the route
/// first leaves the window, with a collision-free pose on the fine map; walked back cell by cell), and Hybrid A* on
/// `fine` from `start` to it. A failed fine search is retried `retry_step` m further back, `attempts` times in all.
/// If every attempt ends in kNoPath, the route goes through a passage the robot can't drive: a `block_radius` disk
/// (at least a cell diagonal of `route_map`) is blocked around the first route point past the farthest one a search
/// came closest to (PlanResult::closest; if it expanded nothing, the first route point the fine heuristic closes, else
/// its subgoal) and the route is computed again,
/// `max_reroutes` times at most; a deadline or cancel before a reroute ends the plan (kTimeout, kCancelled). No disk is
/// blocked near the start or the goal (within the radius of either). `blocked` are the disks blocked before (the
/// node's, per goal); if they close every route, it plans once more without them (`dropped_kept`). kinematic.expanded
/// sums all fine searches. kNoPath if the route doesn't exist, has no usable subgoal or every attempt of the last
/// route fails. `workspace` goes to route_2d.
GuidedPlan plan_guided(
  HybridAStar & fine, const RouteMap & route_map, const delivery_bot_geometry::Pose2 & start,
  const delivery_bot_geometry::Pose2 & goal, const RouteGuideParams & params, const PlanLimits & limits = {},
  const std::vector<BlockedDisk> & blocked = {}, RouteWorkspace * workspace = nullptr);

}  // namespace delivery_bot_planner

#endif  // DELIVERY_BOT_PLANNER_ROUTE_GUIDE_HPP_
