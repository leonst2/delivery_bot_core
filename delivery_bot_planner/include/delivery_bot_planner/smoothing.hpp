// Path smoothing by analytic shortcuts (delivery_bot_core#18).
//
// The Hybrid-A* path is a chain of 0.5 m primitives and Reeds-Shepp curves that zig-zags on the search lattice. The
// smoother replaces stretches of it by the shortest Reeds-Shepp curve (Dubins without reverse) between two of its
// waypoints (segment boundaries) whenever that is cheaper by the planner's own cost and collision-free. The curves
// have curvature exactly +-1/R_min or 0, so the limit holds exactly, the result is still a path of constant-curvature
// segments, and the start and end poses never move.

#ifndef DELIVERY_BOT_PLANNER_SMOOTHING_HPP_
#define DELIVERY_BOT_PLANNER_SMOOTHING_HPP_

#include <cstddef>

#include "delivery_bot_geometry/path.hpp"
#include "delivery_bot_planner/hybrid_astar.hpp"

namespace delivery_bot_planner
{

struct SmoothParams
{
  std::size_t window{24};  // a shortcut spans at most this many segments (24 primitives = 12 m)
  int passes{3};           // full passes over the path; stops early when a pass changes nothing
  double min_gain{1e-6};   // a shortcut must lower the cost by more than this
};

/// The smoothed path. Deterministic: from each waypoint the farthest acceptable shortcut wins, scanning from the
/// window's end backwards. A shortcut is acceptable if it lowers HybridAStar::path_cost (including the penalties at
/// both junctions) by more than min_gain and passes the conservative swept check, refined where the path starts and
/// ends (as in the search). Throws std::invalid_argument for window < 2 or passes < 0.
delivery_bot_geometry::Path smooth(
  const HybridAStar & planner, const delivery_bot_geometry::Path & path, const SmoothParams & params = {});

}  // namespace delivery_bot_planner

#endif  // DELIVERY_BOT_PLANNER_SMOOTHING_HPP_
