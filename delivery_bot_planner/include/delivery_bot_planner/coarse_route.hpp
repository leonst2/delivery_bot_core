// Route search on a chunked map (delivery_bot_core#73).
//
// A chunked map publishes the 5 cm grid only as a window around the robot (/map, hence /costmap/global) and the whole
// area at 0.25 m (/map/coarse). A route to a goal outside the window is searched on the coarse map's costs with the
// fine costmap window laid over them, max-downsampled, so obstacles the robot sees nearby still count. The search
// lattice is 0.25 m either way.
//
// The checker of a large coarse map (6000 x 4800 cells for augsburg_large) takes over a second to build, mostly for its
// distance field, which a plan can't afford. So the node builds the coarse checker once per coarse map, with its
// distances capped at a little more than any check reads (coarse_distance_cap), and a plan recomputes them only around
// the window (overlay_checker): with the cap, the window can't change a distance farther away than that.

#ifndef DELIVERY_BOT_PLANNER_COARSE_ROUTE_HPP_
#define DELIVERY_BOT_PLANNER_COARSE_ROUTE_HPP_

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_collision/footprint.hpp"
#include "delivery_bot_collision/grid.hpp"
#include "delivery_bot_costmap/costmap2d.hpp"

namespace delivery_bot_planner
{

/// The static costs of the coarse map, as the costmap computes them for /map: obstacles lethal (100), inflation as a
/// soft gradient, unknown stays unknown. With `zones` (/map/zones/coarse, delivery_bot_core#65; the coarse map's
/// geometry, else std::invalid_argument), cells of a zone outside `params.zones_allowed` are lethal before the
/// inflation, as in the costmap.
delivery_bot_collision::Grid coarse_costs(
  const delivery_bot_collision::Grid & coarse_map, const delivery_bot_costmap::CostmapParams & params,
  const delivery_bot_collision::Grid * zones = nullptr);

/// `coarse` with every cell that lies entirely inside `fine` replaced by its fine cells: lethal (100) if any is,
/// else unknown if any is, else their highest cost. Cells partly or not covered keep their coarse value. `fine`'s
/// cells must nest in the coarse cells (resolution ratio a whole number, origins on the coarse cell boundaries);
/// otherwise `coarse` is returned unchanged.
delivery_bot_collision::Grid overlay(
  const delivery_bot_collision::Grid & coarse, const delivery_bot_collision::Grid & fine);

/// True if `fine` nests in `coarse` as overlay() needs it.
bool nests(const delivery_bot_collision::Grid & coarse, const delivery_bot_collision::Grid & fine);

/// The distance cap of coarse_checker (m): more than every distance the checks of `footprint` compare with (the
/// inscribed radius of the 2D route and the heuristic, the cover circles of the padded sweep footprints plus their
/// slack), so capping changes no check, and the fast path stays usable.
double coarse_distance_cap(
  const delivery_bot_collision::Footprint & footprint, const delivery_bot_collision::CheckerParams & params,
  double resolution);

/// A checker on `costs` whose distance field is min(exact distance, cap) in every cell.
delivery_bot_collision::CollisionChecker coarse_checker(
  delivery_bot_collision::Grid costs, delivery_bot_collision::Footprint footprint,
  const delivery_bot_collision::CheckerParams & params, double cap);

/// The checker of overlay(coarse.grid(), fine), same footprint and parameters as `coarse`, which must come from
/// coarse_checker with the same `cap`. Its distance field is again min(exact distance, cap) in every cell, but only
/// the cells within cap of the overlaid cells are recomputed (on a crop of the grid); the rest is copied.
delivery_bot_collision::CollisionChecker overlay_checker(
  const delivery_bot_collision::CollisionChecker & coarse, const delivery_bot_collision::Grid & fine, double cap);

}  // namespace delivery_bot_planner

#endif  // DELIVERY_BOT_PLANNER_COARSE_ROUTE_HPP_
