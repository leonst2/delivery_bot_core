// Route search on a chunked map (delivery_bot_core#73).
//
// A chunked map publishes the 5 cm grid only as a window around the robot (/map, hence /costmap/global) and the whole
// area at 0.25 m (/map/coarse). A route to a goal outside the window is searched on the coarse map's costs with the
// fine costmap window laid over them, max-downsampled, so obstacles the robot sees nearby still count. The search
// lattice is 0.25 m either way.

#ifndef DELIVERY_BOT_PLANNER_COARSE_ROUTE_HPP_
#define DELIVERY_BOT_PLANNER_COARSE_ROUTE_HPP_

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

}  // namespace delivery_bot_planner

#endif  // DELIVERY_BOT_PLANNER_COARSE_ROUTE_HPP_
