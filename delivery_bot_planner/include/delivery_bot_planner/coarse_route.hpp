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
//
// Even that copies the whole coarse grid and distance field per plan (about 0.3 s for augsburg_oldtown, 8000 x 7200
// cells), so the route guide reads them through a RouteMap instead: the coarse checker plus a patch that holds only
// the cells the window changes. A plan then costs in proportion to the window and the route, not to the map.

#ifndef DELIVERY_BOT_PLANNER_COARSE_ROUTE_HPP_
#define DELIVERY_BOT_PLANNER_COARSE_ROUTE_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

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

/// overlay(coarse.grid(), fine) and the capped distances of overlay_checker(coarse, fine, cap), without a copy of the
/// coarse map: outside a patch (the overlaid cells and every cell within cap of them) cost() and distance() read
/// `coarse`, inside it the patch's own cells. It keeps a reference to `coarse`, which must outlive it and come from
/// coarse_checker with the same `cap`.
class RouteMap
{
public:
  /// The patch rectangle [x0, x1) x [y0, y1) in cells of the coarse grid (empty: no patch).
  struct Rect
  {
    int x0{0};
    int y0{0};
    int x1{0};
    int y1{0};
    [[nodiscard]] bool empty() const { return x1 <= x0 || y1 <= y0; }
    [[nodiscard]] bool contains(int x, int y) const { return x >= x0 && x < x1 && y >= y0 && y < y1; }
  };

  /// `checker` as it is, without a patch (a map without a window, tests).
  RouteMap(const delivery_bot_collision::CollisionChecker & checker);  // NOLINT(google-explicit-constructor)
  /// `coarse` with `fine` laid over it. A `fine` that doesn't nest in the coarse grid adds no patch.
  RouteMap(
    const delivery_bot_collision::CollisionChecker & coarse, const delivery_bot_collision::Grid & fine, double cap);

  /// The coarse grid, for its geometry only: its cells are the costs without the window (use cost()).
  [[nodiscard]] const delivery_bot_collision::Grid & geometry() const { return base_->grid(); }
  [[nodiscard]] const delivery_bot_collision::Footprint & footprint() const { return base_->footprint(); }
  [[nodiscard]] const Rect & patch() const { return patch_; }
  /// The overlaid cost (-1 unknown, else 0..100) and capped distance (m) of the cell at `index` of the coarse grid.
  [[nodiscard]] std::int8_t cost(std::size_t index) const;
  [[nodiscard]] double distance(std::size_t index) const;

private:
  [[nodiscard]] std::size_t patch_index(std::size_t index) const;  // kOutside if not in the patch

  const delivery_bot_collision::CollisionChecker * base_;
  Rect patch_;
  std::vector<std::int8_t> costs_;  // the patch's cells, row by row
  std::vector<double> distances_;
};

/// The checker of overlay(coarse.grid(), fine), same footprint and parameters as `coarse`, which must come from
/// coarse_checker with the same `cap`. Its distance field is again min(exact distance, cap) in every cell, but only
/// the cells within cap of the overlaid cells are recomputed (on a crop of the grid); the rest is copied.
delivery_bot_collision::CollisionChecker overlay_checker(
  const delivery_bot_collision::CollisionChecker & coarse, const delivery_bot_collision::Grid & fine, double cap);

}  // namespace delivery_bot_planner

#endif  // DELIVERY_BOT_PLANNER_COARSE_ROUTE_HPP_
