// Starts on forbidden zone cells (delivery_bot_core#65, #66).
//
// The costmap makes forbidden zones lethal, and paths along a zone border may graze it with the padded footprint.
// After a step with a few centimetres of tracking error the padded footprint then overlaps zone cells, the start is
// in collision and every replan from there fails. Such a start is escaped instead: for that one search the forbidden
// zone cells under its footprint grown by a small band are exempt. The band lets the robot leave a border it lies
// along (every motion along it touches new cells of the same row); the executive's step check exempts the same cells
// (zones.escape_band). A start on any other obstacle cell, or reaching outside the map, stays invalid.

#ifndef DELIVERY_BOT_PLANNER_START_ESCAPE_HPP_
#define DELIVERY_BOT_PLANNER_START_ESCAPE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_collision/grid.hpp"
#include "delivery_bot_geometry/se2.hpp"

namespace delivery_bot_planner
{

/// What the footprint at a start pose collides with, split by the zone layer.
struct StartContact
{
  std::vector<delivery_bot_collision::CellIndex> zone_cells;      // obstacle cells in a forbidden zone
  std::vector<delivery_bot_collision::CellIndex> obstacle_cells;  // every other obstacle cell
  bool outside{false};                                            // the footprint reaches outside the map

  [[nodiscard]] bool in_collision() const { return !zone_cells.empty() || !obstacle_cells.empty() || outside; }
  /// Only forbidden zone cells: the search may leave them.
  [[nodiscard]] bool escapable() const { return !zone_cells.empty() && obstacle_cells.empty() && !outside; }
};

/// Is `code` a zone the robot may not drive on: neither "no data" (0) nor in `allowed`?
[[nodiscard]] bool forbidden_zone(int code, const std::vector<int> & allowed);

/// The obstacle cells under the checker's footprint at `start`, row by row. A cell is a zone cell if `zones` (the
/// zone layer, the checker's grid geometry, else ignored; nullptr: none) marks it as a forbidden zone.
[[nodiscard]] StartContact classify_start(
  const delivery_bot_collision::CollisionChecker & checker, const delivery_bot_geometry::Pose2 & start,
  const delivery_bot_collision::Grid * zones, const std::vector<int> & allowed);

/// The forbidden zone cells under the checker's footprint at `start` grown by `band` (m), row by row: what an escape
/// from `start` exempts. Empty without a zone layer of the checker's geometry.
[[nodiscard]] std::vector<delivery_bot_collision::CellIndex> escape_cells(
  const delivery_bot_collision::CollisionChecker & checker, const delivery_bot_geometry::Pose2 & start,
  const delivery_bot_collision::Grid * zones, const std::vector<int> & allowed, double band);

/// A checker on the same grid and footprint, with `cells` lowered to the highest cost below the obstacle threshold:
/// the search may leave them, but they stay expensive.
[[nodiscard]] std::shared_ptr<const delivery_bot_collision::CollisionChecker> exempt_cells(
  const delivery_bot_collision::CollisionChecker & checker,
  const std::vector<delivery_bot_collision::CellIndex> & cells);

/// One line for the log: how many cells of which kind, the first of each with its centre, cost and zone code.
[[nodiscard]] std::string describe(
  const StartContact & contact, const delivery_bot_collision::Grid & costs,
  const delivery_bot_collision::Grid * zones);

}  // namespace delivery_bot_planner

#endif  // DELIVERY_BOT_PLANNER_START_ESCAPE_HPP_
