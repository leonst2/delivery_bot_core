// Layered costmap (delivery_bot_core#14): a global costmap over the whole static map and rolling local windows.
//
// ROS-free, so the planner and the controller can use it in-process and the tests need no node. The static layer and
// its inflation are computed once per map and cached; an update copies the cache and re-inflates only the region the
// observation and the tracks can reach (inflation of a union of obstacles is the maximum of their inflations, so this
// is exact). An update therefore costs the size of the observation window, not the size of the map.

#ifndef DELIVERY_BOT_COSTMAP_COSTMAP2D_HPP_
#define DELIVERY_BOT_COSTMAP_COSTMAP2D_HPP_

#include <vector>

#include "delivery_bot_collision/grid.hpp"
#include "delivery_bot_collision/inflation.hpp"
#include "delivery_bot_costmap/layers.hpp"

namespace delivery_bot_costmap
{

struct CostmapParams
{
  int occupied_threshold{65};    // map and occupancy values >= this are obstacles
  double inflation_radius{1.0};  // m, inflation cost reaches 0 here
  double inflation_decay{3.0};   // 1/m
  PredictionParams prediction;
  std::vector<int> zones_allowed{kDefaultAllowedZones};  // zone codes the robot may drive on (delivery_bot_core#65)
  ZoneClearanceParams zone_clearance;                    // soft band next to forbidden zones (delivery_bot_core#85)

  /// The inflation parameters: inscribed radius 0, so only obstacle cells themselves are lethal.
  [[nodiscard]] delivery_bot_collision::InflationParams inflation() const;
  /// Throws std::invalid_argument for invalid values.
  void validate() const;
};

/// A cell-aligned square window of `size` (m) around (center_x, center_y), cut out of `grid`. Its origin lies on the
/// grid's cell boundaries, so every cell is an exact copy; cells outside the grid are unknown.
Grid window(const Grid & grid, double center_x, double center_y, double size);

class Costmap2D
{
public:
  /// Throws std::invalid_argument for invalid parameters.
  explicit Costmap2D(CostmapParams params = {});

  /// Sets the static map (replaces the previous one and its cache). Clears the master grid to the static costs.
  /// With `zones` (the zone layer, same geometry as `map`, else std::invalid_argument), cells of a zone outside
  /// `zones_allowed` are lethal before the inflation (apply_zones), and the zone clearance band
  /// (apply_zone_clearance) is added after it; both are part of the cached static costs.
  void set_static_map(const Grid & map, const Grid * zones = nullptr);
  [[nodiscard]] bool has_map() const { return has_map_; }

  /// Rebuilds the master grid from the static cache, the observation (nullptr: none) and the tracks.
  void update(const Grid * observation, const std::vector<Track> & tracks);

  /// The global costmap (static costs until the first update). Empty without a map.
  [[nodiscard]] const Grid & global() const { return master_; }
  /// The static layer with its inflation.
  [[nodiscard]] const Grid & static_costs() const { return static_costs_; }
  /// A local window of the global costmap around (x, y).
  [[nodiscard]] Grid local(double x, double y, double size) const { return window(master_, x, y, size); }

  [[nodiscard]] const CostmapParams & params() const { return params_; }

private:
  CostmapParams params_;
  bool has_map_{false};
  Grid static_costs_;  // static layer + its inflation
  Grid master_;
};

/// Inflation costs of `obstacles` (cells == 100 are obstacles, everything else counts as free), without -1. Exposed
/// for tests: the reference the cached, regional update must match.
std::vector<std::int8_t> inflate_lethal(const Grid & obstacles, const delivery_bot_collision::InflationParams & params);

}  // namespace delivery_bot_costmap

#endif  // DELIVERY_BOT_COSTMAP_COSTMAP2D_HPP_
