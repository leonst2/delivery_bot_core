// Quality figures and the final validation of planned paths (delivery_bot_core#18).

#ifndef DELIVERY_BOT_PLANNER_PATH_METRICS_HPP_
#define DELIVERY_BOT_PLANNER_PATH_METRICS_HPP_

#include <cstddef>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_geometry/path.hpp"

namespace delivery_bot_planner
{

struct PathMetrics
{
  double length{0.0};         // m, travelled arc length
  double max_curvature{0.0};  // 1/m, max |steering curvature| over the segments
  double min_clearance{0.0};  // m, lower bound of the footprint's distance to the nearest obstacle along the path
  std::size_t cusps{0};       // direction changes
};

/// The metrics of `path`; the clearance is the minimum of CollisionChecker::clearance_lower_bound over the poses of
/// resample(path, resolution).
PathMetrics measure(
  const delivery_bot_collision::CollisionChecker & checker, const delivery_bot_geometry::Path & path,
  double resolution = 0.05);

/// Is `path` drivable: no segment tighter than `min_turning_radius` (1e-9 tolerance) and collision-free by the
/// conservative swept check, refined at both ends?
bool validate(
  const delivery_bot_collision::CollisionChecker & checker, const delivery_bot_geometry::Path & path,
  double min_turning_radius);

}  // namespace delivery_bot_planner

#endif  // DELIVERY_BOT_PLANNER_PATH_METRICS_HPP_
