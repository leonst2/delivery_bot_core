// Quality figures and the final validation of planned paths (delivery_bot_core#18).

#ifndef DELIVERY_BOT_PLANNER_PATH_METRICS_HPP_
#define DELIVERY_BOT_PLANNER_PATH_METRICS_HPP_

#include <cstddef>
#include <vector>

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

/// Lengths (m) of the direction runs of `segments`, in order: a run ends where the driving direction changes.
std::vector<double> run_lengths(const std::vector<delivery_bot_geometry::Segment> & segments);

/// Length (m) of the shortest direction run of `path`; +infinity for an empty path.
double shortest_run(const delivery_bot_geometry::Path & path);

/// Is a direction run of `segments` shorter than `min_run`? With `whole_path`, a list that is shorter than `min_run`
/// in total is fine: a goal that close needs no longer run. Without it, the list is a piece of a longer path.
bool has_short_run(const std::vector<delivery_bot_geometry::Segment> & segments, double min_run, bool whole_path);

/// Is `path` drivable: no segment tighter than `min_turning_radius` (1e-9 tolerance), no direction run shorter than
/// `min_run_length` (see has_short_run; 0 = not checked), and collision-free by the conservative swept check, refined
/// at both ends?
bool validate(
  const delivery_bot_collision::CollisionChecker & checker, const delivery_bot_geometry::Path & path,
  double min_turning_radius, double min_run_length = 0.0);

}  // namespace delivery_bot_planner

#endif  // DELIVERY_BOT_PLANNER_PATH_METRICS_HPP_
