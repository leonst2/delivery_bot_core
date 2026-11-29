#include "delivery_bot_planner/path_metrics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "delivery_bot_planner/resample.hpp"

namespace delivery_bot_planner
{

namespace dbc = delivery_bot_collision;
namespace dbg = delivery_bot_geometry;

PathMetrics measure(const dbc::CollisionChecker & checker, const dbg::Path & path, double resolution)
{
  PathMetrics metrics;
  metrics.length = path.length();
  metrics.cusps = path.cusp_count();
  for (const dbg::Segment & seg : path.segments()) {
    metrics.max_curvature = std::max(metrics.max_curvature, std::abs(seg.curvature));
  }
  metrics.min_clearance = std::numeric_limits<double>::infinity();
  for (const dbg::PathSample & sample : resample(path, resolution)) {
    metrics.min_clearance = std::min(metrics.min_clearance, checker.clearance_lower_bound(sample.pose));
  }
  return metrics;
}

bool validate(const dbc::CollisionChecker & checker, const dbg::Path & path, double min_turning_radius)
{
  const double limit = 1.0 / min_turning_radius + 1e-9;
  const bool curvature_ok = std::all_of(
    path.segments().begin(), path.segments().end(),
    [limit](const dbg::Segment & seg) { return std::abs(seg.curvature) <= limit; });
  return curvature_ok && !checker.path_in_collision(path, {true, true});
}

}  // namespace delivery_bot_planner
