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

std::vector<double> run_lengths(const std::vector<dbg::Segment> & segments)
{
  std::vector<double> runs;
  int direction = 0;
  for (const dbg::Segment & seg : segments) {
    if (seg.direction() != direction) {
      runs.push_back(0.0);
      direction = seg.direction();
    }
    runs.back() += std::abs(seg.length);
  }
  return runs;
}

double shortest_run(const dbg::Path & path)
{
  const std::vector<double> runs = run_lengths(path.segments());
  return runs.empty() ? std::numeric_limits<double>::infinity() : *std::min_element(runs.begin(), runs.end());
}

bool has_short_run(const std::vector<dbg::Segment> & segments, double min_run, bool whole_path)
{
  const std::vector<double> runs = run_lengths(segments);
  if (whole_path) {
    double total = 0.0;
    for (const double run : runs) {
      total += run;
    }
    if (total < min_run) {
      return false;
    }
  }
  return std::any_of(runs.begin(), runs.end(), [min_run](double run) { return run < min_run; });
}

bool validate(
  const dbc::CollisionChecker & checker, const dbg::Path & path, double min_turning_radius, double min_run_length)
{
  const double limit = 1.0 / min_turning_radius + 1e-9;
  const bool curvature_ok = std::all_of(
    path.segments().begin(), path.segments().end(),
    [limit](const dbg::Segment & seg) { return std::abs(seg.curvature) <= limit; });
  const bool runs_ok = !(min_run_length > 0.0) || !has_short_run(path.segments(), min_run_length, true);
  return curvature_ok && runs_ok && !checker.path_in_collision(path, {true, true});
}

}  // namespace delivery_bot_planner
