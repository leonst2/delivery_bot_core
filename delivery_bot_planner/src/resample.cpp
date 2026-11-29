#include "delivery_bot_planner/resample.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace delivery_bot_planner
{

namespace dbg = delivery_bot_geometry;

namespace
{

// Samples the run of segments [first, last) uniformly and appends them, both ends included.
void sample_run(
  const dbg::Path & path, std::size_t first, std::size_t last, double resolution, std::vector<dbg::PathSample> & out)
{
  const double run_start = path.segment_start_s(first);
  const double run_end = path.segment_start_s(last);
  const double length = run_end - run_start;
  const auto steps = static_cast<std::size_t>(std::max(1.0, std::ceil(length / resolution - 1e-9)));
  std::size_t i = first;
  for (std::size_t k = 0; k <= steps; ++k) {
    // The last sample is exactly the run's end, not run_start + length * steps / steps.
    const double s = k == steps ? run_end : run_start + length * static_cast<double>(k) / static_cast<double>(steps);
    while (i + 1 < last && path.segment_start_s(i + 1) <= s) {
      ++i;
    }
    const dbg::Segment & seg = path.segments()[i];
    const dbg::Pose2 pose =
      k == steps
        ? path.segment_start_pose(last)
        : dbg::advance(path.segment_start_pose(i), seg.curvature, seg.direction() * (s - path.segment_start_s(i)));
    out.push_back({s, pose, seg.curvature, seg.direction()});
  }
}

}  // namespace

std::vector<dbg::PathSample> resample(const dbg::Path & path, double resolution)
{
  if (!(resolution > 0.0)) {
    throw std::invalid_argument("resample: resolution must be > 0");
  }
  std::vector<dbg::PathSample> out;
  const auto & segments = path.segments();
  if (segments.empty()) {
    out.push_back({0.0, path.start(), 0.0, 1});
    return out;
  }
  std::size_t first = 0;
  for (std::size_t i = 1; i <= segments.size(); ++i) {
    if (i == segments.size() || segments[i].direction() != segments[first].direction()) {
      sample_run(path, first, i, resolution, out);
      first = i;
    }
  }
  return out;
}

}  // namespace delivery_bot_planner
