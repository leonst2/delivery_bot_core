#include "delivery_bot_planner/smoothing.hpp"

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <vector>

#include "delivery_bot_geometry/dubins.hpp"
#include "delivery_bot_geometry/reeds_shepp.hpp"

namespace delivery_bot_planner
{

namespace dbg = delivery_bot_geometry;

namespace
{

// Direction and curvature of the motion before a segment, for the junction penalties (direction 0 = none).
struct Previous
{
  int direction{0};
  double curvature{0.0};

  static Previous of(const std::vector<dbg::Segment> & segments)
  {
    return segments.empty() ? Previous{} : Previous{segments.back().direction(), segments.back().curvature};
  }
};

class Smoother
{
public:
  Smoother(const HybridAStar & planner, const SmoothParams & params)
  : planner_(planner),
    params_(params),
    radius_(planner.params().motion.min_turning_radius),
    reverse_(planner.params().motion.allow_reverse)
  {
  }

  // One pass; `changed` tells whether any shortcut was taken.
  dbg::Path pass(const dbg::Path & path, bool & changed) const
  {
    const auto & segments = path.segments();
    const std::size_t n = segments.size();
    // prefix[k]: cost of the original segments [0, k), each after its original predecessor.
    std::vector<double> prefix(n + 1, 0.0);
    for (std::size_t k = 0; k < n; ++k) {
      const Previous before = k == 0 ? Previous{} : Previous{segments[k - 1].direction(), segments[k - 1].curvature};
      prefix[k + 1] =
        prefix[k] + planner_.segment_cost(path.segment_start_pose(k), segments[k], before.direction, before.curvature);
    }

    std::vector<dbg::Segment> out;
    dbg::Pose2 pose = path.start();
    std::size_t i = 0;
    while (i < n) {
      const std::size_t j = shortcut(path, prefix, out, pose, i);
      if (j > i) {
        changed = true;
        i = j;
        continue;
      }
      out.push_back(segments[i]);
      pose = dbg::advance(pose, segments[i].curvature, segments[i].length);
      ++i;
    }
    return {path.start(), std::move(out)};
  }

private:
  // Tries the shortcuts from waypoint i (reached at `pose` after `out`), farthest first. Appends the first acceptable
  // one to `out`, moves `pose` to its end and returns the waypoint it ends at; returns i if there is none.
  std::size_t shortcut(
    const dbg::Path & path, const std::vector<double> & prefix, std::vector<dbg::Segment> & out, dbg::Pose2 & pose,
    std::size_t i) const
  {
    const auto & segments = path.segments();
    const std::size_t n = segments.size();
    const Previous before = Previous::of(out);
    const double first = planner_.segment_cost(pose, segments[i], before.direction, before.curvature);
    for (std::size_t j = std::min(n, i + params_.window); j >= i + 2; --j) {
      const dbg::Pose2 & target = path.segment_start_pose(j);
      // What the stretch [i, j) costs now, including the junction into segment j.
      const double after =
        j < n ? planner_.segment_cost(target, segments[j], segments[j - 1].direction(), segments[j - 1].curvature)
              : 0.0;
      const double old_cost = first + (prefix[j] - prefix[i + 1]) + after;
      // Every cost term is >= 0 and the length counts at least once, so the curve's length bounds its cost from
      // below: skip without building the curve.
      const double bound = reverse_ ? dbg::reeds_shepp_length(pose, target, radius_)
                                    : dbg::dubins_shortest(pose, target, radius_).path.length();
      if (bound >= old_cost - params_.min_gain) {
        continue;
      }
      const dbg::Path curve = reverse_ ? dbg::reeds_shepp_shortest(pose, target, radius_).path
                                       : dbg::dubins_shortest(pose, target, radius_).path;
      const double new_cost =
        cost_after(curve, before) + (j < n ? planner_.segment_cost(
                                               curve.end(), segments[j], Previous::of(curve.segments()).direction,
                                               Previous::of(curve.segments()).curvature)
                                           : 0.0);
      if (new_cost >= old_cost - params_.min_gain) {
        continue;
      }
      if (planner_.checker().path_in_collision(curve, {i == 0, j == n})) {
        continue;
      }
      out.insert(out.end(), curve.segments().begin(), curve.segments().end());
      pose = curve.end();
      return j;
    }
    return i;
  }

  // Cost of `curve` driven after the motion `before`.
  [[nodiscard]] double cost_after(const dbg::Path & curve, const Previous & before) const
  {
    double cost = 0.0;
    Previous previous = before;
    for (std::size_t k = 0; k < curve.segments().size(); ++k) {
      const dbg::Segment & seg = curve.segments()[k];
      cost += planner_.segment_cost(curve.segment_start_pose(k), seg, previous.direction, previous.curvature);
      previous = {seg.direction(), seg.curvature};
    }
    return cost;
  }

  const HybridAStar & planner_;
  SmoothParams params_;
  double radius_;
  bool reverse_;
};

}  // namespace

dbg::Path smooth(const HybridAStar & planner, const dbg::Path & path, const SmoothParams & params)
{
  if (params.window < 2 || params.passes < 0) {
    throw std::invalid_argument("smooth: window must be >= 2 and passes >= 0");
  }
  const Smoother smoother(planner, params);
  dbg::Path current = path;
  for (int p = 0; p < params.passes; ++p) {
    bool changed = false;
    current = smoother.pass(current, changed);
    if (!changed) {
      break;
    }
  }
  return current;
}

}  // namespace delivery_bot_planner
