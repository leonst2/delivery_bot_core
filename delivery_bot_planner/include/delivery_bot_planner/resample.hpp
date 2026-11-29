// Uniform resampling of planned paths (delivery_bot_core#18): what the PlanPath result and /plan carry.

#ifndef DELIVERY_BOT_PLANNER_RESAMPLE_HPP_
#define DELIVERY_BOT_PLANNER_RESAMPLE_HPP_

#include <vector>

#include "delivery_bot_geometry/path.hpp"

namespace delivery_bot_planner
{

/// Samples `path` uniformly, one direction run (maximal stretch without a cusp) at a time: a run of length L gets
/// ceil(L / resolution) equal steps, so the spacing is at most `resolution` and the same within a run. Both ends of
/// every run are samples, so a cusp appears twice (the end of one run and the start of the next, same pose): consumers
/// split the runs there. The yaw is the robot heading, i.e. the travel tangent in forward runs and its opposite in
/// reverse runs. `curvature` and `direction` are those of the segment the sample lies on (the run's last segment at
/// the run's end). An empty path gives one sample at its start. Throws std::invalid_argument for resolution <= 0.
std::vector<delivery_bot_geometry::PathSample> resample(const delivery_bot_geometry::Path & path, double resolution);

}  // namespace delivery_bot_planner

#endif  // DELIVERY_BOT_PLANNER_RESAMPLE_HPP_
