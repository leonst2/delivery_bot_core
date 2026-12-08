#include "delivery_bot_costmap/update_barrier.hpp"

#include <optional>
#include <string>

namespace delivery_bot_costmap
{

namespace
{

bool caught_up(const std::optional<UpdateBarrier::Stamp> & stamp, UpdateBarrier::Stamp barrier)
{
  return stamp.has_value() && *stamp >= barrier;
}

}  // namespace

void UpdateBarrier::reset()
{
  perception_.reset();
  occupancy_.reset();
  tracks_.reset();
}

bool UpdateBarrier::ready(Stamp barrier) const
{
  return caught_up(occupancy_, barrier) && (!wait_for_tracks_ || caught_up(tracks_, barrier));
}

std::string UpdateBarrier::missing(Stamp barrier) const
{
  std::string out;
  if (!caught_up(occupancy_, barrier)) {
    out = "/occupancy/local";
  }
  if (wait_for_tracks_ && !caught_up(tracks_, barrier)) {
    out += out.empty() ? "/tracked_obstacles" : ", /tracked_obstacles";
  }
  return out;
}

}  // namespace delivery_bot_costmap
