// When a requested costmap update may run (delivery_bot_core#14).
//
// /costmap/update must include every observation received before the call. The barrier is the newest perception
// stamp (a /perception/points or /stereo/points cloud) seen at the call; the update waits until the occupancy grid
// and the tracks have caught up with it, i.e. carry a stamp >= the barrier (occupancy stamps its grid with the last
// integrated cloud, the tracker stamps each array with its cloud). Stamps are ROS time in nanoseconds.

#ifndef DELIVERY_BOT_COSTMAP_UPDATE_BARRIER_HPP_
#define DELIVERY_BOT_COSTMAP_UPDATE_BARRIER_HPP_

#include <cstdint>
#include <optional>
#include <string>

namespace delivery_bot_costmap
{

class UpdateBarrier
{
public:
  using Stamp = std::int64_t;

  /// wait_for_tracks: also wait for /tracked_obstacles (off when no tracker runs).
  explicit UpdateBarrier(bool wait_for_tracks = true)
  : wait_for_tracks_(wait_for_tracks)
  {
  }

  void perception(Stamp stamp) { perception_ = newest(perception_, stamp); }
  void occupancy(Stamp stamp) { occupancy_ = newest(occupancy_, stamp); }
  void tracks(Stamp stamp) { tracks_ = newest(tracks_, stamp); }
  /// ROS time jumped backwards (sim reset): forget every stamp.
  void reset();

  /// The barrier for an update requested now; nullopt if no perception has been received (nothing to wait for).
  [[nodiscard]] std::optional<Stamp> barrier() const { return perception_; }
  /// Have the inputs caught up with `barrier`?
  [[nodiscard]] bool ready(Stamp barrier) const;
  /// The topics that haven't caught up yet (for the failure message), e.g. "/occupancy/local, /tracked_obstacles".
  [[nodiscard]] std::string missing(Stamp barrier) const;

private:
  static std::optional<Stamp> newest(std::optional<Stamp> current, Stamp stamp)
  {
    return current && *current > stamp ? current : std::optional<Stamp>(stamp);
  }

  bool wait_for_tracks_;
  std::optional<Stamp> perception_;
  std::optional<Stamp> occupancy_;
  std::optional<Stamp> tracks_;
};

}  // namespace delivery_bot_costmap

#endif  // DELIVERY_BOT_COSTMAP_UPDATE_BARRIER_HPP_
