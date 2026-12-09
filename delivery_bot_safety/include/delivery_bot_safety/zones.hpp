// Stop and slow-down zones of the safety supervisor (delivery_bot_core#20).
//
// The robot footprint is swept along the current motion (a constant-curvature arc, forward or reverse). The stop zone
// is the swept footprint over the stop distance v * reaction_time + v^2 / (2 * decel) + margin; the slow-down zone
// extends it by slow_length. The first scan point the sweep touches decides: inside the stop zone -> stop, inside the
// slow-down zone -> speed scaled down linearly towards the stop zone. ROS-free and deterministic.

#ifndef DELIVERY_BOT_SAFETY_ZONES_HPP_
#define DELIVERY_BOT_SAFETY_ZONES_HPP_

#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "delivery_bot_collision/footprint.hpp"

namespace delivery_bot_safety
{

struct ZoneParams
{
  double reaction_time{0.15};  // s, scan period + processing before braking starts
  double decel{3.0};           // m/s^2, braking deceleration of the drive
  double margin{0.10};         // m, added to the braking distance
  double slow_length{1.5};     // m, slow-down zone beyond the stop zone
  double sample_step{0.05};    // m, arc length between swept footprint samples
  double wheelbase{0.49};      // m, curvature = tan(steering) / wheelbase

  /// Throws std::invalid_argument for non-finite, negative or zero values where they make no sense.
  void validate() const;
};

/// The motion the zones are swept along, in base_link.
struct Motion
{
  double speed{0.0};      // m/s, sign = direction (+ forward); |speed| sets the stop distance
  double curvature{0.0};  // 1/m, + left
};

enum class Zone : std::uint8_t {
  kClear,
  kSlow,
  kStop,
};

struct ZoneResult
{
  Zone zone{Zone::kClear};
  double hit{0.0};            // m, arc length to the first touched point (infinity: none within the zones)
  double stop_distance{0.0};  // m, length of the stop zone
  double scale{1.0};          // speed factor: 1 clear, (hit - stop) / slow_length in the slow-down zone, 0 stop
};

class SafetyZones
{
public:
  /// `footprint` is used as given (pad it first, e.g. FootprintParams::make()). Throws std::invalid_argument for
  /// invalid parameters.
  SafetyZones(const delivery_bot_collision::Footprint & footprint, ZoneParams params);

  /// v * reaction_time + v^2 / (2 * decel) + margin for |speed|.
  [[nodiscard]] double stop_distance(double speed) const;

  /// Smallest arc length in [0, max_length] at which the footprint swept along `motion` touches one of `points`
  /// (base_link); infinity if none does. A motion with speed 0 sweeps forward.
  [[nodiscard]] double first_hit(
    const std::vector<Eigen::Vector2d> & points, const Motion & motion, double max_length) const;

  /// The zone the first touched point lies in. A motion with speed 0 is always clear.
  [[nodiscard]] ZoneResult evaluate(const std::vector<Eigen::Vector2d> & points, const Motion & motion) const;

  [[nodiscard]] const ZoneParams & params() const { return params_; }
  /// Curvature of a steering angle (rad) with the configured wheelbase.
  [[nodiscard]] double curvature(double steering_angle) const;

private:
  ZoneParams params_;
  std::vector<Eigen::Vector2d> vertices_;  // footprint padded by sample_step / 2, counter-clockwise
  double reach_{0.0};                      // largest vertex distance from base_link
};

}  // namespace delivery_bot_safety

#endif  // DELIVERY_BOT_SAFETY_ZONES_HPP_
