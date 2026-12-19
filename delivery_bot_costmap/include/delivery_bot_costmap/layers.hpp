// Cost layers of the layered costmap (delivery_bot_core#14).
//
// Every layer writes into a master grid with the same geometry as the static map, and layers are combined by
// maximum. Costs follow the costmap contract: 0 = free ... 100 = lethal, -1 = unknown. A known value always wins over
// -1, so -1 survives only where no layer knows anything. Lethal (100) marks real obstacles only (static map, sensed
// obstacles, the current disc of a tracked obstacle); inflation and predicted sweeps stay <= 99, so the planner's
// footprint check decides about collisions and the soft costs only steer.

#ifndef DELIVERY_BOT_COSTMAP_LAYERS_HPP_
#define DELIVERY_BOT_COSTMAP_LAYERS_HPP_

#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "delivery_bot_collision/grid.hpp"

namespace delivery_bot_costmap
{

using delivery_bot_collision::Grid;

constexpr std::int8_t kUnknown = -1;
constexpr std::int8_t kFree = 0;
constexpr std::int8_t kLethal = 100;

/// One tracked dynamic obstacle in the map frame (from delivery_bot_interfaces/TrackedObstacle).
struct Track
{
  Eigen::Vector2d position{0.0, 0.0};   // m
  Eigen::Vector2d predicted{0.0, 0.0};  // m, position at the prediction horizon
  double radius{0.0};                   // m
  double sigma_max{0.0};                // m, sqrt of the largest eigenvalue of the position covariance
  double speed{0.0};                    // m/s
};

struct PredictionParams
{
  double k_sigma{2.0};           // the lethal disc grows by k_sigma * sigma_max
  int cost_start{90};            // corridor cost at the current position (< 100)
  int cost_end{20};              // corridor cost at the predicted position (>= 1)
  double stationary_speed{0.2};  // m/s, slower tracks get the disc only

  /// Throws std::invalid_argument unless 1 <= cost_end <= cost_start <= 99, k_sigma >= 0, stationary_speed >= 0.
  void validate() const;
};

/// Static layer: cells >= occupied_threshold become lethal, other known cells free, unknown stays unknown.
Grid static_layer(const Grid & map, int occupied_threshold);

/// Zone code "no data" of the zone layer (delivery_bot_sim#108): such cells don't change the costs.
constexpr int kZoneNoData = 0;
/// The default allowed zone codes: sidewalk, marked crosswalk, traffic island, bridge sidewalk.
inline const std::vector<int> kDefaultAllowedZones{3, 4, 6, 10};

/// True if both grids have the same size, resolution and origin (within 1e-6).
[[nodiscard]] bool same_geometry(const Grid & a, const Grid & b);

/// Zone layer (delivery_bot_core#65): every cell of `costs` whose zone code (cell of `zones`) is neither
/// kZoneNoData nor in `allowed` becomes lethal, so routes stay on the allowed zones. Apply it before the inflation,
/// so forbidden zones push paths to the middle of the allowed ones. Throws std::invalid_argument unless
/// same_geometry(costs, zones).
void apply_zones(Grid & costs, const Grid & zones, const std::vector<int> & allowed);

/// Zone clearance (delivery_bot_core#85): an extra soft cost next to forbidden zone cells, on top of the inflation.
/// The planner samples the costmap at the footprint centroid, so the distances are those of the centroid. The
/// inflation alone rises only slowly where the padded footprint's side reaches the border (about 35 at the 0.32 m
/// half-width), less than a path that follows the middle of a curved sidewalk pays in steering, so smoothed paths
/// grazed the border. This band makes the last 0.15 m expensive. It stays <= 99 (never lethal), so narrow sidewalks
/// and crosswalks stay plannable, only at a higher cost.
struct ZoneClearanceParams
{
  int cost{90};               // cost up to full_distance (0: no band)
  double full_distance{0.5};  // m from the nearest forbidden zone cell centre
  double radius{0.7};         // m, the cost falls linearly to 0 here

  /// Throws std::invalid_argument unless 0 <= cost <= 99 and 0 <= full_distance < radius (finite).
  void validate() const;
};

/// The zone clearance cost at `distance` (m) from the nearest forbidden zone cell centre: `cost` up to full_distance,
/// then linear (rounded up) down to 0 at the radius. Monotonically non-increasing.
[[nodiscard]] std::int8_t zone_clearance_cost(double distance, const ZoneClearanceParams & params);

/// Writes the zone clearance band of the forbidden zone cells of `zones` into `costs` by maximum (forbidden as in
/// apply_zones). Cells further than the radius are untouched. Throws std::invalid_argument unless
/// same_geometry(costs, zones).
void apply_zone_clearance(
  Grid & costs, const Grid & zones, const std::vector<int> & allowed, const ZoneClearanceParams & params);

/// Classifies one observed occupancy value like the static layer.
[[nodiscard]] inline std::int8_t classify(std::int8_t value, int occupied_threshold)
{
  if (value < 0) {
    return kUnknown;
  }
  return value >= occupied_threshold ? kLethal : kFree;
}

/// Obstacle layer: writes the classified cells of `observation` (any geometry with origin yaw 0, typically the rolling
/// /occupancy/local window) into `master` by maximum. Free observations don't clear lethal cells of other layers;
/// cells outside the observation are untouched.
void apply_observation(Grid & master, const Grid & observation, int occupied_threshold);

/// Radius of a track's lethal disc: radius + k_sigma * sigma_max.
[[nodiscard]] double lethal_radius(const Track & track, const PredictionParams & params);

/// Prediction layer, lethal part: every cell whose centre lies within the lethal radius of a track's position, and
/// the cell containing the position, becomes lethal.
void apply_track_discs(Grid & master, const std::vector<Track> & tracks, const PredictionParams & params);

/// Prediction layer, soft part: the capsule (lethal radius) from position to predicted position gets a cost that
/// decays linearly from cost_start to cost_end along the prediction, combined by maximum. Tracks slower than
/// stationary_speed get no corridor.
void apply_track_corridors(Grid & master, const std::vector<Track> & tracks, const PredictionParams & params);

/// Cell-wise maximum of two grids with the same geometry (known values win over -1). Throws std::invalid_argument
/// for different sizes.
void combine_max(Grid & master, const Grid & layer);

/// Maximum of two costs, where any known value wins over unknown (-1).
[[nodiscard]] inline std::int8_t max_cost(std::int8_t a, std::int8_t b) { return a > b ? a : b; }

}  // namespace delivery_bot_costmap

#endif  // DELIVERY_BOT_COSTMAP_LAYERS_HPP_
