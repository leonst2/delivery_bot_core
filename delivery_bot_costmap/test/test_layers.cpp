// Each cost source of the layered costmap on its own (delivery_bot_core#14).

#include <gtest/gtest.h>

#include <cstdint>
#include <stdexcept>
#include <vector>

#include "delivery_bot_costmap/layers.hpp"

namespace dbcm = delivery_bot_costmap;
using dbcm::Grid;

namespace
{

// 20 x 20 cells of 0.1 m, origin (0, 0).
Grid empty(std::int8_t fill = 0) { return {20, 20, 0.1, 0.0, 0.0, fill}; }

dbcm::Track moving(double x, double y, double px, double py)
{
  dbcm::Track t;
  t.position = {x, y};
  t.predicted = {px, py};
  t.radius = 0.15;
  t.speed = 4.0;
  return t;
}

}  // namespace

TEST(StaticLayer, ThresholdsKnownCellsAndKeepsUnknown)
{
  const Grid map(3, 1, 0.1, 0.0, 0.0, std::vector<std::int8_t>{-1, 64, 65});
  const Grid layer = dbcm::static_layer(map, 65);
  EXPECT_EQ(layer.at(0, 0), dbcm::kUnknown);
  EXPECT_EQ(layer.at(1, 0), dbcm::kFree);
  EXPECT_EQ(layer.at(2, 0), dbcm::kLethal);
  EXPECT_EQ(layer.origin_x(), map.origin_x());
}

TEST(ObstacleLayer, WritesTheWindowInMasterCoordinates)
{
  Grid master = empty(-1);
  // 4 x 4 observation at (0.5, 0.5), one obstacle in its cell (1, 2) = world centre (0.65, 0.75).
  Grid observation(4, 4, 0.1, 0.5, 0.5, std::int8_t{0});
  observation.set(1, 2, 100);
  dbcm::apply_observation(master, observation, 65);
  EXPECT_EQ(master.at(6, 7), dbcm::kLethal);
  EXPECT_EQ(master.at(5, 5), dbcm::kFree);     // observed free
  EXPECT_EQ(master.at(4, 5), dbcm::kUnknown);  // outside the window: untouched
  EXPECT_EQ(master.at(9, 9), dbcm::kUnknown);
}

TEST(ObstacleLayer, FreeObservationsDoNotClearOtherObstacles)
{
  Grid master = empty();
  master.set(3, 3, dbcm::kLethal);
  const Grid observation(20, 20, 0.1, 0.0, 0.0, std::int8_t{0});
  dbcm::apply_observation(master, observation, 65);
  EXPECT_EQ(master.at(3, 3), dbcm::kLethal);
}

TEST(ObstacleLayer, CoarserObservationIsSampledPerMasterCell)
{
  Grid master = empty();
  Grid observation(2, 2, 0.5, 0.0, 0.0, std::int8_t{0});
  observation.set(1, 1, 90);  // world [0.5, 1.0) x [0.5, 1.0)
  dbcm::apply_observation(master, observation, 65);
  EXPECT_EQ(master.at(5, 5), dbcm::kLethal);
  EXPECT_EQ(master.at(9, 9), dbcm::kLethal);
  EXPECT_EQ(master.at(4, 9), dbcm::kFree);
  EXPECT_EQ(master.at(10, 10), dbcm::kFree);  // outside the observation
}

TEST(PredictionLayer, DiscIsLethalAndGrowsWithTheCovariance)
{
  const dbcm::PredictionParams params;
  dbcm::Track track = moving(1.0, 1.0, 1.0, 1.0);
  Grid tight = empty();
  dbcm::apply_track_discs(tight, {track}, params);
  track.sigma_max = 0.2;  // + 2 * 0.2 m
  EXPECT_DOUBLE_EQ(dbcm::lethal_radius(track, params), 0.55);
  Grid wide = empty();
  dbcm::apply_track_discs(wide, {track}, params);
  int tight_cells = 0;
  int wide_cells = 0;
  for (std::size_t i = 0; i < tight.data().size(); ++i) {
    tight_cells += tight.data()[i] == dbcm::kLethal ? 1 : 0;
    wide_cells += wide.data()[i] == dbcm::kLethal ? 1 : 0;
  }
  EXPECT_EQ(tight.at(9, 10), dbcm::kLethal);  // centre (0.95, 1.05) is 0.07 m away
  EXPECT_EQ(tight_cells, 4);                  // the four cells around the corner point (1.0, 1.0)
  EXPECT_GT(wide_cells, 3 * tight_cells);
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST(PredictionLayer, CorridorDecaysAlongThePredictionAndStaysSoft)
{
  const dbcm::PredictionParams params;
  Grid master = empty();
  dbcm::apply_track_corridors(master, {moving(0.25, 1.05, 1.75, 1.05)}, params);
  std::int8_t previous = dbcm::kLethal;
  for (int x = 2; x <= 17; ++x) {
    const std::int8_t cost = master.at(x, 10);
    EXPECT_GT(cost, 0) << x;
    EXPECT_LT(cost, dbcm::kLethal) << x;
    EXPECT_LE(cost, previous) << x;
    previous = cost;
  }
  EXPECT_EQ(master.at(2, 10), params.cost_start);
  EXPECT_EQ(master.at(17, 10), params.cost_end);
  EXPECT_EQ(master.at(10, 15), 0);  // beside the corridor
}

TEST(PredictionLayer, StationaryTracksGetNoCorridor)
{
  const dbcm::PredictionParams params;
  dbcm::Track track = moving(0.25, 1.05, 1.75, 1.05);
  track.speed = 0.1;
  Grid master = empty();
  dbcm::apply_track_corridors(master, {track}, params);
  for (const auto value : master.data()) {
    ASSERT_EQ(value, 0);
  }
}

TEST(PredictionLayer, RejectsInvalidParams)
{
  dbcm::PredictionParams params;
  params.cost_start = 100;
  EXPECT_THROW(params.validate(), std::invalid_argument);
  params.cost_start = 10;
  params.cost_end = 20;
  EXPECT_THROW(params.validate(), std::invalid_argument);
}

TEST(Combine, MaximumWithKnownOverUnknown)
{
  Grid master(4, 1, 0.1, 0.0, 0.0, std::vector<std::int8_t>{-1, -1, 30, 100});
  const Grid layer(4, 1, 0.1, 0.0, 0.0, std::vector<std::int8_t>{-1, 0, 20, 0});
  dbcm::combine_max(master, layer);
  EXPECT_EQ(master.data(), (std::vector<std::int8_t>{-1, 0, 30, 100}));
  EXPECT_THROW(dbcm::combine_max(master, empty()), std::invalid_argument);
}

TEST(ZoneLayer, ForbiddenCodesBecomeLethalNoDataAndAllowedStay)  // NOLINT(readability-function-cognitive-complexity)
{
  Grid costs = empty();
  costs.set(0, 0, dbcm::kUnknown);
  Grid zones = empty(3);  // sidewalk
  zones.set(0, 0, 2);     // street on an unknown map cell
  zones.set(1, 1, 2);     // street
  zones.set(2, 2, 0);     // no data
  zones.set(3, 3, 4);     // marked crosswalk
  zones.set(4, 4, 5);     // unmarked crosswalk
  zones.set(5, 5, 11);    // building
  zones.set(6, 6, 6);     // traffic island
  zones.set(7, 7, 10);    // bridge sidewalk
  Grid with_defaults = costs;
  dbcm::apply_zones(with_defaults, zones, dbcm::kDefaultAllowedZones);
  int lethal = 0;
  for (int y = 0; y < 20; ++y) {
    for (int x = 0; x < 20; ++x) {
      lethal += with_defaults.at(x, y) == dbcm::kLethal ? 1 : 0;
    }
  }
  EXPECT_EQ(lethal, 4);
  EXPECT_EQ(with_defaults.at(0, 0), dbcm::kLethal);
  EXPECT_EQ(with_defaults.at(1, 1), dbcm::kLethal);
  EXPECT_EQ(with_defaults.at(4, 4), dbcm::kLethal);
  EXPECT_EQ(with_defaults.at(5, 5), dbcm::kLethal);
  EXPECT_EQ(with_defaults.at(2, 2), dbcm::kFree);

  // Another allowed set: streets allowed, sidewalks not.
  Grid streets = costs;
  dbcm::apply_zones(streets, zones, {2});
  EXPECT_EQ(streets.at(1, 1), dbcm::kFree);
  EXPECT_EQ(streets.at(10, 10), dbcm::kLethal);
  EXPECT_EQ(streets.at(2, 2), dbcm::kFree);
  EXPECT_EQ(streets.at(0, 0), dbcm::kUnknown);
}

TEST(ZoneLayer, NeedsTheMapGeometry)
{
  Grid costs = empty();
  EXPECT_TRUE(dbcm::same_geometry(costs, empty(3)));
  EXPECT_FALSE(dbcm::same_geometry(costs, Grid(20, 21, 0.1, 0.0, 0.0, std::int8_t{3})));
  EXPECT_FALSE(dbcm::same_geometry(costs, Grid(20, 20, 0.05, 0.0, 0.0, std::int8_t{3})));
  EXPECT_FALSE(dbcm::same_geometry(costs, Grid(20, 20, 0.1, 0.1, 0.0, std::int8_t{3})));
  EXPECT_THROW(dbcm::apply_zones(costs, Grid(20, 20, 0.1, 0.0, 0.1, std::int8_t{2}), {3}), std::invalid_argument);
}

TEST(ZoneClearance, FlatBandThenLinearToZeroAndNeverLethal)  // NOLINT(readability-function-cognitive-complexity)
{
  const dbcm::ZoneClearanceParams params;  // 90 up to 0.5 m, 0 from 0.7 m
  EXPECT_EQ(dbcm::zone_clearance_cost(0.0, params), 90);
  EXPECT_EQ(dbcm::zone_clearance_cost(0.5, params), 90);
  EXPECT_EQ(dbcm::zone_clearance_cost(0.6, params), 45);
  EXPECT_EQ(dbcm::zone_clearance_cost(0.69, params), 5);  // rounded up
  EXPECT_EQ(dbcm::zone_clearance_cost(0.7, params), 0);
  for (int i = 0; i < 100; ++i) {
    const double d = 0.01 * i;
    EXPECT_GE(dbcm::zone_clearance_cost(d, params), dbcm::zone_clearance_cost(d + 0.01, params));
  }

  dbcm::ZoneClearanceParams invalid;
  invalid.cost = 100;  // lethal is for real obstacles and the zones themselves
  EXPECT_THROW(invalid.validate(), std::invalid_argument);
  invalid = {};
  invalid.cost = -1;
  EXPECT_THROW(invalid.validate(), std::invalid_argument);
  invalid = {};
  invalid.radius = invalid.full_distance;
  EXPECT_THROW(invalid.validate(), std::invalid_argument);
  invalid = {};
  invalid.full_distance = -0.1;
  EXPECT_THROW(invalid.validate(), std::invalid_argument);
  EXPECT_NO_THROW(dbcm::ZoneClearanceParams{}.validate());
}

TEST(ZoneClearance, BandAroundForbiddenZonesOnlyByMaximum)  // NOLINT(readability-function-cognitive-complexity)
{
  // 2 m x 0.1 m: a street in the first cell, sidewalk after it, a building far right; an obstacle at x 1.5 m.
  Grid costs(20, 1, 0.1, 0.0, 0.0, std::int8_t{0});
  costs.set(15, 0, dbcm::kLethal);  // a real obstacle: no band around it
  costs.set(3, 0, 95);              // a higher cost stays
  costs.set(5, 0, dbcm::kUnknown);  // unknown cells near a zone get the band, like the inflation
  Grid zones(20, 1, 0.1, 0.0, 0.0, std::int8_t{3});
  zones.set(0, 0, 2);
  zones.set(19, 0, 0);  // no data: not a border
  dbcm::apply_zone_clearance(costs, zones, dbcm::kDefaultAllowedZones, {});
  EXPECT_EQ(costs.at(0, 0), 90);  // the zone layer makes it lethal, this layer doesn't
  EXPECT_EQ(costs.at(1, 0), 90);
  EXPECT_EQ(costs.at(3, 0), 95);
  EXPECT_EQ(costs.at(5, 0), 90);       // 0.5 m
  EXPECT_NEAR(costs.at(6, 0), 45, 1);  // 0.6 m
  EXPECT_LE(costs.at(7, 0), 1);        // 0.7 m
  EXPECT_EQ(costs.at(8, 0), 0);
  EXPECT_EQ(costs.at(14, 0), 0);
  EXPECT_EQ(costs.at(15, 0), dbcm::kLethal);
  EXPECT_EQ(costs.at(18, 0), 0);

  // Cost 0 turns the band off; another geometry is rejected.
  Grid untouched(20, 1, 0.1, 0.0, 0.0, std::int8_t{0});
  dbcm::ZoneClearanceParams off;
  off.cost = 0;
  dbcm::apply_zone_clearance(untouched, zones, dbcm::kDefaultAllowedZones, off);
  EXPECT_EQ(untouched.at(1, 0), 0);
  EXPECT_THROW(
    dbcm::apply_zone_clearance(untouched, Grid(20, 2, 0.1, 0.0, 0.0, std::int8_t{3}), {3}, {}), std::invalid_argument);
}
