// Inflation, the cached regional update and the local window of the layered costmap (delivery_bot_core#14).

#include <gtest/gtest.h>

#include <cstdint>
#include <stdexcept>
#include <vector>

#include "delivery_bot_costmap/costmap2d.hpp"

namespace dbcm = delivery_bot_costmap;
using dbcm::Grid;

namespace
{

// Deterministic pseudo-random numbers (no std::random_device: the tests must be reproducible).
class Lcg
{
public:
  explicit Lcg(std::uint32_t seed)
  : state_(seed)
  {
  }
  int below(int n)
  {
    state_ = state_ * 1664525U + 1013904223U;
    return static_cast<int>((state_ >> 8) % static_cast<std::uint32_t>(n));
  }

private:
  std::uint32_t state_;
};

// A 30 x 20 m map at 0.1 m with scattered walls and an unknown corner.
Grid city(Lcg & rng)
{
  Grid map(300, 200, 0.1, -10.0, -5.0, std::int8_t{0});
  for (int i = 0; i < 40; ++i) {
    const int x0 = rng.below(290);
    const int y0 = rng.below(190);
    const bool horizontal = rng.below(2) == 0;
    for (int k = 0; k < 10; ++k) {
      map.set(horizontal ? x0 + k : x0, horizontal ? y0 : y0 + k, 100);
    }
  }
  for (int y = 0; y < 30; ++y) {
    for (int x = 0; x < 30; ++x) {
      map.set(x, y, -1);
    }
  }
  return map;
}

// The reference: all layers combined on the full grid, then one inflation over every lethal cell.
Grid reference(
  const Grid & map, const Grid * observation, const std::vector<dbcm::Track> & tracks,
  const dbcm::CostmapParams & params)
{
  Grid layers = dbcm::static_layer(map, params.occupied_threshold);
  if (observation != nullptr) {
    dbcm::apply_observation(layers, *observation, params.occupied_threshold);
  }
  dbcm::apply_track_discs(layers, tracks, params.prediction);
  const auto inflated = dbcm::inflate_lethal(layers, params.inflation());
  for (int y = 0; y < layers.height(); ++y) {
    for (int x = 0; x < layers.width(); ++x) {
      const std::int8_t c = inflated[layers.index(x, y)];
      if (c > 0) {
        layers.set(x, y, dbcm::max_cost(layers.at(x, y), c));
      }
    }
  }
  dbcm::apply_track_corridors(layers, tracks, params.prediction);
  return layers;
}

}  // namespace

TEST(Inflation, SoftGradientAroundObstaclesOnly)  // NOLINT(readability-function-cognitive-complexity)
{
  Grid map(60, 60, 0.05, 0.0, 0.0, std::int8_t{0});
  map.set(30, 30, 100);
  dbcm::Costmap2D costmap;
  costmap.set_static_map(map);
  const Grid & costs = costmap.global();
  EXPECT_EQ(costs.at(30, 30), dbcm::kLethal);
  EXPECT_GT(costs.at(31, 30), 80);  // 0.05 m away
  std::int8_t previous = dbcm::kLethal;
  for (int x = 31; x < 60; ++x) {
    const std::int8_t cost = costs.at(x, 30);
    EXPECT_LT(cost, dbcm::kLethal);
    EXPECT_LE(cost, previous);
    previous = cost;
  }
  EXPECT_GT(costs.at(49, 30), 0);  // 0.95 m
  EXPECT_EQ(costs.at(50, 30), 0);  // 1.0 m: the inflation radius
}

TEST(Inflation, UnknownStaysUnknownAwayFromObstacles)
{
  Grid map(40, 40, 0.05, 0.0, 0.0, std::int8_t{-1});
  map.set(0, 0, 100);
  dbcm::Costmap2D costmap;
  costmap.set_static_map(map);
  EXPECT_EQ(costmap.global().at(39, 39), dbcm::kUnknown);
  EXPECT_GT(costmap.global().at(1, 0), 0);  // known through the inflation
}

TEST(Costmap2D, RegionalUpdateMatchesFullRecomputation)
{
  Lcg rng(14);
  const Grid map = city(rng);
  const dbcm::CostmapParams params;
  dbcm::Costmap2D costmap(params);
  costmap.set_static_map(map);

  // A 10 x 10 m observation at 0.1 m with a few obstacles, free elsewhere, one unknown strip.
  Grid observation(100, 100, 0.1, -2.0, -4.0, std::int8_t{0});
  for (int i = 0; i < 60; ++i) {
    observation.set(rng.below(100), rng.below(100), 100);
  }
  for (int y = 0; y < 100; ++y) {
    observation.set(99, y, -1);
  }
  dbcm::Track crossing;
  crossing.position = {12.0, 3.0};
  crossing.predicted = {14.0, 1.5};
  crossing.radius = 0.3;
  crossing.sigma_max = 0.1;
  crossing.speed = 4.0;
  dbcm::Track parked = crossing;
  parked.position = {-9.95, -4.95};  // at the map corner: the region is clipped
  parked.speed = 0.0;
  const std::vector<dbcm::Track> tracks{crossing, parked};

  costmap.update(&observation, tracks);
  EXPECT_EQ(costmap.global().data(), reference(map, &observation, tracks, params).data());

  // Static only again: the previous observation must be gone.
  costmap.update(nullptr, {});
  EXPECT_EQ(costmap.global().data(), costmap.static_costs().data());
  EXPECT_EQ(costmap.global().data(), reference(map, nullptr, {}, params).data());
}

TEST(Costmap2D, NewMapReplacesTheCache)
{
  dbcm::Costmap2D costmap;
  EXPECT_FALSE(costmap.has_map());
  EXPECT_THROW(costmap.update(nullptr, {}), std::logic_error);
  Grid first(20, 20, 0.1, 0.0, 0.0, std::int8_t{0});
  first.set(5, 5, 100);
  costmap.set_static_map(first);
  costmap.set_static_map(Grid(10, 10, 0.1, 0.0, 0.0, std::int8_t{0}));
  EXPECT_EQ(costmap.global().width(), 10);
  for (const auto value : costmap.global().data()) {
    ASSERT_EQ(value, 0);
  }
}

TEST(Window, CellAlignedCutOutOfTheMaster)  // NOLINT(readability-function-cognitive-complexity)
{
  Lcg rng(3);
  Grid grid(100, 80, 0.1, -3.0, -2.0, std::int8_t{0});
  for (auto i = 0; i < 500; ++i) {
    grid.set(rng.below(100), rng.below(80), static_cast<std::int8_t>(rng.below(101)));
  }
  const Grid local = dbcm::window(grid, 1.234, 0.567, 2.0);
  ASSERT_EQ(local.width(), 20);
  ASSERT_EQ(local.height(), 20);
  const auto offset = grid.world_to_cell(local.origin_x() + 0.05, local.origin_y() + 0.05);
  EXPECT_EQ(offset.x, 32);  // centre cell 42 - 10
  EXPECT_EQ(offset.y, 15);  // centre cell 25 - 10
  for (int y = 0; y < 20; ++y) {
    for (int x = 0; x < 20; ++x) {
      ASSERT_EQ(local.at(x, y), grid.at(offset.x + x, offset.y + y));
    }
  }
}

TEST(Window, OutsideTheMapIsUnknown)
{
  const Grid grid(10, 10, 0.1, 0.0, 0.0, std::int8_t{7});
  const Grid local = dbcm::window(grid, 0.05, 0.05, 1.0);
  EXPECT_EQ(local.at(0, 0), dbcm::kUnknown);
  EXPECT_EQ(local.at(5, 5), 7);
  EXPECT_EQ(local.at(9, 9), 7);
  EXPECT_EQ(local.at(4, 5), dbcm::kUnknown);
}

TEST(Costmap2D, ForbiddenZonesAreLethalBeforeTheInflation)  // NOLINT(readability-function-cognitive-complexity)
{
  // 4 x 4 m at 0.1 m, all free; zones: a street in the upper half, a sidewalk below.
  const Grid map(40, 40, 0.1, 0.0, 0.0, std::int8_t{0});
  Grid zones(40, 40, 0.1, 0.0, 0.0, std::int8_t{3});
  for (int y = 20; y < 40; ++y) {
    for (int x = 0; x < 40; ++x) {
      zones.set(x, y, 2);
    }
  }
  dbcm::CostmapParams inflation_only;
  inflation_only.zone_clearance.cost = 0;  // the band (delivery_bot_core#85) has its own test
  dbcm::Costmap2D costmap(inflation_only);
  costmap.set_static_map(map, &zones);
  const Grid & costs = costmap.static_costs();
  EXPECT_EQ(costs.at(20, 20), dbcm::kLethal);
  EXPECT_EQ(costs.at(20, 39), dbcm::kLethal);
  // The street is inflated like a wall: the cost falls towards the sidewalk's far edge.
  EXPECT_GT(costs.at(20, 19), costs.at(20, 15));
  EXPECT_GT(costs.at(20, 15), costs.at(20, 11));
  EXPECT_LT(costs.at(20, 19), dbcm::kLethal);
  EXPECT_EQ(costs.at(20, 5), dbcm::kFree);  // 1.5 m away: beyond the 1 m inflation radius
  // An update keeps the zones (they are part of the static cache).
  costmap.update(nullptr, {});
  EXPECT_EQ(costmap.global().at(20, 30), dbcm::kLethal);

  // Without zones the map is all free; a grid of another geometry is rejected.
  costmap.set_static_map(map);
  EXPECT_EQ(costmap.static_costs().at(20, 30), dbcm::kFree);
  const Grid shifted(40, 40, 0.1, 0.1, 0.0, std::int8_t{2});
  EXPECT_THROW(costmap.set_static_map(map, &shifted), std::invalid_argument);

  dbcm::CostmapParams params;
  params.zones_allowed = {101};
  EXPECT_THROW(dbcm::Costmap2D{params}, std::invalid_argument);
}

TEST(Costmap2D, ZoneClearanceBandIsPartOfTheStaticCache)  // NOLINT(readability-function-cognitive-complexity)
{
  // 4 x 4 m at 0.05 m: a street in the upper half (y >= 2 m), a sidewalk below; a wall at y 0.5 m.
  const int n = 80;
  Grid map(n, n, 0.05, 0.0, 0.0, std::int8_t{0});
  for (int x = 0; x < n; ++x) {
    map.set(x, 10, 100);
  }
  Grid zones(n, n, 0.05, 0.0, 0.0, std::int8_t{3});
  for (int y = 40; y < n; ++y) {
    for (int x = 0; x < n; ++x) {
      zones.set(x, y, 2);
    }
  }
  dbcm::Costmap2D costmap;
  costmap.set_static_map(map, &zones);
  const Grid & costs = costmap.static_costs();
  EXPECT_EQ(costs.at(40, 40), dbcm::kLethal);  // the street
  // The band: 90 up to 0.5 m from the street's cell centres (cells 39 ... 30), linear to 0 at 0.7 m (cell 26).
  EXPECT_EQ(costs.at(40, 39), 90);
  EXPECT_EQ(costs.at(40, 30), 90);
  EXPECT_LT(costs.at(40, 28), 90);
  EXPECT_GT(costs.at(40, 28), costs.at(40, 27));
  // Beyond the band only the inflation of the street and the wall is left: it is lower than the band.
  dbcm::CostmapParams band_off;
  band_off.zone_clearance.cost = 0;
  dbcm::Costmap2D no_band(band_off);
  no_band.set_static_map(map, &zones);
  for (int y = 0; y < 40; ++y) {
    EXPECT_GE(costs.at(40, y), no_band.static_costs().at(40, y)) << y;
    if (y != 10) {
      EXPECT_LT(costs.at(40, y), dbcm::kLethal) << y;  // row 10 is the wall
    }
    if (y > 10 && y < 26) {
      EXPECT_EQ(costs.at(40, y), no_band.static_costs().at(40, y)) << y;  // the wall gets no band
    }
  }
  // An update keeps it, and obstacles combine with it by maximum.
  const Grid observation(4, 4, 0.05, 1.0, 1.4, std::int8_t{100});
  costmap.update(&observation, {});
  EXPECT_EQ(costmap.global().at(40, 35), 90);
  EXPECT_EQ(costmap.global().at(21, 29), dbcm::kLethal);
}
