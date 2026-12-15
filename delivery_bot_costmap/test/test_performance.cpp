// Update times of the layered costmap (delivery_bot_core#14): global < 50 ms for a 100 x 100 m map at 0.1 m, local
// < 5 ms. Also reports the bundled city map's size (100 x 100 m at 0.05 m).

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "delivery_bot_costmap/costmap2d.hpp"

namespace dbcm = delivery_bot_costmap;
using dbcm::Grid;

namespace
{

// Blocks of buildings along a street grid, like the city.
Grid city(double resolution, double size = 100.0)
{
  const int n = static_cast<int>(size / resolution);
  Grid map(n, n, resolution, -size / 2.0, -size / 2.0, std::int8_t{0});
  const int block = static_cast<int>(12.0 / resolution);
  const int street = static_cast<int>(8.0 / resolution);
  for (int y = 0; y < n; ++y) {
    for (int x = 0; x < n; ++x) {
      if (x % (block + street) < block && y % (block + street) < block) {
        map.set(x, y, 100);
      }
    }
  }
  return map;
}

// A rolling 20 x 20 m occupancy window with scattered obstacles, two moving tracks.
struct Inputs
{
  Grid observation;
  std::vector<dbcm::Track> tracks;
};

Inputs inputs(double resolution)
{
  const int n = static_cast<int>(20.0 / resolution);
  Inputs in{Grid(n, n, resolution, -8.0, -12.0, std::int8_t{0}), {}};
  for (int i = 0; i < n; i += 7) {
    in.observation.set(i, (i * 13) % n, 100);
  }
  for (int k = 0; k < 2; ++k) {
    dbcm::Track t;
    t.position = {1.0 + k, -2.0};
    t.predicted = {5.0 + k, 0.0};
    t.radius = 0.3;
    t.sigma_max = 0.1;
    t.speed = 4.0;
    in.tracks.push_back(t);
  }
  return in;
}

template<typename F>
double best_ms(F && f, int runs = 5)
{
  double best = 1e9;
  for (int i = 0; i < runs; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    f();
    const std::chrono::duration<double, std::milli> ms = std::chrono::steady_clock::now() - t0;
    best = std::min(best, ms.count());
  }
  return best;
}

void expect_below(double ms, double limit)
{
#ifdef __OPTIMIZE__
  if (std::getenv("CI") != nullptr) {  // NOLINT(concurrency-mt-unsafe): read once, no thread changes the environment
    GTEST_SKIP() << "CI: time not asserted on shared runners";
  }
  EXPECT_LT(ms, limit);
#else
  (void)ms;
  (void)limit;
  GTEST_SKIP() << "unoptimised build: time not asserted";
#endif
}

}  // namespace

TEST(Performance, GlobalUpdateAtTenCentimetres)
{
  dbcm::Costmap2D costmap;
  const double static_ms = best_ms([&] { costmap.set_static_map(city(0.1)); }, 1);
  const Inputs in = inputs(0.1);
  const double ms = best_ms([&] { costmap.update(&in.observation, in.tracks); });
  std::printf("100 x 100 m at 0.1 m: static %.1f ms, update %.2f ms\n", static_ms, ms);
  expect_below(ms, 50.0);
}

TEST(Performance, GlobalUpdateOfTheCityMap)
{
  dbcm::Costmap2D costmap;
  const double static_ms = best_ms([&] { costmap.set_static_map(city(0.05)); }, 1);
  const Inputs in = inputs(0.05);
  const double ms = best_ms([&] { costmap.update(&in.observation, in.tracks); });
  std::printf("100 x 100 m at 0.05 m: static %.1f ms, update %.2f ms\n", static_ms, ms);
  expect_below(ms, 50.0);
}

// The window of a chunked map (delivery_bot_core#73): 3 x 3 chunks of 50 m. A window switch costs the static
// costs plus one update (the obstacle layer is re-applied); the update itself stays regional.
TEST(Performance, GlobalUpdateOfAChunkedMapWindow)
{
  dbcm::Costmap2D costmap;
  const double static_ms = best_ms([&] { costmap.set_static_map(city(0.05, 150.0)); }, 1);
  const Inputs in = inputs(0.05);
  const double ms = best_ms([&] { costmap.update(&in.observation, in.tracks); });
  std::printf("150 x 150 m window at 0.05 m: static %.1f ms, update %.2f ms\n", static_ms, ms);
  EXPECT_EQ(costmap.global().width(), 3000);
  expect_below(ms, 50.0);
}

TEST(Performance, LocalWindow)
{
  dbcm::Costmap2D costmap;
  costmap.set_static_map(city(0.05));
  Grid local;
  const double ms = best_ms([&] { local = costmap.local(3.0, -1.0, 10.0); }, 20);
  std::printf("local 10 x 10 m at 0.05 m: %.3f ms\n", ms);
  EXPECT_EQ(local.width(), 200);
  expect_below(ms, 5.0);
}
