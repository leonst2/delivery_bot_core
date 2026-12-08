#include "delivery_bot_occupancy/grid.hpp"
#include "delivery_bot_occupancy/transforms.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>

#include <gtest/gtest.h>

using delivery_bot_occupancy::Grid;
using delivery_bot_occupancy::GridParameters;

TEST(OccupancyGrid, RaysHitAndClearWithinThreeUpdates)
{
  GridParameters p;
  p.width = 20;
  p.height = 20;
  p.resolution = 1;
  p.max_range = 10;
  Grid grid(p, false);
  for (int i = 0; i < 10; ++i) {
    grid.update({1.5, 1.5}, {{4.5, 1.5}});
  }
  auto cells = grid.cells();
  EXPECT_LT(cells[1 * 20 + 2], 50);
  EXPECT_GT(cells[1 * 20 + 4], 50);
  for (int i = 0; i < 3; ++i) {
    grid.update({1.5, 1.5}, {{8.5, 1.5}});
  }
  cells = grid.cells();
  EXPECT_LT(cells[1 * 20 + 4], 50);
  EXPECT_GT(cells[1 * 20 + 8], 50);
}

TEST(OccupancyGrid, BeyondMaxRangeOnlyClears)
{
  GridParameters p;
  p.width = 20;
  p.height = 20;
  p.resolution = 1;
  p.max_range = 5;
  Grid grid(p, false);
  grid.update({1.5, 1.5}, {{12.5, 1.5}});
  const auto cells = grid.cells();
  EXPECT_LT(cells[1 * 20 + 6], 50);
  EXPECT_EQ(cells[1 * 20 + 7], -1);
}

TEST(OccupancyGrid, NoReturnClearsHitInThreeUpdates)
{
  GridParameters p;
  p.width = 20;
  p.height = 20;
  p.resolution = 1;
  Grid grid(p, false);
  for (int i = 0; i < 10; ++i) {
    grid.update({1.5, 1.5}, {{4.5, 1.5}});
  }
  for (int i = 0; i < 3; ++i) {
    grid.update({1.5, 1.5}, {{8.5, 1.5}}, true);
  }
  const auto cells = grid.cells();
  EXPECT_LT(cells[1 * 20 + 4], 50);
  EXPECT_LT(cells[1 * 20 + 8], 50);
  EXPECT_EQ(cells[1 * 20 + 9], -1);
}

TEST(OccupancyGrid, RollingWindowRetainsOverlap)
{
  GridParameters p;
  p.width = 10;
  p.height = 10;
  p.resolution = 1;
  Grid grid(p, true);
  grid.center(5, 5);
  grid.update({1.5, 1.5}, {{4.5, 1.5}});
  grid.center(7, 6);
  const auto cells = grid.cells();
  EXPECT_GT(cells[(1 - grid.origin_y()) * 10 + (4 - grid.origin_x())], 50);
  EXPECT_EQ(cells[9], -1);
  grid.center(100, 100);
  for (const auto cell : grid.cells()) {
    EXPECT_EQ(cell, -1);
  }
}

TEST(OccupancyGrid, HitsWinOverCrossingRaysAndParametersMatter)
{
  GridParameters p;
  p.width = 20;
  p.height = 20;
  p.resolution = 1;
  p.hit = 0.1F;
  p.miss = -1.0F;
  Grid grid(p, false);
  grid.update({1.5, 1.5}, {{4.5, 1.5}, {8.5, 1.5}});
  const auto cells = grid.cells();
  EXPECT_GT(cells[1 * 20 + 4], 50);
  EXPECT_LT(cells[1 * 20 + 2], 30);
}

TEST(OccupancyTransforms, ComposesAndInterpolatesAtCloudTime)
{
  delivery_bot_occupancy::Transforms tf;
  tf.insert("map", "odom", {10, 0, 0}, 0, true);
  tf.insert("odom", "base_link", {0, 0, 0}, 1'000'000'000, false);
  tf.insert("odom", "base_link", {2, 0, 0}, 3'000'000'000, false);
  tf.insert("base_link", "lidar_link", {0.5, 0, 0}, 0, true);
  delivery_bot_occupancy::Pose pose;
  ASSERT_TRUE(tf.lookup("map", "lidar_link", 2'000'000'000, 100'000'000, pose));
  EXPECT_DOUBLE_EQ(pose.x, 11.5);
  EXPECT_FALSE(tf.lookup("map", "base_link", 5'000'000'000, 100'000'000, pose));
  ASSERT_TRUE(tf.lookup("lidar_link", "map", 2'000'000'000, 100'000'000, pose));
  EXPECT_DOUBLE_EQ(pose.x, -11.5);
  tf.insert("odom", "base_link", {4, 0, 0}, 500'000'000, false);
  ASSERT_TRUE(tf.lookup("map", "base_link", 500'000'000, 100'000'000, pose));
  EXPECT_DOUBLE_EQ(pose.x, 14);
  EXPECT_FALSE(tf.lookup("map", "base_link", 2'000'000'000, 100'000'000, pose));
}

TEST(OccupancyGrid, ReportsScanUpdateTime)
{
  const GridParameters p;
  Grid grid(p, true);
  grid.center(0, 0);
  std::vector<delivery_bot_occupancy::Point> hits;
  for (int i = 0; i < 360; ++i) {
    const double angle = i * 6.283185307179586 / 360;
    hits.push_back({9.0 * std::cos(angle), 9.0 * std::sin(angle)});
  }
  std::vector<double> timings;
  for (int i = 0; i < 300; ++i) {
    const auto begin = std::chrono::steady_clock::now();
    grid.update({0, 0}, hits);
    timings.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count());
  }
  std::sort(timings.begin(), timings.end());
  std::cout << "360-beam grid update: p99 " << timings[296] << " ms, max " << timings.back() << " ms\n";
}
