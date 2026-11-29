#include <gtest/gtest.h>

#include "delivery_bot_geometry/path.hpp"
#include "delivery_bot_planner/path_metrics.hpp"
#include "test_maps.hpp"

namespace dbg = delivery_bot_geometry;
namespace dbp = delivery_bot_planner;

TEST(PathMetrics, LengthCurvatureCuspsAndClearance)
{
  // A wall along y = 0..1; the robot drives along y = 2.5 facing +x.
  const auto checker = dbp::test::MapBuilder(20.0, 10.0).box(0.0, 0.0, 20.0, 1.0).checker();
  const dbg::Path path(
    {2.0, 2.5, 0.0}, {dbg::Segment::straight(4.0), dbg::Segment::left(-1.0, 1.25), dbg::Segment::straight(-1.0)});
  const dbp::PathMetrics metrics = dbp::measure(*checker, path);
  EXPECT_DOUBLE_EQ(metrics.length, 6.0);
  EXPECT_DOUBLE_EQ(metrics.max_curvature, 0.8);
  EXPECT_EQ(metrics.cusps, 1U);

  // Straight along the wall: the padded footprint reaches 0.27 + 0.05 m to the side, so the clearance is about
  // 2.5 - 1.0 - 0.32 = 1.18 m (a lower bound, so possibly a little less).
  const dbg::Path straight({2.0, 2.5, 0.0}, {dbg::Segment::straight(4.0)});
  const double along = dbp::measure(*checker, straight).min_clearance;
  EXPECT_LE(along, 1.18 + 1e-9);
  EXPECT_GT(along, 1.0);
  // The path starts with the same straight, so its minimum can't be larger; the reverse arc (turning about a centre
  // on the side away from the wall) stays clear.
  EXPECT_LE(metrics.min_clearance, along);
  EXPECT_GT(metrics.min_clearance, 0.5);
}

TEST(PathMetrics, Validate)
{
  const auto checker = dbp::test::MapBuilder(20.0, 10.0).box(10.0, 0.0, 11.0, 10.0).checker();
  EXPECT_TRUE(dbp::validate(*checker, dbg::Path({2.0, 5.0, 0.0}, {dbg::Segment::left(3.0, 1.25)}), 1.25));
  // Tighter than R_min.
  EXPECT_FALSE(dbp::validate(*checker, dbg::Path({2.0, 5.0, 0.0}, {dbg::Segment::left(3.0, 1.0)}), 1.25));
  // Into the wall.
  EXPECT_FALSE(dbp::validate(*checker, dbg::Path({2.0, 5.0, 0.0}, {dbg::Segment::straight(9.0)}), 1.25));
}
