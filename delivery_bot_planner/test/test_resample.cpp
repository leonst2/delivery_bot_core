#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

#include "delivery_bot_geometry/angle.hpp"
#include "delivery_bot_geometry/path.hpp"
#include "delivery_bot_geometry/se2.hpp"
#include "delivery_bot_planner/resample.hpp"

namespace dbg = delivery_bot_geometry;
namespace dbp = delivery_bot_planner;

namespace
{

constexpr double kRes = 0.05;

// Splits the samples into direction runs at duplicated poses, as consumers of the message do.
std::vector<std::vector<dbg::PathSample>> runs(const std::vector<dbg::PathSample> & samples)
{
  std::vector<std::vector<dbg::PathSample>> out{{samples.front()}};
  for (std::size_t i = 1; i < samples.size(); ++i) {
    if (dbg::distance(samples[i].pose, samples[i - 1].pose) < 1e-12) {
      out.emplace_back();
    }
    out.back().push_back(samples[i]);
  }
  return out;
}

}  // namespace

TEST(Resample, UniformSpacingWithinEachRun)
{
  // Forward S-curve, then reverse: two runs of 3.7 m and 1.3 m.
  const dbg::Path path(
    {1.0, 2.0, 0.3}, {dbg::Segment::straight(1.0), dbg::Segment::left(1.2, 1.25), dbg::Segment::right(1.5, 1.25),
                      dbg::Segment::straight(-0.5), dbg::Segment::left(-0.8, 2.0)});
  const auto samples = dbp::resample(path, kRes);
  ASSERT_GE(samples.size(), 2U);
  EXPECT_TRUE(dbg::approx_equal(samples.front().pose, path.start(), 1e-12));
  EXPECT_TRUE(dbg::approx_equal(samples.back().pose, path.end(), 1e-12));
  EXPECT_DOUBLE_EQ(samples.back().s, path.length());

  const auto split = runs(samples);
  ASSERT_EQ(split.size(), 2U);  // the cusp is duplicated once
  const std::vector<double> lengths{3.7, 1.3};
  const std::vector<int> directions{1, -1};
  for (std::size_t r = 0; r < split.size(); ++r) {
    const auto & run = split[r];
    const auto steps = static_cast<double>(run.size() - 1);
    EXPECT_EQ(run.size() - 1, static_cast<std::size_t>(std::ceil(lengths[r] / kRes - 1e-9)));
    for (std::size_t i = 1; i < run.size(); ++i) {
      const double ds = run[i].s - run[i - 1].s;
      EXPECT_NEAR(ds, lengths[r] / steps, 1e-12);
      EXPECT_LE(ds, kRes + 1e-12);
      // Chord of at most 5 cm on R >= 1.25 m: shorter than the arc by < 4 um.
      EXPECT_NEAR(dbg::distance(run[i].pose, run[i - 1].pose), ds, 4e-6);
      EXPECT_EQ(run[i].direction, directions[r]);
      // The yaw is the heading: the travel direction forward, its opposite in reverse (exact on one arc, within
      // 1 mrad across a change of curvature).
      const double travel = std::atan2(run[i].pose.y - run[i - 1].pose.y, run[i].pose.x - run[i - 1].pose.x);
      const double mean_yaw = run[i - 1].pose.yaw + 0.5 * dbg::angle_diff(run[i].pose.yaw, run[i - 1].pose.yaw);
      EXPECT_NEAR(dbg::angle_diff(travel, mean_yaw + (directions[r] < 0 ? dbg::kPi : 0.0)), 0.0, 1e-3);
    }
  }
  // Every sample lies on the path.
  for (const auto & sample : samples) {
    EXPECT_TRUE(dbg::approx_equal(sample.pose, path.pose_at(sample.s), 1e-9)) << sample.s;
  }
}

TEST(Resample, ShortRunsAndEdgeCases)
{
  // A run shorter than the resolution still has both ends.
  const dbg::Path tiny({0.0, 0.0, 0.0}, {dbg::Segment::straight(0.02)});
  const auto samples = dbp::resample(tiny, kRes);
  ASSERT_EQ(samples.size(), 2U);
  EXPECT_DOUBLE_EQ(samples[1].pose.x, 0.02);

  // Exactly divisible: 1 m in 20 steps, not 21.
  EXPECT_EQ(dbp::resample(dbg::Path({0.0, 0.0, 0.0}, {dbg::Segment::straight(1.0)}), kRes).size(), 21U);

  const dbg::Path empty({1.0, 2.0, 3.0}, {});
  const auto one = dbp::resample(empty, kRes);
  ASSERT_EQ(one.size(), 1U);
  EXPECT_TRUE(dbg::approx_equal(one[0].pose, empty.start(), 0.0));

  EXPECT_THROW((void)dbp::resample(tiny, 0.0), std::invalid_argument);
}
