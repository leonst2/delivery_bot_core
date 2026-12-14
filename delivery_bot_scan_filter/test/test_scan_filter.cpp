#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

#include "delivery_bot_scan_filter/scan_filter.hpp"

namespace dbs = delivery_bot_scan_filter;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kNan = std::numeric_limits<float>::quiet_NaN();

// The URDF mounting point of the lidar.
const dbs::SensorPose kPose{0.455, 0.0, 0.5146, 0.0};

dbs::ScanGeometry full_circle(int beams = 360) { return {-kPi, 2.0 * kPi / beams, 0.05, 12.0}; }

// Every filter off, so a test enables exactly the stage it checks.
dbs::ScanFilterParams all_off()
{
  dbs::ScanFilterParams p;
  p.range_enabled = false;
  p.masks_enabled = false;
  p.footprint_enabled = false;
  p.ground_enabled = false;
  p.median_enabled = false;
  p.isolation_enabled = false;
  return p;
}

std::vector<std::uint8_t> run(
  const dbs::ScanFilterParams & params, const std::vector<float> & ranges, const dbs::SensorPose & pose = kPose,
  int beams = 360)
{
  dbs::ScanFilter filter(params);
  std::vector<std::uint8_t> keep;
  filter.apply(full_circle(beams), pose, ranges, keep);
  return keep;
}

int kept(const std::vector<std::uint8_t> & keep)
{
  return static_cast<int>(std::count(keep.begin(), keep.end(), std::uint8_t{1}));
}

// Beam i points at angle -180 + i degrees (lidar frame).
std::size_t beam_at_deg(int degrees) { return static_cast<std::size_t>(static_cast<std::int64_t>(degrees) + 180); }

// A 10 x 10 m room around the lidar (x -4 ... 6, y -5 ... 5 in the lidar frame), ranges of the exact walls.
std::vector<float> room(int beams = 360)
{
  const dbs::ScanGeometry g = full_circle(beams);
  std::vector<float> ranges(static_cast<std::size_t>(beams));
  for (int i = 0; i < beams; ++i) {
    const double c = std::cos(g.angle_min + i * g.angle_increment);
    const double s = std::sin(g.angle_min + i * g.angle_increment);
    const double wall_x = c > 0.0 ? 6.0 : -4.0;
    const double wall_y = s > 0.0 ? 5.0 : -5.0;
    const double tx = std::fabs(c) < 1e-9 ? 1e9 : wall_x / c;
    const double ty = std::fabs(s) < 1e-9 ? 1e9 : wall_y / s;
    ranges[static_cast<std::size_t>(i)] = static_cast<float>(std::min(tx, ty));
  }
  return ranges;
}

std::vector<float> uniform(float range, int beams = 360)
{
  return std::vector<float>(static_cast<std::size_t>(beams), range);
}

}  // namespace

TEST(Validity, NanInfiniteAndOutOfRangeNeverKept)
{
  std::vector<float> ranges = uniform(5.0F);
  ranges[10] = kNan;
  ranges[20] = kInf;
  ranges[30] = -kInf;
  ranges[40] = 0.0F;
  ranges[50] = -1.0F;
  ranges[60] = 0.01F;  // below range_min 0.05
  ranges[70] = 50.0F;  // above range_max 12
  for (const dbs::ScanFilterParams & params : {all_off(), dbs::ScanFilterParams{}}) {
    const auto keep = run(params, ranges);
    for (const std::size_t i : {10U, 20U, 30U, 40U, 50U, 60U, 70U}) {
      EXPECT_EQ(keep[i], 0) << "beam " << i;
    }
    EXPECT_EQ(keep[100], 1);
  }
}

TEST(Validity, KeepsEveryValidBeamWhenAllStagesAreOff) { EXPECT_EQ(kept(run(all_off(), uniform(5.0F))), 360); }

TEST(Validity, EmptyScan) { EXPECT_TRUE(run(all_off(), {}).empty()); }

TEST(Range, ExtraLimitsApplyOnlyWhenEnabled)
{
  dbs::ScanFilterParams p = all_off();
  p.min_range = 1.0;
  p.max_range = 8.0;
  std::vector<float> ranges = uniform(5.0F);
  ranges[0] = 0.5F;
  ranges[1] = 9.0F;

  p.range_enabled = true;
  auto keep = run(p, ranges);
  EXPECT_EQ(keep[0], 0);
  EXPECT_EQ(keep[1], 0);
  EXPECT_EQ(kept(keep), 358);

  p.range_enabled = false;
  EXPECT_EQ(kept(run(p, ranges)), 360);
}

TEST(AngularMask, HidesTheSector)
{
  dbs::ScanFilterParams p = all_off();
  p.masks_enabled = true;
  p.masks = {{79.5 * kPi / 180.0, 100.5 * kPi / 180.0}};  // half degrees: no beam sits on an edge
  const auto keep = run(p, uniform(5.0F));
  EXPECT_EQ(keep[beam_at_deg(79)], 1);
  for (int deg = 80; deg <= 100; ++deg) {
    EXPECT_EQ(keep[beam_at_deg(deg)], 0) << deg << " deg";
  }
  EXPECT_EQ(keep[beam_at_deg(101)], 1);
  EXPECT_EQ(kept(keep), 360 - 21);
}

TEST(AngularMask, SectorMayWrapAroundPi)
{
  dbs::ScanFilterParams p = all_off();
  p.masks_enabled = true;
  p.masks = {{169.5 * kPi / 180.0, -169.5 * kPi / 180.0}};  // 170 ... 190 deg through the back
  const auto keep = run(p, uniform(5.0F));
  EXPECT_EQ(keep[beam_at_deg(-180)], 0);
  EXPECT_EQ(keep[beam_at_deg(-171)], 0);
  EXPECT_EQ(keep[beam_at_deg(175)], 0);
  EXPECT_EQ(keep[beam_at_deg(160)], 1);
  EXPECT_EQ(keep[beam_at_deg(-160)], 1);
}

TEST(AngularMask, SeveralSectorsAndFullCircle)
{
  dbs::ScanFilterParams p = all_off();
  p.masks_enabled = true;
  p.masks = {{-0.5 * kPi / 180.0, 10.5 * kPi / 180.0}, {-90.5 * kPi / 180.0, -79.5 * kPi / 180.0}};
  EXPECT_EQ(kept(run(p, uniform(5.0F))), 360 - 11 - 11);
  p.masks = {{-kPi, kPi}};
  EXPECT_EQ(kept(run(p, uniform(5.0F))), 0);
}

TEST(AngularMask, DisabledOrEmptyHidesNothing)
{
  dbs::ScanFilterParams p = all_off();
  p.masks = {{-kPi, kPi}};
  p.masks_enabled = false;
  EXPECT_EQ(kept(run(p, uniform(5.0F))), 360);
  p.masks_enabled = true;
  p.masks.clear();
  EXPECT_EQ(kept(run(p, uniform(5.0F))), 360);
}

TEST(Footprint, RemovesHitsOnTheRobotBody)
{
  dbs::ScanFilterParams p = all_off();
  p.footprint_enabled = true;
  p.footprint_padding = 0.0;
  // The lidar sits at x = 0.455: straight ahead the box ends 0.12 m away, straight back 0.54 m, to the side 0.27 m.
  std::vector<float> ranges = uniform(5.0F);
  ranges[beam_at_deg(0)] = 0.10F;       // inside, on the front part
  ranges[beam_at_deg(180 - 1)] = 0.5F;  // inside, towards the rear axle
  ranges[beam_at_deg(90)] = 0.25F;      // inside, left side
  ranges[beam_at_deg(-90)] = 0.30F;     // outside, right side (y = -0.30 < -0.27)
  ranges[beam_at_deg(10)] = 0.30F;      // outside in front (x = 0.455 + 0.295 > 0.575)
  const auto keep = run(p, ranges);
  EXPECT_EQ(keep[beam_at_deg(0)], 0);
  EXPECT_EQ(keep[beam_at_deg(179)], 0);
  EXPECT_EQ(keep[beam_at_deg(90)], 0);
  EXPECT_EQ(keep[beam_at_deg(-90)], 1);
  EXPECT_EQ(keep[beam_at_deg(10)], 1);
  EXPECT_EQ(kept(keep), 357);
}

TEST(Footprint, PaddingGrowsTheMask)
{
  dbs::ScanFilterParams p = all_off();
  p.footprint_enabled = true;
  std::vector<float> ranges = uniform(5.0F);
  ranges[beam_at_deg(0)] = 0.15F;  // 3 cm in front of the box
  p.footprint_padding = 0.0;
  EXPECT_EQ(run(p, ranges)[beam_at_deg(0)], 1);
  p.footprint_padding = 0.05;
  EXPECT_EQ(run(p, ranges)[beam_at_deg(0)], 0);
}

TEST(Footprint, UsesTheSensorPose)
{
  dbs::ScanFilterParams p = all_off();
  p.footprint_enabled = true;
  p.footprint_padding = 0.0;
  std::vector<float> ranges = uniform(5.0F);
  ranges[beam_at_deg(0)] = 0.30F;
  EXPECT_EQ(run(p, ranges, {0.455, 0.0, 0.5, 0.0})[beam_at_deg(0)], 1);  // x = 0.755, in front of the robot
  EXPECT_EQ(run(p, ranges, {0.455, 0.0, 0.5, kPi})[beam_at_deg(0)], 0);  // lidar turned around: x = 0.155
}

TEST(Footprint, DisabledKeepsEverything)
{
  const std::vector<float> ranges = uniform(0.2F);
  EXPECT_EQ(kept(run(all_off(), ranges)), 360);
}

namespace
{

// The lidar of a base tilted by roll / pitch (deg), mounted as in the URDF.
dbs::SensorPose tilted(double roll_deg, double pitch_deg)
{
  dbs::SensorPose pose = kPose;
  pose.base_roll = roll_deg * kPi / 180.0;
  pose.base_pitch = pitch_deg * kPi / 180.0;
  return pose;
}

// Height above the ground of the point `range` along beam i (level mount, yaw 0, as kPose).
double hit_height(const dbs::SensorPose & pose, int beam, double range)
{
  const dbs::ScanGeometry g = full_circle();
  const double angle = g.angle_min + beam * g.angle_increment;
  const double x = pose.x + range * std::cos(angle);
  const double y = pose.y + range * std::sin(angle);
  return -std::sin(pose.base_pitch) * x + std::cos(pose.base_pitch) * std::sin(pose.base_roll) * y +
         std::cos(pose.base_pitch) * std::cos(pose.base_roll) * pose.z;
}

// Ranges of a flat, endless floor seen by the tilted lidar (inf where a beam doesn't come down within range_max).
std::vector<float> floor_scan(const dbs::SensorPose & pose)
{
  const dbs::ScanGeometry g = full_circle();
  std::vector<float> ranges(360, kInf);
  for (int i = 0; i < 360; ++i) {
    const double h0 = hit_height(pose, i, 0.0);
    const double slope = hit_height(pose, i, 1.0) - h0;  // height change per metre along the beam
    if (slope < 0.0 && -h0 / slope < g.range_max) {
      ranges[static_cast<std::size_t>(i)] = static_cast<float>(-h0 / slope);
    }
  }
  return ranges;
}

dbs::ScanFilterParams ground_only()
{
  dbs::ScanFilterParams p = all_off();
  p.ground_enabled = true;
  return p;
}

}  // namespace

TEST(Ground, LevelBaseKeepsEverything)
{
  EXPECT_EQ(kept(run(ground_only(), room())), 360);
  EXPECT_EQ(kept(run(dbs::ScanFilterParams{}, room(), tilted(0.0, 0.0))), 360);
}

// Card: a tilt of a few degrees makes the floor an obstacle; the stage removes every floor hit.
TEST(Ground, FloorHitsOfATiltedBaseAreRemoved)
{
  for (const auto & [roll, pitch] :
       std::vector<std::pair<double, double>>{{0.0, 3.0}, {0.0, 5.0}, {3.0, 0.0}, {-3.0, 0.0}, {2.0, 4.0}}) {
    const dbs::SensorPose pose = tilted(roll, pitch);
    const std::vector<float> ranges = floor_scan(pose);
    const int hits = static_cast<int>(std::count_if(ranges.begin(), ranges.end(), [](float r) { return r < kInf; }));
    ASSERT_GT(hits, 0) << "roll " << roll << " pitch " << pitch;
    EXPECT_EQ(kept(run(all_off(), ranges, pose)), hits);  // the stage off: the floor is an obstacle
    EXPECT_EQ(kept(run(ground_only(), ranges, pose)), 0) << "roll " << roll << " pitch " << pitch;
    EXPECT_EQ(kept(run(dbs::ScanFilterParams{}, ranges, pose)), 0);
  }
}

// A 5 deg nose-down base hits the floor ahead at about 5.4 m; a wall in front of that is still an obstacle.
TEST(Ground, WallsAndLowObstaclesSurvive)
{
  const dbs::SensorPose pose = tilted(0.0, 5.0);
  const int ahead = static_cast<int>(beam_at_deg(0));
  std::vector<float> ranges = floor_scan(pose);
  ranges[beam_at_deg(0)] = 3.0F;  // a wall at 3 m: the beam meets it about 0.21 m above the ground
  ASSERT_GT(hit_height(pose, ahead, 3.0), 0.15);
  EXPECT_EQ(run(ground_only(), ranges, pose)[beam_at_deg(0)], 1);

  // Where the beam is 0.12 m above the ground (a low box) it is kept; at 0.05 m (a curb) it is ground.
  const double s = std::sin(pose.base_pitch);
  const double c = std::cos(pose.base_pitch);
  const auto range_at_height = [&](double h) { return static_cast<float>((c * pose.z - h) / s - pose.x); };
  ranges[beam_at_deg(0)] = range_at_height(0.12);
  EXPECT_EQ(run(ground_only(), ranges, pose)[beam_at_deg(0)], 1);
  ranges[beam_at_deg(0)] = range_at_height(0.05);
  EXPECT_EQ(run(ground_only(), ranges, pose)[beam_at_deg(0)], 0);
}

TEST(Ground, MinimumHeightIsConfigurable)
{
  const dbs::SensorPose pose = tilted(0.0, 5.0);
  std::vector<float> ranges = uniform(kInf);
  const double s = std::sin(pose.base_pitch);
  const double c = std::cos(pose.base_pitch);
  ranges[beam_at_deg(0)] = static_cast<float>((c * pose.z - 0.12) / s - pose.x);  // 0.12 m above the ground
  dbs::ScanFilterParams p = ground_only();
  EXPECT_EQ(run(p, ranges, pose)[beam_at_deg(0)], 1);
  p.ground_min_height = 0.15;
  EXPECT_EQ(run(p, ranges, pose)[beam_at_deg(0)], 0);
  p.ground_enabled = false;
  EXPECT_EQ(run(p, ranges, pose)[beam_at_deg(0)], 1);
}

TEST(Median, RemovesSpikesButKeepsSlopes)
{
  dbs::ScanFilterParams p = all_off();
  p.median_enabled = true;
  std::vector<float> ranges(360);
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    ranges[i] = 3.0F + 0.05F * static_cast<float>(i % 100);  // saw tooth of oblique walls
  }
  ranges[210] += 1.5F;
  ranges[260] -= 1.0F;
  const auto keep = run(p, ranges);
  EXPECT_EQ(keep[210], 0);
  EXPECT_EQ(keep[260], 0);
  EXPECT_EQ(keep[150], 1);
  EXPECT_EQ(keep[215], 1);
  EXPECT_GE(kept(keep), 360 - 2 - 6);  // the jumps of the saw tooth may cost a few beams
}

TEST(Median, DisabledKeepsTheSpike)
{
  std::vector<float> ranges = uniform(5.0F);
  ranges[200] = 9.0F;
  EXPECT_EQ(run(all_off(), ranges)[200], 1);
}

TEST(Median, WindowSizeMustBeOdd)
{
  dbs::ScanFilterParams p;
  p.median_window = 4;
  EXPECT_THROW(dbs::ScanFilter{p}, std::invalid_argument);
  p.median_window = 1;
  EXPECT_THROW(dbs::ScanFilter{p}, std::invalid_argument);
}

TEST(Isolation, RemovesSinglePointsAndKeepsSurfaces)
{
  dbs::ScanFilterParams p = all_off();
  p.isolation_enabled = true;
  std::vector<float> ranges(360, kInf);
  for (int i = 100; i < 140; ++i) {
    ranges[static_cast<std::size_t>(i)] = 4.0F;  // a wall segment
  }
  ranges[200] = 4.0F;  // one lonely point
  ranges[300] = 4.0F;  // a pair of beams at very different ranges next to each other
  ranges[301] = 8.0F;
  const auto keep = run(p, ranges);
  EXPECT_EQ(keep[200], 0);
  EXPECT_EQ(keep[300], 0);
  EXPECT_EQ(keep[301], 0);
  for (int i = 100; i < 140; ++i) {
    EXPECT_EQ(keep[static_cast<std::size_t>(i)], 1) << i;
  }
}

TEST(Isolation, SeamOfAFullCircleCountsAsNeighbours)
{
  dbs::ScanFilterParams p = all_off();
  p.isolation_enabled = true;
  std::vector<float> ranges(360, kInf);
  ranges[0] = 4.0F;
  ranges[359] = 4.0F;
  const auto keep = run(p, ranges);
  EXPECT_EQ(keep[0], 1);
  EXPECT_EQ(keep[359], 1);
}

TEST(Isolation, MinimumNeighboursIsConfigurable)
{
  dbs::ScanFilterParams p = all_off();
  p.isolation_enabled = true;
  p.isolation_min_neighbors = 2;
  std::vector<float> ranges(360, kInf);
  ranges[100] = ranges[101] = 4.0F;  // a pair: one neighbour each
  for (int i = 200; i < 210; ++i) {
    ranges[static_cast<std::size_t>(i)] = 4.0F;
  }
  const auto keep = run(p, ranges);
  EXPECT_EQ(keep[100], 0);
  EXPECT_EQ(keep[205], 1);
}

TEST(Isolation, DisabledKeepsLonelyPoints)
{
  std::vector<float> ranges(360, kInf);
  ranges[200] = 4.0F;
  EXPECT_EQ(run(all_off(), ranges)[200], 1);
}

TEST(Points, AreInBaseLinkWithIntensity)
{
  const dbs::ScanGeometry g = full_circle();
  std::vector<float> ranges(360, kInf);
  std::vector<float> intensities(360, 0.0F);
  ranges[beam_at_deg(0)] = 2.0F;
  intensities[beam_at_deg(0)] = 7.0F;
  ranges[beam_at_deg(90)] = 1.0F;
  std::vector<std::uint8_t> keep(360, 0);
  keep[beam_at_deg(0)] = 1;
  keep[beam_at_deg(90)] = 1;
  std::vector<dbs::Point> points;
  dbs::ScanFilter::to_points(g, {1.0, 2.0, 0.5, kPi / 2.0}, ranges, intensities, keep, points);
  ASSERT_EQ(points.size(), 2U);
  // Beam 0 points along the lidar's x axis, which is base_link +y after the 90 degree yaw.
  EXPECT_NEAR(points[0].x, 1.0F, 1e-5);
  EXPECT_NEAR(points[0].y, 4.0F, 1e-5);
  EXPECT_NEAR(points[0].z, 0.5F, 1e-6);
  EXPECT_FLOAT_EQ(points[0].intensity, 7.0F);
  EXPECT_NEAR(points[1].x, 0.0F, 1e-5);  // 1 m to the lidar's left is base_link -x
  EXPECT_NEAR(points[1].y, 2.0F, 1e-5);

  dbs::ScanFilter::to_points(g, kPose, ranges, {}, keep, points);
  EXPECT_FLOAT_EQ(points[0].intensity, 0.0F);
}

TEST(Points, NoReturnRaysExcludeMaskedAndInvalidBeams)
{
  dbs::ScanFilterParams p = all_off();
  p.masks_enabled = true;
  p.masks = {{0.5, 1.5}};
  p.range_enabled = true;
  p.max_range = 4.0;
  dbs::ScanFilter filter(p);
  const dbs::ScanGeometry geometry{0.0, 1.0, 0.05, 12.0};
  const std::vector<float> ranges{kInf, kInf, 12.0F, kNan, -kInf, 13.0F, 2.0F};
  std::vector<std::uint8_t> keep;
  filter.apply(geometry, {1.0, 2.0, 0.5, 0.0}, ranges, keep);
  EXPECT_EQ(keep[2], 0);
  std::vector<dbs::Point> points;
  filter.no_return_points(geometry, {1.0, 2.0, 0.5, 0.0}, ranges, points);
  ASSERT_EQ(points.size(), 2U);
  EXPECT_NEAR(points[0].x, 5.0, 1e-5);
  EXPECT_NEAR(points[0].y, 2.0, 1e-5);
  EXPECT_NEAR(points[1].x, 1.0 + 4.0 * std::cos(2.0), 1e-5);
  EXPECT_NEAR(points[1].y, 2.0 + 4.0 * std::sin(2.0), 1e-5);
  EXPECT_EQ(keep[6], 1);
  filter.no_return_points({0.0, 1.0, 0.05, std::numeric_limits<double>::infinity()}, kPose, ranges, points);
  EXPECT_TRUE(points.empty());
}

// Acceptance: >= 99 % of the spurious returns removed, < 1 % of the valid returns lost, nothing invalid left.
TEST(Acceptance, SyntheticNoiseIsRemovedAndValidReturnsSurvive)  // NOLINT(readability-function-cognitive-complexity)
{
  std::mt19937 rng(42);
  std::normal_distribution<float> sensor_noise(0.0F, 0.01F);
  std::uniform_real_distribution<float> unit(0.0F, 1.0F);
  const std::vector<float> truth = room();
  dbs::ScanFilter filter;
  std::vector<std::uint8_t> keep;

  long spurious = 0;
  long spurious_kept = 0;
  long valid = 0;
  long valid_lost = 0;
  long invalid_kept = 0;
  for (int scan = 0; scan < 300; ++scan) {
    std::vector<float> ranges = truth;
    std::vector<int> kind(360, 0);  // 0 valid, 1 spurious return, 2 invalid reading
    for (std::size_t i = 0; i < ranges.size(); ++i) {
      const float u = unit(rng);
      if (u < 0.05F) {  // a spurious return somewhere in front of or behind the wall, at least 1 m off
        float spike = 0.5F + 11.0F * unit(rng);
        while (std::fabs(spike - truth[i]) < 1.0F) {
          spike = 0.5F + 11.0F * unit(rng);
        }
        ranges[i] = spike;
        kind[i] = 1;
      } else if (u < 0.07F) {
        ranges[i] = kNan;
        kind[i] = 2;
      } else if (u < 0.09F) {
        ranges[i] = kInf;
        kind[i] = 2;
      } else if (u < 0.11F) {
        ranges[i] = unit(rng) < 0.5F ? 0.01F : 60.0F;  // outside [range_min, range_max]
        kind[i] = 2;
      } else {
        ranges[i] += sensor_noise(rng);
      }
    }
    filter.apply(full_circle(), kPose, ranges, keep);
    for (std::size_t i = 0; i < ranges.size(); ++i) {
      if (kind[i] == 1) {
        ++spurious;
        spurious_kept += keep[i];
      } else if (kind[i] == 2) {
        invalid_kept += keep[i];
      } else {
        ++valid;
        valid_lost += 1 - keep[i];
      }
    }
  }
  std::printf("spurious kept %ld / %ld, valid lost %ld / %ld\n", spurious_kept, spurious, valid_lost, valid);
  EXPECT_EQ(invalid_kept, 0);
  EXPECT_LE(spurious_kept, spurious / 100);
  EXPECT_LT(valid_lost, valid / 100);
}

TEST(Acceptance, CleanRoomLosesNothing) { EXPECT_EQ(kept(run(dbs::ScanFilterParams{}, room())), 360); }

TEST(Determinism, IdenticalInputGivesIdenticalOutput)  // NOLINT(readability-function-cognitive-complexity)
{
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> noise(-0.3F, 0.3F);
  std::vector<float> ranges = room();
  for (float & r : ranges) {
    r += noise(rng);
  }
  dbs::ScanFilter a;
  dbs::ScanFilter b;
  std::vector<std::uint8_t> first;
  std::vector<std::uint8_t> second;
  std::vector<std::uint8_t> third;
  a.apply(full_circle(), kPose, ranges, first);
  a.apply(full_circle(), kPose, ranges, second);  // reused buffers
  b.apply(full_circle(), kPose, ranges, third);
  EXPECT_EQ(first, second);
  EXPECT_EQ(first, third);

  std::vector<dbs::Point> p1;
  std::vector<dbs::Point> p2;
  dbs::ScanFilter::to_points(full_circle(), kPose, ranges, {}, first, p1);
  dbs::ScanFilter::to_points(full_circle(), kPose, ranges, {}, third, p2);
  ASSERT_EQ(p1.size(), p2.size());
  for (std::size_t i = 0; i < p1.size(); ++i) {
    EXPECT_EQ(p1[i].x, p2[i].x);
    EXPECT_EQ(p1[i].y, p2[i].y);
  }
}

// Card: < 1 ms per 360-beam scan. Measured with every stage on, on a noisy scan.
TEST(Performance, UnderOneMillisecondPerScan)
{
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> unit(0.0F, 1.0F);
  std::vector<float> ranges = room();
  for (float & r : ranges) {
    if (unit(rng) < 0.1F) {
      r = 0.5F + 11.0F * unit(rng);
    }
  }
  dbs::ScanFilterParams p;
  p.masks = {{0.5, 0.8}};
  dbs::ScanFilter filter(p);
  std::vector<std::uint8_t> keep;
  std::vector<dbs::Point> points;
  filter.apply(full_circle(), kPose, ranges, keep);  // grow the buffers

  constexpr int kRuns = 2000;
  double worst = 0.0;
  double total = 0.0;
  for (int run_index = 0; run_index < kRuns; ++run_index) {
    const auto start = std::chrono::steady_clock::now();
    filter.apply(full_circle(), kPose, ranges, keep);
    dbs::ScanFilter::to_points(full_circle(), kPose, ranges, {}, keep, points);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    worst = std::max(worst, ms);
    total += ms;
  }
  std::printf("360 beams: mean %.4f ms, worst %.4f ms\n", total / kRuns, worst);
  EXPECT_LT(total / kRuns, 1.0);
}
