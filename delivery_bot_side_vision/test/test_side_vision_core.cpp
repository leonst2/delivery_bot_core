// MotionDetector and GroundProjector on synthetic frames (no ROS).

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "delivery_bot_side_vision/ground_projector.hpp"
#include "delivery_bot_side_vision/motion_detector.hpp"
#include "synthetic.hpp"

namespace
{

using delivery_bot_side_vision::Detection;
using delivery_bot_side_vision::DetectorParams;
using delivery_bot_side_vision::GroundProjector;
using delivery_bot_side_vision::GroundProjectorParams;
using delivery_bot_side_vision::MotionDetector;

constexpr double kDt = 0.1;  // s, 10 Hz cameras
constexpr std::int64_t kDtNs = 100'000'000;

GroundProjector projector() { return {synthetic::camera_model(), synthetic::left_camera(), GroundProjectorParams{}}; }

// Feeds frames 0..n-1 and returns the last detection.
std::optional<Detection> run(
  MotionDetector & detector, synthetic::Scene & scene, const std::vector<synthetic::Mover> & movers, int n = 3)
{
  std::optional<Detection> last;
  for (int i = 0; i < n; ++i) {
    last = detector.add(scene.frame(i * kDt, movers), i * kDtNs);
  }
  return last;
}

synthetic::Mover crossing(double range, double speed = 4.0, double bearing = 0.0)
{
  return {synthetic::ground_point(range, bearing), speed * synthetic::across()};
}

TEST(MotionDetector, NeedsThreeFrames)
{
  MotionDetector detector{DetectorParams{}};
  synthetic::Scene scene;
  const std::vector<synthetic::Mover> movers{crossing(5.0)};
  EXPECT_FALSE(detector.add(scene.frame(0.0, movers), 0).has_value());
  EXPECT_FALSE(detector.add(scene.frame(kDt, movers), kDtNs).has_value());
  const auto detection = detector.add(scene.frame(2 * kDt, movers), 2 * kDtNs);
  ASSERT_TRUE(detection.has_value());
  EXPECT_EQ(detection.value_or(Detection{}).stamp, kDtNs);  // the middle frame
}

class Ranges : public ::testing::TestWithParam<double>
{
};

TEST_P(Ranges, CrossingObjectIsFoundAtItsGroundPosition)
{
  const double range = GetParam();
  MotionDetector detector{DetectorParams{}};
  synthetic::Scene scene;
  const auto mover = crossing(range);
  const auto detection = run(detector, scene, {mover});
  ASSERT_TRUE(detection.has_value());
  ASSERT_EQ(detection.value_or(Detection{}).blobs.size(), 1U) << "range " << range;
  const auto point = projector().project(detection.value_or(Detection{}).blobs[0].contact);
  ASSERT_TRUE(point.has_value());
  const Eigen::Vector3d truth = mover.start + (kDt * mover.velocity);  // middle frame
  const double error = (point.value_or(Eigen::Vector3d::Zero()).head<2>() - truth.head<2>()).norm();
  // The card asks for < 0.5 m up to 8 m. One pixel is ~0.13 m on the ground at 5 m, ~0.33 m at 8 m and ~0.5 m
  // at 10 m (camera 0.42 m above the ground, f = 470 px).
  double tolerance = 1.0;
  if (range <= 6.0) {
    tolerance = 0.2;
  } else if (range <= 8.0) {
    tolerance = 0.5;
  }
  EXPECT_LT(error, tolerance) << "range " << range;
  std::printf("range %.1f m: ground error %.3f m\n", range, error);
}

INSTANTIATE_TEST_SUITE_P(SideRanges, Ranges, ::testing::Values(2.5, 4.0, 6.0, 8.0, 10.0));

TEST(MotionDetector, TwoObjectsInFixedOrder)
{
  MotionDetector detector{DetectorParams{}};
  synthetic::Scene scene;
  const auto detection = run(detector, scene, {crossing(9.0, 4.0, 0.25), crossing(4.0, -3.0, -0.3)});
  ASSERT_TRUE(detection.has_value());
  ASSERT_EQ(detection.value_or(Detection{}).blobs.size(), 2U);
  // Sorted by bottom edge: the farther object (higher in the image) first.
  EXPECT_LT(
    detection.value_or(Detection{}).blobs[0].box.y + detection.value_or(Detection{}).blobs[0].box.height,
    detection.value_or(Detection{}).blobs[1].box.y + detection.value_or(Detection{}).blobs[1].box.height);
}

TEST(MotionDetector, StaticSceneWithNoiseGivesNothing)
{
  MotionDetector detector{DetectorParams{}};
  synthetic::Scene scene;
  for (int i = 0; i < 50; ++i) {
    const auto detection = detector.add(scene.frame(i * kDt, {}, 4.0), i * kDtNs);
    if (detection) {
      EXPECT_TRUE(detection.value_or(Detection{}).blobs.empty()) << "frame " << i;
    }
  }
}

TEST(MotionDetector, ParkedObjectGivesNothing)
{
  MotionDetector detector{DetectorParams{}};
  synthetic::Scene scene;
  const auto detection = run(detector, scene, {crossing(5.0, 0.0)}, 10);
  ASSERT_TRUE(detection.has_value());
  EXPECT_TRUE(detection.value_or(Detection{}).blobs.empty());
}

TEST(MotionDetector, TinyBlobsAreRejected)
{
  DetectorParams params;
  params.min_area = 20000;  // an object 9 m away covers ~7000 px
  MotionDetector detector{params};
  synthetic::Scene scene;
  const auto detection = run(detector, scene, {crossing(9.0)});
  ASSERT_TRUE(detection.has_value());
  EXPECT_TRUE(detection.value_or(Detection{}).blobs.empty());
}

TEST(MotionDetector, ResetForgetsTheHistory)
{
  MotionDetector detector{DetectorParams{}};
  synthetic::Scene scene;
  const std::vector<synthetic::Mover> movers{crossing(5.0)};
  ASSERT_TRUE(run(detector, scene, movers).has_value());
  detector.reset();
  EXPECT_EQ(detector.frames(), 0U);
  EXPECT_FALSE(detector.add(scene.frame(1.0, movers), 10 * kDtNs).has_value());
  EXPECT_FALSE(detector.add(scene.frame(1.1, movers), 11 * kDtNs).has_value());
  EXPECT_TRUE(detector.add(scene.frame(1.2, movers), 12 * kDtNs).has_value());
}

TEST(MotionDetector, SizeChangeRestartsTheHistory)
{
  MotionDetector detector{DetectorParams{}};
  const cv::Mat small(100, 100, CV_8UC3, cv::Scalar::all(10));
  const cv::Mat large(200, 200, CV_8UC3, cv::Scalar::all(10));
  detector.add(small, 0);
  detector.add(small, 1);
  EXPECT_FALSE(detector.add(large, 2).has_value());
  EXPECT_EQ(detector.frames(), 1U);
}

TEST(MotionDetector, Deterministic)
{
  auto detect = [] {
    MotionDetector detector{DetectorParams{}};
    synthetic::Scene scene;
    return run(detector, scene, {crossing(4.0), crossing(8.0, -5.0, 0.3)}, 6);
  };
  const auto a = detect();
  const auto b = detect();
  ASSERT_TRUE(a.has_value() && b.has_value());
  const auto first = a.value_or(Detection{}).blobs;
  const auto second = b.value_or(Detection{}).blobs;
  ASSERT_EQ(first.size(), second.size());
  for (std::size_t i = 0; i < first.size(); ++i) {
    EXPECT_EQ(first[i].box, second[i].box);
    EXPECT_EQ(first[i].area, second[i].area);
  }
}

TEST(MotionDetector, InvalidInput)
{
  DetectorParams params;
  params.blur_kernel = 4;
  EXPECT_THROW(MotionDetector{params}, std::invalid_argument);
  MotionDetector detector{DetectorParams{}};
  EXPECT_THROW(detector.add(cv::Mat(10, 10, CV_32FC1), 0), std::invalid_argument);
}

TEST(MotionDetector, FastEnough)
{
  MotionDetector detector{DetectorParams{}};
  synthetic::Scene scene;
  std::vector<cv::Mat> frames;
  frames.reserve(20);
  for (int i = 0; i < 20; ++i) {
    frames.push_back(scene.frame(i * kDt, {crossing(5.0)}));
  }
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 20; ++i) {
    detector.add(frames[i], i * kDtNs);
  }
  const double per_frame = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() / 20.0;
  std::printf("MotionDetector: %.2f ms per 640x360 frame\n", per_frame * 1e3);
  EXPECT_LT(per_frame, 0.05);  // >= 20 Hz; the card needs >= 5 Hz per camera
}

void expect_round_trip(double range, double bearing)
{
  const Eigen::Vector3d truth = synthetic::ground_point(range, bearing);
  const auto pixel = synthetic::project({truth})[0];
  const auto point = projector().project(cv::Point2d(pixel.x + 0.5, pixel.y + 0.5));  // centre -> edge coords
  ASSERT_TRUE(point.has_value()) << range << " " << bearing;
  const Eigen::Vector3d found = point.value_or(Eigen::Vector3d::Ones());
  EXPECT_NEAR((found.head<2>() - truth.head<2>()).norm(), 0.0, 1e-6);
  EXPECT_EQ(found.z(), 0.0);
}

TEST(GroundProjector, PixelsBackToTheirGroundPoints)
{
  for (const double range : {2.5, 5.0, 10.0}) {
    for (const double bearing : {-0.4, 0.0, 0.4}) {
      expect_round_trip(range, bearing);
    }
  }
}

TEST(GroundProjector, RangeAndHorizonGates)
{
  const auto projector_ = projector();
  const auto near = synthetic::project({synthetic::ground_point(1.5, 0.0)})[0];
  EXPECT_FALSE(projector_.project(cv::Point2d(near.x + 0.5, near.y + 0.5)).has_value());
  const auto far = synthetic::project({synthetic::ground_point(15.0, 0.0)})[0];
  EXPECT_FALSE(projector_.project(cv::Point2d(far.x + 0.5, far.y + 0.5)).has_value());
  EXPECT_FALSE(projector_.project(cv::Point2d(320.0, 100.0)).has_value());  // above the horizon (y = 180)
}

TEST(GroundProjector, DistortionIsUsed)
{
  auto model = synthetic::camera_model();
  model.distortion = {-0.2, 0.05, 0.0, 0.0, 0.0};
  const GroundProjector distorted(model, synthetic::left_camera(), GroundProjectorParams{});
  const cv::Point2d corner(540.5, 230.5);  // ~4 m away, far from the image centre
  const auto a = projector().project(corner);
  const auto b = distorted.project(corner);
  ASSERT_TRUE(a.has_value() && b.has_value());
  EXPECT_GT((a.value_or(Eigen::Vector3d::Zero()) - b.value_or(Eigen::Vector3d::Ones())).norm(), 0.05);
}

}  // namespace
