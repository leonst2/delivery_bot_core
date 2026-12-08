#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <random>
#include <set>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "delivery_bot_stereo/stereo.hpp"

namespace ds = delivery_bot_stereo;
namespace
{

ds::Camera camera(int width, int height, double baseline = 0)
{
  ds::Camera c;
  c.width = width;
  c.height = height;
  const double f = 515;
  const double cx = (width - 1) / 2.0;
  const double cy = (height - 1) / 2.0;
  c.k = {f, 0, cx, 0, f, cy, 0, 0, 1};
  c.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  c.p = {f, 0, cx, -f * baseline, 0, f, cy, 0, 0, 0, 1, 0};
  c.d = {0, 0, 0, 0, 0};
  return c;
}

std::pair<std::vector<std::uint8_t>, std::vector<std::uint8_t>> images(int width, int height, int shift)
{
  std::mt19937 rng(42);
  std::uniform_int_distribution<int> value(0, 255);
  std::vector<std::uint8_t> left(static_cast<std::size_t>(width) * height);
  std::vector<std::uint8_t> right(left.size());
  for (auto & pixel : left) {
    pixel = static_cast<std::uint8_t>(value(rng));
  }
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width - shift; ++x) {
      right[static_cast<std::size_t>(y) * width + x] = left[static_cast<std::size_t>(y) * width + x + shift];
    }
  }
  return {left, right};
}

}  // namespace

TEST(Rectification, ParallelCameraIsIdentity)
{
  const auto c = camera(128, 96);
  const auto map = ds::rectification_map(c);
  for (int y = 0; y < c.height; ++y) {
    for (int x = 0; x < c.width; ++x) {
      const auto p = map[static_cast<std::size_t>(y) * c.width + x];
      EXPECT_NEAR(p.x, x, 1e-5);
      EXPECT_NEAR(p.y, y, 1e-5);
    }
  }
}

TEST(Rectification, BilinearInterpolatesAndRejectsBadCalibration)  // NOLINT(readability-function-cognitive-complexity)
{
  auto c = camera(4, 4);
  auto map = ds::rectification_map(c);
  std::vector<std::uint8_t> rgb(std::size_t{4} * 4 * 3);
  for (int y = 0; y < 4; ++y) {
    for (int x = 0; x < 4; ++x) {
      for (int channel = 0; channel < 3; ++channel) {
        rgb[(static_cast<std::size_t>(y) * 4 + x) * 3 + channel] = static_cast<std::uint8_t>(x * 20 + y * 40);
      }
    }
  }
  map[0] = {0.5F, 0.5F};
  EXPECT_EQ(ds::rectify_gray(rgb, 12, c, map)[0], 30);
  c.k[0] = 0;
  EXPECT_THROW(ds::rectification_map(c), std::invalid_argument);
}

TEST(Rectification, InvalidInputPixelsInvalidateTheirMatchingWindow)
{
  const auto c = camera(32, 24);
  auto map = ds::rectification_map(c);
  map[12 * 32 + 16] = {-1.0F, 12.0F};
  const auto valid = ds::rectification_validity(c, map, 2);
  EXPECT_EQ(valid[12 * 32 + 16], 0);
  EXPECT_EQ(valid[12 * 32 + 14], 0);
  EXPECT_EQ(valid[12 * 32 + 13], 1);
}

TEST(Matching, KnownDepthAndOcclusions)  // NOLINT(readability-function-cognitive-complexity)
{
  constexpr int width = 320;
  constexpr int height = 240;
  const auto left = camera(width, height);
  const auto right = camera(width, height, 0.062);
  for (const int shift : {4, 8, 16}) {
    auto pair = images(width, height, shift);
    // An occluded region in the right image has no valid corresponding texture.
    for (int y = 60; y < 100; ++y) {
      for (int x = 100; x < 140; ++x) {
        pair.second[static_cast<std::size_t>(y) * width + x] = 127;
      }
    }
    const auto disp = ds::match(pair.first, pair.second, width, height, {});
    std::vector<double> errors;
    int bad = 0;
    for (int y = 10; y < height - 10; ++y) {
      for (int x = 60; x < width - 10; ++x) {
        const float d = disp[static_cast<std::size_t>(y) * width + x];
        if (std::isfinite(d)) {
          const double error = std::abs(static_cast<double>(shift) / d - 1);
          errors.push_back(error);
          bad += static_cast<int>(error > 0.2);
        }
      }
    }
    ASSERT_GT(errors.size(), 10000U);
    std::sort(errors.begin(), errors.end());
    EXPECT_LT(errors[errors.size() / 2], 0.05);
    EXPECT_LT(static_cast<double>(bad) / errors.size(), 0.02);
    (void)left;
    (void)right;
  }
}

TEST(Matching, TexturelessHasNoReliableMatches)
{
  const std::vector<std::uint8_t> image(std::size_t{160} * 120, 127);
  const auto result = ds::match(image, image, 160, 120, {});
  EXPECT_EQ(std::count_if(result.begin(), result.end(), [](float d) { return std::isfinite(d); }), 0);
}

TEST(Matching, RequiresEnoughDisparitiesForUniqueness)  // NOLINT(readability-function-cognitive-complexity)
{
  constexpr int width = 80;
  constexpr int height = 60;
  const auto pair = images(width, height, 2);
  ds::MatcherParams params;
  for (const int maximum : {1, 2, 3}) {
    params.max_disparity = maximum;
    EXPECT_THROW(ds::match(pair.first, pair.second, width, height, params), std::invalid_argument);
  }
  params.max_disparity = 4;
  const auto result = ds::match(pair.first, pair.second, width, height, params);
  EXPECT_GT(
    std::count_if(result.begin(), result.end(), [](float d) { return std::isfinite(d) && std::abs(d - 2.0F) < 0.5F; }),
    1000);
  const std::vector<std::uint8_t> flat(static_cast<std::size_t>(width) * height, 127);
  const auto ambiguous = ds::match(flat, flat, width, height, params);
  EXPECT_EQ(std::count_if(ambiguous.begin(), ambiguous.end(), [](float d) { return std::isfinite(d); }), 0);
}

TEST(Matching, IndependentImagesDoNotCreateReliableMatches)
{
  auto pair = images(320, 240, 8);
  std::mt19937 rng(173);
  for (auto & value : pair.second) {
    value = static_cast<std::uint8_t>(rng() & 255U);
  }
  const auto disparity = ds::match(pair.first, pair.second, 320, 240, {});
  const auto valid = std::count_if(disparity.begin(), disparity.end(), [](float d) { return std::isfinite(d); });
  std::printf("independent images: %td false matches of %zu pixels\n", valid, disparity.size());
  EXPECT_LT(valid, disparity.size() / 50);
}

TEST(Matching, SubpixelDepthBetweenTwoAndEightMetres)  // NOLINT(readability-function-cognitive-complexity)
{
  constexpr int width = 320;
  constexpr int height = 240;
  for (const double shift : {4.25, 4.4, 4.5, 4.75, 6.4, 10.3, 15.8}) {
    auto pair = images(width, height, 0);
    const int whole = static_cast<int>(shift);
    const double fraction = shift - whole;
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width - whole - 1; ++x) {
        const auto i = static_cast<std::size_t>(y) * width + x;
        pair.second[i] = static_cast<std::uint8_t>(
          std::lround((1 - fraction) * pair.first[i + whole] + fraction * pair.first[i + whole + 1]));
      }
    }
    const auto disp = ds::match(pair.first, pair.second, width, height, {});
    std::vector<double> errors;
    for (int y = 10; y < height - 10; ++y) {
      for (int x = 60; x < width - 10; ++x) {
        const float d = disp[static_cast<std::size_t>(y) * width + x];
        if (std::isfinite(d)) {
          errors.push_back(std::abs(shift / d - 1));
        }
      }
    }
    ASSERT_GT(errors.size(), 10000U) << shift;
    std::sort(errors.begin(), errors.end());
    std::printf(
      "shift %.2f: median depth error %.3f%%, valid %zu\n", shift, 100 * errors[errors.size() / 2], errors.size());
    EXPECT_LT(errors[errors.size() / 2], 0.05) << shift;
    EXPECT_LT(
      static_cast<double>(std::count_if(errors.begin(), errors.end(), [](double e) { return e > 0.2; })) /
        errors.size(),
      0.02)
      << shift;
  }
}

TEST(Cloud, RemovesGroundAndDeduplicatesVoxels)
{
  const auto left = camera(160, 120);
  const auto right = camera(160, 120, 0.062);
  const std::vector<float> disparity(std::size_t{160} * 120, 8);
  Eigen::Isometry3d base = Eigen::Isometry3d::Identity();
  base.translation().z() = -4;
  EXPECT_TRUE(ds::point_cloud(disparity, left, right, base, 0.05, 0.08, 20).empty());
  base.translation().z() = 0;
  const auto points = ds::point_cloud(disparity, left, right, base, 0.05, 0.08, 20);
  ASSERT_FALSE(points.empty());
  std::set<std::tuple<int, int, int>> voxels;
  for (const auto & p : points) {
    EXPECT_GT(p.z(), 0.08);
    EXPECT_TRUE(voxels
                  .emplace(
                    static_cast<int>(std::floor(p.x() / 0.05)), static_cast<int>(std::floor(p.y() / 0.05)),
                    static_cast<int>(std::floor(p.z() / 0.05)))
                  .second);
  }
}

TEST(Performance, FiveHertzAt640By480)
{
  const auto pair = images(640, 480, 8);
  const auto left = camera(640, 480);
  const auto right = camera(640, 480, 0.062);
  const auto map_left = ds::rectification_map(left);
  const auto map_right = ds::rectification_map(right);
  std::vector<std::uint8_t> rgb_left(pair.first.size() * 3);
  std::vector<std::uint8_t> rgb_right(pair.second.size() * 3);
  for (std::size_t i = 0; i < pair.first.size(); ++i) {
    for (int channel = 0; channel < 3; ++channel) {
      rgb_left[3 * i + channel] = pair.first[i];
      rgb_right[3 * i + channel] = pair.second[i];
    }
  }
  const auto start = std::chrono::steady_clock::now();
  const auto l = ds::rectify_gray(rgb_left, 640 * 3, left, map_left);
  const auto r = ds::rectify_gray(rgb_right, 640 * 3, right, map_right);
  const auto result = ds::match(l, r, 640, 480, {});
  const auto points = ds::point_cloud(result, left, right, Eigen::Isometry3d::Identity(), 0.05, 0.08, 20);
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  std::printf("640x480 full pipeline: %.3f seconds, %zu points\n", seconds, points.size());
  EXPECT_FALSE(result.empty());
  EXPECT_FALSE(points.empty());
  if (std::getenv("CI") == nullptr) {
    EXPECT_LT(seconds, 0.2);
  }
}
