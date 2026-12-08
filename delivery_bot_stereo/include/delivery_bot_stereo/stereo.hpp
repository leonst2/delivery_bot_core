#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include <Eigen/Geometry>

namespace delivery_bot_stereo
{

struct Camera
{
  int width = 0;
  int height = 0;
  std::array<double, 9> k{};
  std::array<double, 9> r{};
  std::array<double, 12> p{};
  std::vector<double> d;
};

struct Pixel
{
  float x;
  float y;
};

// Inverse map from rectified output pixels to the distorted input image.
std::vector<Pixel> rectification_map(const Camera & camera);
std::vector<std::uint8_t> rectification_validity(const Camera & camera, const std::vector<Pixel> & map, int radius);
std::vector<std::uint8_t> rectify_gray(
  const std::vector<std::uint8_t> & rgb, int step, const Camera & camera, const std::vector<Pixel> & map);

struct MatcherParams
{
  int max_disparity = 32;
  int radius = 3;
  int uniqueness = 15;
  float consistency = 1.0F;
  float max_cost = 7.0F;
};

// Invalid pixels are quiet NaNs. Disparities are in rectified pixels.
std::vector<float> match(
  const std::vector<std::uint8_t> & left, const std::vector<std::uint8_t> & right, int width, int height,
  const MatcherParams & params);

// 3D points in base_link, one per voxel, excluding points at or below ground_max_z.
std::vector<Eigen::Vector3f> point_cloud(
  const std::vector<float> & disparity, const Camera & left, const Camera & right,
  const Eigen::Isometry3d & base_from_left, double voxel_size, double ground_max_z, double max_depth);

}  // namespace delivery_bot_stereo
