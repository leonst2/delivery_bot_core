// Pixel -> ground point: the camera ray through the pixel (OpenCV camera model, cv::undistortPoints) intersected
// with the ground plane z = 0 of base_link (flat-ground assumption; base_link's origin is on the ground).
#pragma once

#include <array>
#include <optional>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace delivery_bot_side_vision
{

struct CameraModel
{
  cv::Matx33d camera_matrix = cv::Matx33d::eye();  // K from camera_info
  std::vector<double> distortion;                  // D from camera_info (plumb_bob); empty = none

  // From camera_info's row-major K and D.
  static CameraModel from_camera_info(const std::array<double, 9> & k, const std::vector<double> & d);
};

struct GroundProjectorParams
{
  double min_range = 2.0;   // m, horizontal distance from the camera
  double max_range = 12.0;  // m
};

class GroundProjector
{
public:
  // base_from_optical: the camera's optical frame (z forward, x right, y down) in base_link.
  GroundProjector(CameraModel model, const Eigen::Isometry3d & base_from_optical, GroundProjectorParams params);

  // The ground point (base_link) seen at `pixel` (pixel-edge coordinates as in Blob::contact), or nullopt if the
  // ray doesn't hit the ground or the point is outside [min_range, max_range].
  [[nodiscard]] std::optional<Eigen::Vector3d> project(const cv::Point2d & pixel) const;

private:
  CameraModel model_;
  Eigen::Isometry3d base_from_optical_;
  GroundProjectorParams params_;
};

}  // namespace delivery_bot_side_vision
