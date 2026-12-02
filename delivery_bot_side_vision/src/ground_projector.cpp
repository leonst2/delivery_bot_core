#include "delivery_bot_side_vision/ground_projector.hpp"

#include <cmath>
#include <utility>

#include <opencv2/calib3d.hpp>

namespace delivery_bot_side_vision
{

CameraModel CameraModel::from_camera_info(const std::array<double, 9> & k, const std::vector<double> & d)
{
  CameraModel model;
  model.camera_matrix = cv::Matx33d(k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7], k[8]);
  // An all-zero D is the same as none; skip it so cv::undistortPoints only normalises.
  for (const double value : d) {
    if (value != 0.0) {
      model.distortion = d;
      break;
    }
  }
  return model;
}

GroundProjector::GroundProjector(
  CameraModel model, const Eigen::Isometry3d & base_from_optical, GroundProjectorParams params)
: model_(std::move(model)),
  base_from_optical_(base_from_optical),
  params_(params)
{
}

std::optional<Eigen::Vector3d> GroundProjector::project(const cv::Point2d & pixel) const
{
  // Pixel-edge coordinates -> OpenCV's pixel-centre convention.
  const std::vector<cv::Point2d> distorted{cv::Point2d(pixel.x - 0.5, pixel.y - 0.5)};
  std::vector<cv::Point2d> normalised;
  cv::undistortPoints(distorted, normalised, model_.camera_matrix, model_.distortion);

  const Eigen::Vector3d origin = base_from_optical_.translation();
  const Eigen::Vector3d ray = base_from_optical_.linear() * Eigen::Vector3d(normalised[0].x, normalised[0].y, 1.0);
  if (ray.z() > -1e-9 || origin.z() <= 0.0) {
    return std::nullopt;  // at or above the horizon, or the camera isn't above the ground
  }
  const Eigen::Vector3d point = origin + ((-origin.z() / ray.z()) * ray);
  const double range = std::hypot(point.x() - origin.x(), point.y() - origin.y());
  if (range < params_.min_range || range > params_.max_range) {
    return std::nullopt;
  }
  return Eigen::Vector3d(point.x(), point.y(), 0.0);
}

}  // namespace delivery_bot_side_vision
