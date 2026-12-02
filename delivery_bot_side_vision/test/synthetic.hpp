// Synthetic side-camera frames for the tests (the card's mocks): a textured static scene and moving "cyclists",
// drawn from known ground positions through the left side camera's intrinsics and URDF extrinsics.
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "delivery_bot_side_vision/ground_projector.hpp"

namespace synthetic
{

constexpr int kWidth = 640;
constexpr int kHeight = 360;
constexpr double kFocal = 470.0;  // px: 1.2 rad horizontal FOV at 640 px, as the sim's placeholder

inline Eigen::Isometry3d urdf_pose(double x, double y, double z, double roll, double pitch, double yaw)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(x, y, z);
  pose.linear() =
    (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
     Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
  return pose;
}

// base_link -> mono_left_camera -> mono_left_camera_optical_frame, as in the URDF.
inline Eigen::Isometry3d left_camera()
{
  return urdf_pose(0.5326, 0.1575, 0.4180, 0.0, 0.0, 0.3787) * urdf_pose(0.0, 0.0, 0.0, -M_PI / 2, 0.0, -M_PI / 2);
}

inline delivery_bot_side_vision::CameraModel camera_model()
{
  return delivery_bot_side_vision::CameraModel::from_camera_info(
    {kFocal, 0.0, (kWidth - 1) / 2.0, 0.0, kFocal, (kHeight - 1) / 2.0, 0.0, 0.0, 1.0}, {0.0, 0.0, 0.0, 0.0, 0.0});
}

// Pixel (OpenCV centre convention) of points given in base_link.
inline std::vector<cv::Point2d> project(const std::vector<Eigen::Vector3d> & points)
{
  const Eigen::Isometry3d optical_from_base = left_camera().inverse();
  cv::Mat rotation(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      rotation.at<double>(r, c) = optical_from_base.linear()(r, c);
    }
  }
  cv::Mat rvec;
  cv::Rodrigues(rotation, rvec);
  const cv::Vec3d tvec(
    optical_from_base.translation().x(), optical_from_base.translation().y(), optical_from_base.translation().z());
  std::vector<cv::Point3d> object;
  object.reserve(points.size());
  for (const auto & p : points) {
    object.emplace_back(p.x(), p.y(), p.z());
  }
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(object, rvec, tvec, cv::Mat(camera_model().camera_matrix), cv::Mat(), pixels);
  return pixels;
}

// A point `range` m from the camera along a bearing `bearing` rad left of the camera axis, on the ground.
inline Eigen::Vector3d ground_point(double range, double bearing)
{
  const Eigen::Isometry3d camera = urdf_pose(0.5326, 0.1575, 0.4180, 0.0, 0.0, 0.3787);
  const double heading = 0.3787 + bearing;
  return {
    camera.translation().x() + (range * std::cos(heading)), camera.translation().y() + (range * std::sin(heading)),
    0.0};
}

// Unit vector across the camera's view (perpendicular to its axis, on the ground).
inline Eigen::Vector3d across() { return {-std::sin(0.3787), std::cos(0.3787), 0.0}; }

struct Mover
{
  Eigen::Vector3d start;      // ground point of the object's centre (base_link) at t = 0
  Eigen::Vector3d velocity;   // m/s
  double length = 1.8;        // m along the motion
  double height = 1.6;        // m
  std::uint64_t texture = 3;  // seed of the object's stripe colours
};

class Scene
{
public:
  explicit Scene(std::uint64_t seed = 7)
  : rng_(seed)
  {
    // Static background: blurred colour noise (texture), the same in every frame.
    background_.create(kHeight, kWidth, CV_8UC3);
    rng_.fill(background_, cv::RNG::UNIFORM, cv::Scalar::all(0), cv::Scalar::all(256));
    cv::GaussianBlur(background_, background_, cv::Size(9, 9), 0.0);
  }

  // The frame at time t (s): background + per-frame sensor noise + every mover as a striped box.
  cv::Mat frame(double t, const std::vector<Mover> & movers, double noise_sigma = 2.0)
  {
    cv::Mat image = background_.clone();
    for (const auto & mover : movers) {
      draw(image, mover, t);
    }
    if (noise_sigma > 0.0) {
      cv::Mat noise(image.size(), CV_16SC3);
      rng_.fill(noise, cv::RNG::NORMAL, cv::Scalar::all(0), cv::Scalar::all(noise_sigma));
      cv::Mat noisy;
      image.convertTo(noisy, CV_16SC3);
      noisy += noise;
      noisy.convertTo(image, CV_8UC3);
    }
    return image;
  }

private:
  static void draw(cv::Mat & image, const Mover & mover, double t)
  {
    const Eigen::Vector3d centre = mover.start + (t * mover.velocity);
    const Eigen::Vector3d along = mover.velocity.norm() > 0.0 ? Eigen::Vector3d(mover.velocity.normalized()) : across();
    // Stripes 0.1 m wide in random colours that move with the object (a non-periodic texture, like a real
    // rider and bike), so the inside of the object changes as it moves.
    const int stripes = static_cast<int>(std::lround(mover.length / 0.1));
    cv::RNG colours(mover.texture);
    for (int i = 0; i < stripes; ++i) {
      const double a = (-mover.length / 2) + (i * mover.length / stripes);
      const double b = a + (mover.length / stripes);
      const Eigen::Vector3d up(0.0, 0.0, mover.height);
      const auto pixels =
        project({centre + (a * along), centre + (b * along), centre + (b * along) + up, centre + (a * along) + up});
      std::vector<cv::Point> polygon;
      for (const auto & p : pixels) {
        polygon.emplace_back(static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y)));
      }
      const cv::Scalar colour(colours.uniform(0, 256), colours.uniform(0, 256), colours.uniform(0, 256));
      cv::fillConvexPoly(image, polygon, colour);
    }
  }

  cv::RNG rng_;
  cv::Mat background_;
};

}  // namespace synthetic
