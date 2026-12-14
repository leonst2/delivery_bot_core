#include "delivery_bot_scan_filter/tilt_estimator.hpp"

#include <cmath>
#include <stdexcept>

namespace delivery_bot_scan_filter
{

TiltEstimator::TiltEstimator(TiltEstimatorParams params) { set_params(params); }

void TiltEstimator::set_params(TiltEstimatorParams params)
{
  if (
    !(params.tau > 0.0) || !(params.accel_gate > 0.0) || !(params.odom_accel_tau > 0.0) || !(params.gravity > 0.0) ||
    !(params.max_dt > 0.0) || !(params.quiet_accel > 0.0) || !(params.jerk_gate > 0.0) || !(params.quiet_hold >= 0.0)) {
    throw std::invalid_argument("tilt time constants, gates, gravity and max_dt must be positive");
  }
  params_ = params;
}

void TiltEstimator::reset()
{
  initialized_ = false;
  last_imu_stamp_ = 0.0;
  roll_ = 0.0;
  pitch_ = 0.0;
  odom_known_ = false;
  last_odom_stamp_ = 0.0;
  speed_ = 0.0;
  yaw_rate_ = 0.0;
  forward_accel_ = 0.0;
  last_force_ = {};
  accelerated_ = false;
  last_accelerated_stamp_ = 0.0;
}

void TiltEstimator::update_odom(double stamp, double speed, double yaw_rate)
{
  if (!std::isfinite(stamp) || !std::isfinite(speed) || !std::isfinite(yaw_rate)) {
    return;
  }
  const double dt = stamp - last_odom_stamp_;
  if (!odom_known_ || dt > params_.max_dt || dt < 0.0) {
    forward_accel_ = 0.0;  // no usable previous speed
  } else if (dt > 0.0) {
    const double raw = (speed - speed_) / dt;
    forward_accel_ += dt / (params_.odom_accel_tau + dt) * (raw - forward_accel_);
    if (std::fabs(raw) > params_.quiet_accel) {
      accelerated_ = true;
      last_accelerated_stamp_ = stamp;
    }
  }
  odom_known_ = true;
  last_odom_stamp_ = stamp;
  speed_ = speed;
  yaw_rate_ = yaw_rate;
}

void TiltEstimator::update_imu(double stamp, const Vector3 & angular_velocity, const Vector3 & linear_acceleration)
{
  const Vector3 & w = angular_velocity;
  const Vector3 & f = linear_acceleration;
  if (
    !std::isfinite(stamp) || !std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z) || !std::isfinite(f.x) ||
    !std::isfinite(f.y) || !std::isfinite(f.z)) {
    return;
  }

  // Gravity direction: specific force minus the robot's own acceleration (forward from the odometry, centripetal in a
  // turn). At rest the specific force is R^T (0, 0, g) = g (-sin p, sin r cos p, cos r cos p).
  const double gx = f.x - (odom_known_ ? forward_accel_ : 0.0);
  const double gy = f.y - (odom_known_ ? speed_ * yaw_rate_ : 0.0);
  const double gz = f.z;
  const double norm = std::sqrt(gx * gx + gy * gy + gz * gz);
  const bool usable = norm > 0.0 && std::fabs(norm - params_.gravity) <= params_.accel_gate;
  const double accel_roll = std::atan2(gy, gz);
  const double accel_pitch = std::atan2(-gx, std::sqrt(gy * gy + gz * gz));

  const double dt = stamp - last_imu_stamp_;
  const bool restart = !initialized_ || dt > params_.max_dt || dt < 0.0;
  if (
    !restart &&
    (std::fabs(f.x - last_force_.x) > params_.jerk_gate || std::fabs(f.y - last_force_.y) > params_.jerk_gate)) {
    accelerated_ = true;
    last_accelerated_stamp_ = stamp;
  }
  last_force_ = f;
  if (restart) {
    // (Re)start from the accelerometer alone. Wait for a usable sample rather than guess.
    if (!usable) {
      initialized_ = false;
      return;
    }
    roll_ = accel_roll;
    pitch_ = accel_pitch;
    initialized_ = true;
    last_imu_stamp_ = stamp;
    return;
  }
  last_imu_stamp_ = stamp;
  if (dt == 0.0) {
    return;
  }

  // Euler-angle rates (ZYX) from the body rates.
  const double sin_r = std::sin(roll_);
  const double cos_r = std::cos(roll_);
  const double tan_p = std::tan(pitch_);
  roll_ += dt * (w.x + sin_r * tan_p * w.y + cos_r * tan_p * w.z);
  pitch_ += dt * (cos_r * w.y - sin_r * w.z);

  const bool quiet = !accelerated_ || stamp - last_accelerated_stamp_ > params_.quiet_hold ||
                     stamp < last_accelerated_stamp_ - params_.max_dt;  // odometry from before a reset
  if (usable && quiet) {
    const double alpha = dt / (params_.tau + dt);
    roll_ += alpha * (accel_roll - roll_);
    pitch_ += alpha * (accel_pitch - pitch_);
  }
}

}  // namespace delivery_bot_scan_filter
