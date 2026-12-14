// Roll and pitch of base_link against gravity (delivery_bot_core#69), from the IMU (gyro + accelerometer, no
// orientation) and the odometry. Plain C++ without ROS dependencies.
//
// Complementary filter: the gyro's Euler rates carry the tilt between samples, and the gravity direction measured by
// the accelerometer pulls it back with weight dt / (tau + dt). The accelerometer measures specific force, so the
// robot's own acceleration is subtracted first: dv/dt along x from the odometry speed, and v * omega_z along y (the
// centripetal part of a turn). Without that, braking at 3 m/s^2 would read as about 17 deg of pitch. The odometry's
// dv/dt lags the accelerometer by up to a sample, so while the odometry speed changes faster than `quiet_accel`, or
// the horizontal specific force jumps by more than `jerk_gate` between two IMU samples (the start and end of braking,
// seen before the odometry has it), the gyro carries the tilt alone, and for `quiet_hold` afterwards. Samples whose compensated magnitude is more than
// `accel_gate` away from g are not used for the correction either.
//
// ROS conventions (FLU): roll about x (positive = left side up), pitch about y (positive = nose down).

#ifndef DELIVERY_BOT_SCAN_FILTER_TILT_ESTIMATOR_HPP_
#define DELIVERY_BOT_SCAN_FILTER_TILT_ESTIMATOR_HPP_

namespace delivery_bot_scan_filter
{

struct Vector3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct TiltEstimatorParams
{
  double tau{1.0};              // s, time constant of the accelerometer correction
  double accel_gate{1.5};       // m/s^2, max | |compensated accel| - g | for a correction
  double odom_accel_tau{0.02};  // s, low pass on the odometry's dv/dt
  double quiet_accel{0.3};      // m/s^2, odometry |dv/dt| above which the correction pauses
  double jerk_gate{0.5};        // m/s^2, jump of the horizontal specific force between IMU samples that pauses it
  double quiet_hold{0.1};       // s, the pause continues this long after the acceleration
  double gravity{9.80665};      // m/s^2
  double max_dt{0.5};           // s, larger gaps (or stamps going back) restart from the accelerometer
};

class TiltEstimator
{
public:
  explicit TiltEstimator(TiltEstimatorParams params = {});

  /// Throws std::invalid_argument for a non-positive time constant, gate, gravity or max_dt.
  void set_params(TiltEstimatorParams params);
  [[nodiscard]] const TiltEstimatorParams & params() const { return params_; }

  /// One IMU sample in base_link: angular velocity (rad/s) and specific force (m/s^2, +g on z at rest).
  void update_imu(double stamp, const Vector3 & angular_velocity, const Vector3 & linear_acceleration);

  /// Odometry speed along x (m/s) and yaw rate (rad/s), used to remove the robot's own acceleration.
  void update_odom(double stamp, double speed, double yaw_rate);

  /// Back to the uninitialised state (no tilt known).
  void reset();

  [[nodiscard]] bool initialized() const { return initialized_; }
  [[nodiscard]] double last_imu_stamp() const { return last_imu_stamp_; }
  [[nodiscard]] double roll() const { return roll_; }
  [[nodiscard]] double pitch() const { return pitch_; }

private:
  TiltEstimatorParams params_;
  bool initialized_{false};
  double last_imu_stamp_{0.0};
  double roll_{0.0};
  double pitch_{0.0};

  bool odom_known_{false};
  double last_odom_stamp_{0.0};
  double speed_{0.0};
  double yaw_rate_{0.0};
  double forward_accel_{0.0};
  Vector3 last_force_;
  bool accelerated_{false};
  double last_accelerated_stamp_{0.0};
};

}  // namespace delivery_bot_scan_filter

#endif  // DELIVERY_BOT_SCAN_FILTER_TILT_ESTIMATOR_HPP_
