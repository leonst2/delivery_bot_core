#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "delivery_bot_scan_filter/tilt_estimator.hpp"

namespace dbs = delivery_bot_scan_filter;

namespace
{

constexpr double kDeg = 0.017453292519943295;
constexpr double kG = 9.80665;
constexpr double kDt = 0.02;  // the simulation's IMU and odometry rate (50 Hz)

// Specific force of a base with this roll and pitch that accelerates by `forward` (m/s^2) along its x axis.
dbs::Vector3 specific_force(double roll, double pitch, double forward = 0.0)
{
  return {forward - kG * std::sin(pitch), kG * std::sin(roll) * std::cos(pitch), kG * std::cos(roll) * std::cos(pitch)};
}

}  // namespace

TEST(Tilt, StartsFromTheFirstAccelerometerSample)
{
  dbs::TiltEstimator tilt;
  EXPECT_FALSE(tilt.initialized());
  tilt.update_imu(1.0, {}, specific_force(2.0 * kDeg, -4.0 * kDeg));
  ASSERT_TRUE(tilt.initialized());
  EXPECT_NEAR(tilt.roll(), 2.0 * kDeg, 1e-9);
  EXPECT_NEAR(tilt.pitch(), -4.0 * kDeg, 1e-9);
}

TEST(Tilt, AnUnusableFirstSampleIsSkipped)
{
  dbs::TiltEstimator tilt;
  tilt.update_imu(1.0, {}, {0.0, 0.0, 3.0});  // free fall, a bump: far from g
  EXPECT_FALSE(tilt.initialized());
  tilt.update_imu(1.02, {}, specific_force(0.0, 0.0));
  EXPECT_TRUE(tilt.initialized());
}

// The accelerometer pulls a wrong estimate to the true tilt (gyro silent): within 0.2 deg after 6 time constants.
TEST(Tilt, StaticTiltConverges)
{
  dbs::TiltEstimator tilt;
  double t = 0.0;
  tilt.update_imu(t, {}, specific_force(0.0, 0.0));
  const int steps = static_cast<int>(6.0 * tilt.params().tau / kDt);
  for (int i = 0; i < steps; ++i) {
    t += kDt;
    tilt.update_imu(t, {}, specific_force(-3.0 * kDeg, 5.0 * kDeg));
  }
  EXPECT_NEAR(tilt.roll(), -3.0 * kDeg, 0.2 * kDeg);
  EXPECT_NEAR(tilt.pitch(), 5.0 * kDeg, 0.2 * kDeg);
}

// A fast tilt (gyro and accelerometer agree) is followed at once, not after the accelerometer's time constant.
TEST(Tilt, GyroCarriesFastChanges)
{
  dbs::TiltEstimator tilt;
  double t = 0.0;
  double pitch = 0.0;
  tilt.update_imu(t, {}, specific_force(0.0, pitch));
  const double rate = 20.0 * kDeg;  // rad/s, 4 deg in 0.2 s (front wheels dropping off a curb)
  for (int i = 0; i < 10; ++i) {
    t += kDt;
    pitch += rate * kDt;
    tilt.update_imu(t, {0.0, rate, 0.0}, specific_force(0.0, pitch));
  }
  EXPECT_NEAR(tilt.pitch(), 4.0 * kDeg, 0.05 * kDeg);
}

// Hard braking (3 m/s^2, the drive's limit) while the suspension pitches the nose down by 1.5 deg. Without the
// odometry the accelerometer reads the deceleration as tilt; with it the pitch stays within 0.5 deg of the truth,
// also when the odometry sample of a step arrives after the IMU's.
TEST(Tilt, BrakingIsCompensatedWithTheOdometry)  // NOLINT(readability-function-cognitive-complexity)
{
  const auto worst_error = [](bool with_odom, bool odom_first) {
    dbs::TiltEstimator tilt;
    double t = 0.0;
    double speed = 1.0;
    double pitch = 0.0;
    double worst = 0.0;
    tilt.update_imu(t, {}, specific_force(0.0, 0.0));
    for (int i = 0; i < 100; ++i) {  // 2 s: 0.33 s of braking, then standing
      t += kDt;
      const double accel = speed > 0.0 ? -3.0 : 0.0;
      speed = std::max(0.0, speed + accel * kDt);
      const double target = accel < 0.0 ? 1.5 * kDeg : 0.0;
      const double rate = std::clamp((target - pitch) / kDt, -10.0 * kDeg, 10.0 * kDeg);
      pitch += rate * kDt;
      if (with_odom && odom_first) {
        tilt.update_odom(t, speed, 0.0);
      }
      tilt.update_imu(t, {0.0, rate, 0.0}, specific_force(0.0, pitch, accel));
      if (with_odom && !odom_first) {
        tilt.update_odom(t, speed, 0.0);
      }
      worst = std::max(worst, std::fabs(tilt.pitch() - pitch));
    }
    return worst;
  };
  EXPECT_LT(worst_error(true, true), 0.5 * kDeg);
  EXPECT_LT(worst_error(true, false), 0.5 * kDeg);
  EXPECT_GT(worst_error(false, true), 1.0 * kDeg);
}

// A turn at 1 m/s and 0.8 rad/s pushes the accelerometer sideways (v * omega); the roll must not follow it.
TEST(Tilt, TurnsAreCompensatedWithTheOdometry)
{
  dbs::TiltEstimator tilt;
  double t = 0.0;
  tilt.update_imu(t, {}, specific_force(0.0, 0.0));
  for (int i = 0; i < 100; ++i) {
    t += kDt;
    tilt.update_odom(t, 1.0, 0.8);
    dbs::Vector3 f = specific_force(0.0, 0.0);
    f.y += 1.0 * 0.8;
    tilt.update_imu(t, {0.0, 0.0, 0.8}, f);
  }
  EXPECT_NEAR(tilt.roll(), 0.0, 0.1 * kDeg);
}

TEST(Tilt, AGapRestartsFromTheAccelerometer)
{
  dbs::TiltEstimator tilt;
  tilt.update_imu(1.0, {}, specific_force(0.0, 0.0));
  tilt.update_imu(5.0, {}, specific_force(0.0, 3.0 * kDeg));  // simulation paused or restarted
  EXPECT_NEAR(tilt.pitch(), 3.0 * kDeg, 1e-9);
  tilt.update_imu(2.0, {}, specific_force(0.0, -2.0 * kDeg));  // stamps going back (/sim/reset)
  EXPECT_NEAR(tilt.pitch(), -2.0 * kDeg, 1e-9);
}

TEST(Tilt, NonFiniteSamplesAreIgnored)
{
  dbs::TiltEstimator tilt;
  tilt.update_imu(1.0, {}, specific_force(0.0, 1.0 * kDeg));
  tilt.update_imu(1.02, {std::nan(""), 0.0, 0.0}, specific_force(0.0, 1.0 * kDeg));
  tilt.update_odom(1.02, std::nan(""), 0.0);
  EXPECT_NEAR(tilt.pitch(), 1.0 * kDeg, 1e-9);
}

TEST(Tilt, InvalidParamsAreRejected)
{
  dbs::TiltEstimatorParams p;
  p.tau = 0.0;
  EXPECT_THROW(dbs::TiltEstimator{p}, std::invalid_argument);
  p = {};
  p.accel_gate = -1.0;
  EXPECT_THROW(dbs::TiltEstimator{p}, std::invalid_argument);
}

TEST(Tilt, IdenticalInputGivesIdenticalOutput)
{
  dbs::TiltEstimator a;
  dbs::TiltEstimator b;
  for (int i = 0; i < 200; ++i) {
    const double t = i * kDt;
    const double pitch = 3.0 * kDeg * std::sin(0.7 * t);
    const dbs::Vector3 gyro{0.01 * std::cos(t), 2.1 * kDeg * std::cos(0.7 * t), 0.2};
    a.update_odom(t, 0.5 * std::sin(t), 0.2);
    b.update_odom(t, 0.5 * std::sin(t), 0.2);
    a.update_imu(t, gyro, specific_force(0.5 * kDeg, pitch, 0.5 * std::cos(t)));
    b.update_imu(t, gyro, specific_force(0.5 * kDeg, pitch, 0.5 * std::cos(t)));
  }
  EXPECT_EQ(a.roll(), b.roll());
  EXPECT_EQ(a.pitch(), b.pitch());
}
