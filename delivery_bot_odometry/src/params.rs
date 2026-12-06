//! Odometry parameters. The defaults are the ROS parameter defaults of the node (the robot's geometry from the URDF,
//! the noise levels of the simulated sensors); the README documents each one.

#[derive(Clone, Debug, PartialEq)]
pub struct Params {
    /// m, rear axle to front axle.
    pub wheelbase: f64,
    /// m, between the left and right wheel centres (front and rear are the same).
    pub track: f64,
    /// m
    pub wheel_radius: f64,

    /// m/s, standard deviation of one wheel's speed measurement (encoder resolution and noise).
    pub wheel_speed_std: f64,
    /// Relative standard deviation of the wheel speeds (slip, tyre deflection): the noise grows by this fraction of
    /// the speed.
    pub wheel_slip_std: f64,
    /// Standard deviation of the wheels' scale error (slip in turns, wheel radius): the wheels read (1 + s) times the
    /// true speed and yaw rate, with s constant. Nothing measures it, so it makes the position uncertainty grow with
    /// the distance.
    pub wheel_scale_std: f64,
    /// rad, standard deviation of a steering angle.
    pub steering_std: f64,
    /// Relative standard deviation of the yaw rate from the steering angles (the bicycle model doesn't fit exactly).
    pub steering_model_std: f64,
    /// 1/m, with an IMU the wheels' yaw rates are used only while the steering curvature is below this (straight
    /// ahead, no slip); in turns the gyro alone measures the yaw rate.
    pub wheel_yaw_max_curvature: f64,
    /// rad/s, white noise of the gyroscope's z axis.
    pub gyro_noise_std: f64,
    /// rad/s/sqrt(s), random walk of the gyro bias.
    pub gyro_bias_random_walk: f64,
    /// rad/s, gyro bias uncertainty at the start.
    pub gyro_bias_initial_std: f64,

    /// m/s^2/sqrt(Hz), process noise of the speed (white acceleration).
    pub accel_noise: f64,
    /// rad/s^2/sqrt(Hz), process noise of the yaw rate (white yaw acceleration).
    pub yaw_accel_noise: f64,
    /// m/sqrt(m), position uncertainty added per travelled distance, along and across the heading. It covers the
    /// systematic errors (wheel radius, slip) that the filter can't see, so the covariance grows with the distance.
    pub position_noise: f64,
    /// rad/sqrt(m), yaw uncertainty added per travelled distance.
    pub yaw_noise: f64,

    /// m/s, below this wheel speed (both rear wheels) the robot is at standstill: velocity and yaw rate are pinned to
    /// zero, and the gyro bias is learned.
    pub standstill_speed: f64,
    /// rad/s, an encoder speed (position difference) further than this from the reported wheel velocity is a jump
    /// (reset, teleport): the reported velocity is used instead.
    pub max_encoder_mismatch: f64,
    /// σ, a wheel or gyro measurement whose innovation exceeds this many standard deviations of its predicted spread
    /// is rejected as an outlier (it doesn't fit the motion model, e.g. a stalled steering servo).
    pub innovation_gate: f64,
    /// 1/m, the two front wheels' steering angles must imply curvatures this close to each other; otherwise the
    /// steering doesn't follow Ackermann (a stalled servo) and isn't used.
    pub max_steering_mismatch: f64,
    /// s (stamps), the IMU counts as absent when its newest sample is this much older than the newest joint state.
    /// Then the filter runs on the wheels alone.
    pub imu_timeout: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            wheelbase: 0.49,
            track: 0.485,
            wheel_radius: 0.085,
            wheel_speed_std: 0.02,
            wheel_slip_std: 0.02,
            wheel_scale_std: 0.015,
            steering_std: 0.005,
            steering_model_std: 0.05,
            wheel_yaw_max_curvature: 0.05,
            gyro_noise_std: 0.005,
            gyro_bias_random_walk: 0.0005,
            gyro_bias_initial_std: 0.01,
            accel_noise: 2.0,
            yaw_accel_noise: 3.0,
            position_noise: 0.03,
            yaw_noise: 0.01,
            standstill_speed: 0.02,
            max_encoder_mismatch: 3.0,
            innovation_gate: 5.0,
            max_steering_mismatch: 0.2,
            imu_timeout: 0.2,
        }
    }
}

impl Params {
    pub fn validate(&self) -> Result<(), String> {
        let positive = [
            ("wheelbase", self.wheelbase),
            ("track", self.track),
            ("wheel_radius", self.wheel_radius),
            ("wheel_speed_std", self.wheel_speed_std),
            ("steering_std", self.steering_std),
            ("wheel_yaw_max_curvature", self.wheel_yaw_max_curvature),
            ("gyro_noise_std", self.gyro_noise_std),
            ("accel_noise", self.accel_noise),
            ("yaw_accel_noise", self.yaw_accel_noise),
            ("standstill_speed", self.standstill_speed),
            ("max_encoder_mismatch", self.max_encoder_mismatch),
            ("imu_timeout", self.imu_timeout),
            ("innovation_gate", self.innovation_gate),
            ("max_steering_mismatch", self.max_steering_mismatch),
        ];
        for (name, value) in positive {
            if !(value.is_finite() && value > 0.0) {
                return Err(format!("{name} must be > 0, got {value}"));
            }
        }
        let non_negative = [
            ("wheel_slip_std", self.wheel_slip_std),
            ("wheel_scale_std", self.wheel_scale_std),
            ("steering_model_std", self.steering_model_std),
            ("gyro_bias_random_walk", self.gyro_bias_random_walk),
            ("gyro_bias_initial_std", self.gyro_bias_initial_std),
            ("position_noise", self.position_noise),
            ("yaw_noise", self.yaw_noise),
        ];
        for (name, value) in non_negative {
            if !(value.is_finite() && value >= 0.0) {
                return Err(format!("{name} must be >= 0, got {value}"));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_are_valid() {
        assert_eq!(Params::default().validate(), Ok(()));
    }

    #[test]
    fn rejects_bad_values() {
        let bad = Params {
            wheel_radius: 0.0,
            ..Params::default()
        };
        assert!(bad.validate().unwrap_err().contains("wheel_radius"));
        let bad = Params {
            yaw_noise: -1.0,
            ..Params::default()
        };
        assert!(bad.validate().unwrap_err().contains("yaw_noise"));
        let bad = Params {
            track: f64::NAN,
            ..Params::default()
        };
        assert!(bad.validate().is_err());
    }
}
