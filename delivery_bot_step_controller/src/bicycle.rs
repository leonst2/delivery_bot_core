//! Kinematic bicycle model at the rear axle, for the tests: a rate-limited steering servo and a first-order speed
//! response, integrated in small substeps.

use delivery_bot_geometry::{advance, Pose2};

use crate::controller::Command;
use crate::params::Params;

const SUBSTEPS: u32 = 10;

#[derive(Clone, Debug, PartialEq)]
pub struct Bicycle {
    pub pose: Pose2,
    /// Signed, m/s.
    pub speed: f64,
    /// rad, + = left.
    pub steering: f64,
    pub wheelbase: f64,
    pub max_steering_angle: f64,
    pub max_steering_rate: f64,
    /// Speed response time constant, s.
    pub speed_time_constant: f64,
    /// Scales the speed reached (1 = as commanded, 0 = blocked).
    pub speed_gain: f64,
}

impl Bicycle {
    #[must_use]
    pub fn new(pose: Pose2, params: &Params) -> Self {
        Self {
            pose,
            speed: 0.0,
            steering: 0.0,
            wheelbase: params.wheelbase,
            max_steering_angle: params.max_steering_angle(),
            max_steering_rate: params.max_steering_rate,
            speed_time_constant: 0.1,
            speed_gain: 1.0,
        }
    }

    /// Applies `command` for `dt` seconds.
    pub fn step(&mut self, command: Command, dt: f64) {
        let h = dt / f64::from(SUBSTEPS);
        let target = command
            .steering_angle
            .clamp(-self.max_steering_angle, self.max_steering_angle);
        let response = 1.0 - (-h / self.speed_time_constant).exp();
        for _ in 0..SUBSTEPS {
            let step = self.max_steering_rate * h;
            self.steering += (target - self.steering).clamp(-step, step);
            self.speed += (self.speed_gain * command.speed - self.speed) * response;
            let curvature = self.steering.tan() / self.wheelbase;
            self.pose = advance(&self.pose, curvature, self.speed * h);
        }
    }
}
