//! Synthetic `/joint_states` and `/imu` for the tests (the card's mock): a bicycle-model robot drives a list of legs,
//! and its wheels, steering and gyro are sampled at 50 Hz like the simulation's, optionally with the simulation's
//! noise (encoder ticks, Gaussian wheel velocity and steering noise, gyro white noise and bias random walk).

use std::f64::consts::PI;

use crate::fusion::ImuSample;
use crate::kinematics::{
    steering_angles, JointSample, FRONT_LEFT_STEERING, FRONT_RIGHT_STEERING, REAR_LEFT_WHEEL,
    REAR_RIGHT_WHEEL,
};
use crate::params::Params;

pub const DT: f64 = 0.02;
const SUBSTEPS: usize = 10;
/// m/s^2, how fast the speed follows a leg's target speed.
const ACCEL_LIMIT: f64 = 1.5;
/// ns, stamp of the first sample.
const START: i64 = 1_000_000_000;

/// Deterministic PRNG (splitmix64) with Box-Muller Gaussians.
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed)
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    pub fn gaussian(&mut self) -> f64 {
        let u1 = 1.0 - self.uniform();
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()
    }
}

/// Drive `duration` s towards `speed` m/s (accel-limited) on a path of `curvature` 1/m.
#[derive(Clone, Copy, Debug)]
pub struct Leg {
    pub duration: f64,
    pub speed: f64,
    pub curvature: f64,
    /// m/s², acceleration limit of this leg (default `ACCEL_LIMIT`); large for an instant stop like the step
    /// controller's.
    pub accel: f64,
    /// rad, the left steering joint reads this angle whatever the curvature (a stalled servo, as seen in the
    /// simulation while reversing); the robot still drives the leg's curvature.
    pub stuck_left_steering: Option<f64>,
}

impl Leg {
    pub fn new(duration: f64, speed: f64, curvature: f64) -> Self {
        Self {
            duration,
            speed,
            curvature,
            accel: ACCEL_LIMIT,
            stuck_left_steering: None,
        }
    }

    pub fn with_accel(self, accel: f64) -> Self {
        Self { accel, ..self }
    }

    pub fn with_stuck_left_steering(self, angle: f64) -> Self {
        Self {
            stuck_left_steering: Some(angle),
            ..self
        }
    }
}

/// Sensor noise; [`Noise::sim`] has the simulation's defaults (ProprioceptionPublisher, ImuPublisher).
#[derive(Clone, Copy, Debug)]
pub struct Noise {
    pub seed: u64,
    pub ticks_per_rev: u32,
    pub wheel_velocity_std: f64,
    pub steering_std: f64,
    pub gyro_std: f64,
    pub gyro_bias: f64,
    pub gyro_bias_random_walk: f64,
    /// Wheel slip in turns: the wheels turn (1 - slip_per_curvature |curvature|) times as fast as rolling needs.
    pub slip_per_curvature: f64,
}

impl Noise {
    pub fn sim(seed: u64) -> Self {
        Self {
            seed,
            ticks_per_rev: 1024,
            wheel_velocity_std: 0.05,
            steering_std: 0.002,
            gyro_std: 0.005,
            gyro_bias: 0.005,
            gyro_bias_random_walk: 0.0005,
            // The simulation's wheels read 3 % slow at curvature 0.39 (R = 2.57 m).
            slip_per_curvature: 0.075,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Truth {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub speed: f64,
    /// m, distance travelled so far.
    pub distance: f64,
}

#[derive(Clone, Debug)]
pub struct Step {
    pub truth: Truth,
    pub joints: JointSample,
    pub imu: ImuSample,
}

/// Drives the legs one after the other and samples every [`DT`]. The robot starts at rest at the origin.
pub fn drive(legs: &[Leg], noise: Option<Noise>, params: &Params) -> Vec<Step> {
    let mut rng = Rng::new(noise.map_or(0, |n| n.seed));
    let mut gyro_bias = noise.map_or(0.0, |n| n.gyro_bias);
    let (l, half, r) = (params.wheelbase, 0.5 * params.track, params.wheel_radius);
    let slip = noise.map_or(0.0, |n| n.slip_per_curvature);
    let mut truth = Truth::default();
    // Wheel angles (rad): front left, front right, rear left, rear right.
    let mut angles = [0.0; 4];
    let mut steps = Vec::new();
    let mut k = 0i64;
    let h = DT / SUBSTEPS as f64;

    for leg in legs {
        let samples = (leg.duration / DT).round() as usize;
        for _ in 0..samples {
            let mut rates = [0.0; 4];
            let yaw_before = truth.yaw;
            for _ in 0..SUBSTEPS {
                let dv = (leg.speed - truth.speed).clamp(-leg.accel * h, leg.accel * h);
                let v0 = truth.speed;
                truth.speed += dv;
                let v = 0.5 * (v0 + truth.speed);
                let w = v * leg.curvature;
                // Exact arc over the substep.
                let half_turn = 0.5 * w * h;
                let chord = if half_turn.abs() < 1e-9 {
                    v * h
                } else {
                    v * h * half_turn.sin() / half_turn
                };
                truth.x += chord * (truth.yaw + half_turn).cos();
                truth.y += chord * (truth.yaw + half_turn).sin();
                truth.yaw += w * h;
                truth.distance += (v * h).abs();
                let c = leg.curvature;
                let roll = v * (1.0 - slip * c.abs()) / r;
                let front =
                    |side: f64| roll * ((1.0 + side * half * c).powi(2) + (l * c).powi(2)).sqrt();
                rates = [
                    front(-1.0),
                    front(1.0),
                    roll * (1.0 - half * c),
                    roll * (1.0 + half * c),
                ];
                for (angle, rate) in angles.iter_mut().zip(rates) {
                    *angle += rate * h;
                }
            }
            k += 1;
            let stamp = START + k * (DT * 1e9) as i64;
            let (mut steer_l, mut steer_r) = steering_angles(leg.curvature, l, params.track);
            if let Some(angle) = leg.stuck_left_steering {
                steer_l = angle;
            }
            let mut positions = angles;
            let mut velocities = rates;
            // Like the simulation's IMU: the mean yaw rate over the interval that just ended.
            let mut gyro = (truth.yaw - yaw_before) / DT;
            if let Some(n) = noise {
                let tick = 2.0 * PI / n.ticks_per_rev as f64;
                for (p, v) in positions.iter_mut().zip(velocities.iter_mut()) {
                    *p = (*p / tick).round() * tick;
                    *v += rng.gaussian() * n.wheel_velocity_std;
                }
                steer_l += rng.gaussian() * n.steering_std;
                steer_r += rng.gaussian() * n.steering_std;
                gyro_bias += rng.gaussian() * n.gyro_bias_random_walk * DT.sqrt();
                gyro += gyro_bias + rng.gaussian() * n.gyro_std;
            }
            steps.push(Step {
                truth,
                joints: JointSample {
                    stamp,
                    name: vec![
                        "front_left_wheel_joint".into(),
                        "front_right_wheel_joint".into(),
                        REAR_LEFT_WHEEL.into(),
                        REAR_RIGHT_WHEEL.into(),
                        FRONT_LEFT_STEERING.into(),
                        FRONT_RIGHT_STEERING.into(),
                        "front_left_suspension_joint".into(),
                    ],
                    position: vec![
                        positions[0],
                        positions[1],
                        positions[2],
                        positions[3],
                        steer_l,
                        steer_r,
                        0.0,
                    ],
                    velocity: vec![
                        velocities[0],
                        velocities[1],
                        velocities[2],
                        velocities[3],
                        0.0,
                        0.0,
                        0.0,
                    ],
                },
                imu: ImuSample {
                    stamp,
                    gyro_z: gyro,
                },
            });
        }
    }
    steps
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_full_circle_comes_back_to_the_start() {
        let params = Params::default();
        let circumference = 2.0 * PI * 2.0;
        // The whole leg is on the circle, the acceleration ramp included.
        let steps = drive(&[Leg::new(circumference, 1.0, 0.5)], None, &params);
        let last = steps.last().unwrap().truth;
        let r = (last.x.powi(2) + (last.y - 2.0).powi(2)).sqrt();
        assert!((r - 2.0).abs() < 1e-9, "on the circle: r = {r}");
        assert!(last.distance > circumference - 0.5);
    }

    #[test]
    fn noise_is_reproducible() {
        let params = Params::default();
        let legs = [Leg::new(1.0, 1.0, 0.2)];
        let a = drive(&legs, Some(Noise::sim(3)), &params);
        let b = drive(&legs, Some(Noise::sim(3)), &params);
        let c = drive(&legs, Some(Noise::sim(4)), &params);
        assert_eq!(a.last().unwrap().imu, b.last().unwrap().imu);
        assert_ne!(a.last().unwrap().imu, c.last().unwrap().imu);
    }
}
