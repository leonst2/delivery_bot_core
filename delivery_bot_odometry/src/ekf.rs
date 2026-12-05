//! Extended Kalman filter over the planar motion of base_link in the odom frame.
//!
//! State `[x, y, yaw, v, w, b, s]`: position (m), heading (rad), speed (m/s), yaw rate (rad/s), gyro z bias (rad/s) and
//! the wheels' scale error `s` (the wheels read (1 + s) times the true motion: slip, wheel radius). The motion model
//! drives along a circular arc with constant speed and yaw rate. Position and heading are never measured, so their
//! covariance only grows (dead reckoning). `s` is a consider state: never updated, it stays at 0 and only makes the
//! covariance honest, because a systematic wheel error makes the position error grow with the distance, not with its
//! square root.

use nalgebra::{SMatrix, SVector};

use delivery_bot_geometry::normalize_angle;

use crate::params::Params;

pub const X: usize = 0;
pub const Y: usize = 1;
pub const YAW: usize = 2;
pub const V: usize = 3;
pub const W: usize = 4;
pub const BIAS: usize = 5;
pub const SCALE: usize = 6;
pub const N: usize = 7;

pub type State = SVector<f64, N>;
pub type Covariance = SMatrix<f64, N, N>;
type Row = SMatrix<f64, 1, N>;

/// Initial uncertainty of speed and yaw rate before the first measurement.
const INITIAL_RATE_STD: f64 = 1.0;
/// Standard deviation of the zero-velocity update at standstill.
const STANDSTILL_STD: f64 = 1e-4;

#[derive(Clone, Debug, PartialEq)]
pub struct Ekf {
    pub x: State,
    pub p: Covariance,
}

/// sin(a) / a, with its limit 1 at a = 0, and its derivative.
fn sinc(a: f64) -> (f64, f64) {
    if a.abs() < 1e-4 {
        let a2 = a * a;
        (1.0 - a2 / 6.0, -a / 3.0)
    } else {
        let s = a.sin() / a;
        (s, (a.cos() - s) / a)
    }
}

/// The motion model: the state after `dt` along the arc, and its Jacobian.
pub fn motion(x: &State, dt: f64) -> (State, Covariance) {
    let (yaw, v, w) = (x[YAW], x[V], x[W]);
    // Chord of the arc: length c = v dt sinc(w dt / 2), direction = mean heading.
    let half = 0.5 * w * dt;
    let (s, ds) = sinc(half);
    let c = v * dt * s;
    let (sin_phi, cos_phi) = (yaw + half).sin_cos();

    let mut next = *x;
    next[X] += c * cos_phi;
    next[Y] += c * sin_phi;
    next[YAW] = normalize_angle(yaw + w * dt);

    let mut f = Covariance::identity();
    f[(X, YAW)] = -c * sin_phi;
    f[(Y, YAW)] = c * cos_phi;
    f[(X, V)] = dt * s * cos_phi;
    f[(Y, V)] = dt * s * sin_phi;
    // dc/dw = v dt sinc'(half) dt/2; d(heading)/dw = dt/2.
    let dc_dw = v * dt * ds * 0.5 * dt;
    f[(X, W)] = dc_dw * cos_phi - c * sin_phi * 0.5 * dt;
    f[(Y, W)] = dc_dw * sin_phi + c * cos_phi * 0.5 * dt;
    f[(YAW, W)] = dt;
    (next, f)
}

impl Ekf {
    /// At the odom origin, at rest.
    pub fn new(params: &Params) -> Self {
        let mut p = Covariance::zeros();
        p[(V, V)] = INITIAL_RATE_STD.powi(2);
        p[(W, W)] = INITIAL_RATE_STD.powi(2);
        p[(BIAS, BIAS)] = params.gyro_bias_initial_std.powi(2);
        p[(SCALE, SCALE)] = params.wheel_scale_std.powi(2);
        Self {
            x: State::zeros(),
            p,
        }
    }

    /// A new measurement interval of `dt` seconds starts: the rates and the bias may have changed (random walk).
    /// Position and heading stay until [`Ekf::integrate`], so they don't grow at standstill.
    pub fn predict_rates(&mut self, dt: f64, params: &Params) {
        if dt <= 0.0 {
            return;
        }
        self.p[(V, V)] += params.accel_noise.powi(2) * dt;
        self.p[(W, W)] += params.yaw_accel_noise.powi(2) * dt;
        self.p[(BIAS, BIAS)] += params.gyro_bias_random_walk.powi(2) * dt;
    }

    /// Moves position and heading `dt` seconds along the arc of the current speed and yaw rate. The wheel encoders
    /// and the gyro measure the mean rates over the interval that just ended, so the filter integrates an interval
    /// after its rates were updated.
    pub fn integrate(&mut self, dt: f64, params: &Params) {
        if dt <= 0.0 {
            return;
        }
        let (next, f) = motion(&self.x, dt);
        let distance = (next[X] - self.x[X]).hypot(next[Y] - self.x[Y]);
        self.x = next;
        self.p = f * self.p * f.transpose();
        // Unmodelled errors per travelled distance (wheel radius, slip), the same along and across the heading.
        let var = params.position_noise.powi(2) * distance;
        self.p[(X, X)] += var;
        self.p[(Y, Y)] += var;
        self.p[(YAW, YAW)] += params.yaw_noise.powi(2) * distance;
        self.symmetrize();
    }

    /// Scalar measurement `z` with variance `r`, predicted as `predicted` with Jacobian `h`. Joseph form.
    /// Scalar update. With `gate`, an innovation larger than `gate` standard deviations of its predicted spread is
    /// rejected (returns false, nothing changes).
    fn update(&mut self, h: Row, predicted: f64, z: f64, r: f64, gate: Option<f64>) -> bool {
        let innovation = z - predicted;
        let s = (h * self.p * h.transpose())[0] + r;
        if s <= 0.0 {
            return false;
        }
        if gate.is_some_and(|g| innovation * innovation > g * g * s) {
            return false;
        }
        let mut k = self.p * h.transpose() / s;
        // Consider state (Schmidt-Kalman): the scale error is never estimated, only its uncertainty is carried. As a
        // normal state it would drift along the unobservable product (1 + s) v. The Joseph form stays valid for this
        // gain.
        k[SCALE] = 0.0;
        // Every measurement here observes a rate (speed, yaw rate, gyro, standstill), never the pose. The pose is the
        // integral of the rates and isn't corrected directly: through its correlation with the wheel scale (which
        // grows with the distance) a rate innovation would otherwise shift the position, by metres for an outlier
        // and by 10-15 % of the distance for the innovations of every speed change (delivery_bot_core#47).
        k[X] = 0.0;
        k[Y] = 0.0;
        k[YAW] = 0.0;
        self.x += k * innovation;
        self.x[YAW] = normalize_angle(self.x[YAW]);
        let a = Covariance::identity() - k * h;
        self.p = a * self.p * a.transpose() + k * k.transpose() * r;
        self.symmetrize();
        true
    }

    fn unit(index: usize) -> Row {
        let mut h = Row::zeros();
        h[index] = 1.0;
        h
    }

    /// A wheel measurement of the rate at `index` (speed or yaw rate): `(1 + s)` times the true rate.
    fn update_wheel(&mut self, index: usize, z: f64, var: f64, gate: Option<f64>) -> bool {
        let mut h = Self::unit(index);
        h[index] = 1.0 + self.x[SCALE];
        h[SCALE] = self.x[index];
        let predicted = (1.0 + self.x[SCALE]) * self.x[index];
        self.update(h, predicted, z, var, gate)
    }

    /// Speed from the wheels. False if gated out.
    pub fn update_speed(&mut self, speed: f64, var: f64, gate: Option<f64>) -> bool {
        self.update_wheel(V, speed, var, gate)
    }

    /// Yaw rate from the wheels (rear-wheel speed difference or steering).
    pub fn update_yaw_rate(&mut self, yaw_rate: f64, var: f64, gate: Option<f64>) -> bool {
        self.update_wheel(W, yaw_rate, var, gate)
    }

    /// Gyro z axis: yaw rate plus bias.
    pub fn update_gyro(&mut self, gyro_z: f64, var: f64, gate: Option<f64>) -> bool {
        let mut h = Self::unit(W);
        h[BIAS] = 1.0;
        let predicted = self.x[W] + self.x[BIAS];
        self.update(h, predicted, gyro_z, var, gate)
    }

    /// Zero-velocity update: the robot stands still.
    pub fn update_standstill(&mut self) {
        let var = STANDSTILL_STD.powi(2);
        self.update(Self::unit(V), self.x[V], 0.0, var, None);
        self.update(Self::unit(W), self.x[W], 0.0, var, None);
    }

    fn symmetrize(&mut self) {
        self.p = 0.5 * (self.p + self.p.transpose());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn moving(v: f64, w: f64) -> Ekf {
        let params = Params::default();
        let mut ekf = Ekf::new(&params);
        ekf.x[V] = v;
        ekf.x[W] = w;
        ekf
    }

    #[test]
    fn straight_prediction() {
        let params = Params::default();
        let mut ekf = moving(1.0, 0.0);
        for _ in 0..100 {
            ekf.integrate(0.02, &params);
        }
        assert!((ekf.x[X] - 2.0).abs() < 1e-12);
        assert!(ekf.x[Y].abs() < 1e-12);
    }

    #[test]
    fn arc_prediction_stays_on_the_circle() {
        let params = Params::default();
        // R = 2 m to the left: centre at (0, 2).
        let mut ekf = moving(1.0, 0.5);
        for _ in 0..157 {
            ekf.integrate(0.02, &params);
        }
        let r = (ekf.x[X].powi(2) + (ekf.x[Y] - 2.0).powi(2)).sqrt();
        assert!((r - 2.0).abs() < 1e-9, "radius {r}");
        assert!((ekf.x[YAW] - 157.0 * 0.02 * 0.5).abs() < 1e-9);
    }

    #[test]
    fn the_jacobian_matches_finite_differences() {
        let mut x = State::zeros();
        x[YAW] = 0.4;
        for (v, w) in [(1.3, 0.7), (-0.8, -1.1), (1.0, 0.0), (0.0, 0.3)] {
            x[V] = v;
            x[W] = w;
            let (_, f) = motion(&x, 0.05);
            for j in 0..N {
                let eps = 1e-6;
                let (mut plus, mut minus) = (x, x);
                plus[j] += eps;
                minus[j] -= eps;
                let column = (motion(&plus, 0.05).0 - motion(&minus, 0.05).0) / (2.0 * eps);
                for i in 0..N {
                    assert!(
                        (column[i] - f[(i, j)]).abs() < 1e-7,
                        "F({i}, {j}) at v {v}, w {w}: numeric {}, analytic {}",
                        column[i],
                        f[(i, j)]
                    );
                }
            }
        }
    }

    #[test]
    fn the_speed_follows_the_wheels_and_the_scale_stays_a_consider_state() {
        // In Unity, a normal scale state drifted towards -1 while the speed ran away (1 + s) v = wheel speed.
        let params = Params::default();
        let mut ekf = Ekf::new(&params);
        for i in 0..500 {
            let wheel = (i as f64 * 0.02 * 1.5).min(1.2) + if i % 2 == 0 { 0.05 } else { -0.05 };
            ekf.predict_rates(0.02, &params);
            ekf.update_speed(wheel, 1e-3, None);
            ekf.integrate(0.02, &params);
        }
        assert!((ekf.x[V] - 1.2).abs() < 0.1, "speed {}", ekf.x[V]);
        assert_eq!(ekf.x[SCALE], 0.0);
        assert_eq!(ekf.p[(SCALE, SCALE)], params.wheel_scale_std.powi(2));
        // The scale uncertainty makes the position uncertainty grow about linearly with the distance (~11 m here).
        let along = ekf.p[(X, X)].sqrt();
        assert!(
            along > 0.8 * params.wheel_scale_std * ekf.x[X],
            "sigma {along} at {} m",
            ekf.x[X]
        );
    }

    #[test]
    fn the_gyro_bias_is_learned_at_standstill() {
        let params = Params::default();
        let mut ekf = Ekf::new(&params);
        for _ in 0..250 {
            ekf.predict_rates(0.02, &params);
            ekf.update_standstill();
            ekf.update_gyro(0.012, params.gyro_noise_std.powi(2), None);
        }
        assert!((ekf.x[BIAS] - 0.012).abs() < 1e-3, "bias {}", ekf.x[BIAS]);
        assert!(ekf.x[W].abs() < 1e-3);
    }

    #[test]
    fn pose_covariance_grows_only_while_moving() {
        let params = Params::default();
        let mut still = Ekf::new(&params);
        for _ in 0..100 {
            still.predict_rates(0.02, &params);
            still.update_standstill();
            still.integrate(0.02, &params);
        }
        assert!(still.p[(X, X)] < 1e-9 && still.p[(YAW, YAW)] < 1e-9);

        let mut ekf = moving(1.0, 0.0);
        let mut last = 0.0;
        for _ in 0..100 {
            ekf.predict_rates(0.02, &params);
            ekf.update_speed(1.0, 1e-4, None);
            ekf.integrate(0.02, &params);
            assert!(ekf.p[(X, X)] > last);
            last = ekf.p[(X, X)];
        }
    }

    #[test]
    fn outliers_beyond_the_gate_are_rejected() {
        let params = Params::default();
        let mut ekf = moving(0.5, -0.35);
        ekf.p[(W, W)] = 1e-4; // a converged yaw rate
        let before = ekf.clone();
        // 0.3 rad/s off with a 0.005 rad/s sensor: far beyond 5 sigma.
        assert!(!ekf.update_yaw_rate(-0.05, 0.005f64.powi(2), Some(params.innovation_gate)));
        assert_eq!(ekf, before);
        assert!(ekf.update_yaw_rate(-0.35, 0.005f64.powi(2), Some(params.innovation_gate)));
        // Without a gate it is applied.
        assert!(ekf.update_yaw_rate(-0.05, 0.005f64.powi(2), None));
    }

    #[test]
    fn rate_measurements_never_move_the_pose() {
        let params = Params::default();
        let mut ekf = moving(1.0, 0.2);
        for _ in 0..200 {
            ekf.predict_rates(0.02, &params);
            ekf.update_speed(1.0, 1e-3, None);
            ekf.integrate(0.02, &params);
        }
        let pose = (ekf.x[X], ekf.x[Y], ekf.x[YAW]);
        ekf.update_speed(1.3, 1e-3, None);
        ekf.update_gyro(0.5, 1e-4, None);
        ekf.update_standstill();
        assert_eq!((ekf.x[X], ekf.x[Y], ekf.x[YAW]), pose);
    }
}
