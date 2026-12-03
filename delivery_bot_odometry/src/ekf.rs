//! Extended Kalman filter over the planar motion of base_link in the odom frame.
//!
//! State `[x, y, yaw, v, w, b]`: position (m), heading (rad), speed (m/s), yaw rate (rad/s) and gyro z bias (rad/s).
//! The motion model drives along a circular arc with constant speed and yaw rate. Position and heading are never
//! measured, so their covariance only grows (dead reckoning); speed, yaw rate and bias are measured every step.

use nalgebra::{SMatrix, SVector};

use delivery_bot_geometry::normalize_angle;

use crate::params::Params;

pub const X: usize = 0;
pub const Y: usize = 1;
pub const YAW: usize = 2;
pub const V: usize = 3;
pub const W: usize = 4;
pub const BIAS: usize = 5;

pub type State = SVector<f64, 6>;
pub type Covariance = SMatrix<f64, 6, 6>;
type Row = SMatrix<f64, 1, 6>;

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

    /// Scalar measurement `z = h x` with variance `r`, Joseph form.
    fn update(&mut self, h: Row, z: f64, r: f64) {
        let innovation = z - (h * self.x)[0];
        let s = (h * self.p * h.transpose())[0] + r;
        if s <= 0.0 {
            return;
        }
        let k = self.p * h.transpose() / s;
        self.x += k * innovation;
        self.x[YAW] = normalize_angle(self.x[YAW]);
        let a = Covariance::identity() - k * h;
        self.p = a * self.p * a.transpose() + k * k.transpose() * r;
        self.symmetrize();
    }

    fn unit(index: usize) -> Row {
        let mut h = Row::zeros();
        h[index] = 1.0;
        h
    }

    pub fn update_speed(&mut self, speed: f64, var: f64) {
        self.update(Self::unit(V), speed, var);
    }

    pub fn update_yaw_rate(&mut self, yaw_rate: f64, var: f64) {
        self.update(Self::unit(W), yaw_rate, var);
    }

    /// Gyro z axis: yaw rate plus bias.
    pub fn update_gyro(&mut self, gyro_z: f64, var: f64) {
        let mut h = Self::unit(W);
        h[BIAS] = 1.0;
        self.update(h, gyro_z, var);
    }

    /// Zero-velocity update: the robot stands still.
    pub fn update_standstill(&mut self) {
        let var = STANDSTILL_STD.powi(2);
        self.update(Self::unit(V), 0.0, var);
        self.update(Self::unit(W), 0.0, var);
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
            for j in 0..6 {
                let eps = 1e-6;
                let (mut plus, mut minus) = (x, x);
                plus[j] += eps;
                minus[j] -= eps;
                let column = (motion(&plus, 0.05).0 - motion(&minus, 0.05).0) / (2.0 * eps);
                for i in 0..6 {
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
    fn the_gyro_bias_is_learned_at_standstill() {
        let params = Params::default();
        let mut ekf = Ekf::new(&params);
        for _ in 0..250 {
            ekf.predict_rates(0.02, &params);
            ekf.update_standstill();
            ekf.update_gyro(0.012, params.gyro_noise_std.powi(2));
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
            ekf.update_speed(1.0, 1e-4);
            ekf.integrate(0.02, &params);
            assert!(ekf.p[(X, X)] > last);
            last = ekf.p[(X, X)];
        }
    }
}
