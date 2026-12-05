//! Feeds `/joint_states` and `/imu` samples into the EKF in stamp order, so the result doesn't depend on the order in
//! which the two callbacks run.
//!
//! A sample is processed once the other stream has reached its stamp. On equal stamps the IMU goes first, so the
//! estimate published for a joint-state stamp contains every sample up to that stamp. When the IMU's newest sample is
//! more than `imu_timeout` older than the newest joint state (by stamps, not wall time), the IMU counts as absent and
//! the filter runs on the wheels alone. A stamp going backwards in either stream is a clock reset (`/sim/reset`): the
//! filter starts again at the odom origin.

use std::collections::VecDeque;

use crate::ekf::{Ekf, BIAS, V, W, X, Y, YAW};
use crate::kinematics::{JointSample, WheelOdometry};
use crate::params::Params;

/// Samples waiting for the other stream; the oldest are dropped beyond this.
const MAX_QUEUE: usize = 200;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuSample {
    /// ns
    pub stamp: i64,
    /// rad/s, angular velocity about base_link z.
    pub gyro_z: f64,
}

/// The estimate at one joint-state stamp.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate {
    /// ns
    pub stamp: i64,
    /// m, m, rad in the odom frame.
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    /// m/s and rad/s in base_link.
    pub speed: f64,
    pub yaw_rate: f64,
    /// rad/s, estimated gyro bias.
    pub gyro_bias: f64,
    /// Covariance of (x, y, yaw).
    pub pose_covariance: [[f64; 3]; 3],
    /// Covariance of (speed, yaw rate).
    pub twist_covariance: [[f64; 2]; 2],
    pub standstill: bool,
}

#[derive(Clone, Debug)]
pub struct Odometry {
    params: Params,
    pub(crate) ekf: Option<Ekf>,
    wheels: WheelOdometry,
    joints: VecDeque<JointSample>,
    imus: VecDeque<ImuSample>,
    first_joint: Option<i64>,
    newest_joint: Option<i64>,
    newest_imu: Option<i64>,
    /// Stamp of the latest measurements.
    processed: Option<i64>,
    /// s, the interval up to `processed`, not yet integrated into position and heading.
    pub(crate) pending: f64,
    standstill: bool,
    /// Number of clock resets so far.
    pub resets: u64,
    /// Measurements rejected as outliers so far (innovation beyond `innovation_gate`).
    pub rejected: u64,
    /// The latest problem (a dropped or unusable sample), for the heartbeat. The caller clears it.
    pub problem: Option<String>,
}

impl Odometry {
    pub fn new(params: Params) -> Self {
        Self {
            params,
            ekf: None,
            wheels: WheelOdometry::default(),
            joints: VecDeque::new(),
            imus: VecDeque::new(),
            first_joint: None,
            newest_joint: None,
            newest_imu: None,
            processed: None,
            pending: 0.0,
            standstill: true,
            resets: 0,
            rejected: 0,
            problem: None,
        }
    }

    pub fn params(&self) -> &Params {
        &self.params
    }

    /// True while the filter runs without the IMU.
    pub fn imu_absent(&self) -> bool {
        let timeout = (self.params.imu_timeout * 1e9) as i64;
        match (self.newest_joint, self.newest_imu, self.first_joint) {
            (Some(joint), Some(imu), _) => joint - imu > timeout,
            (Some(joint), None, Some(first)) => joint - first > timeout,
            _ => false,
        }
    }

    pub fn add_joints(&mut self, sample: JointSample) -> Vec<Estimate> {
        if !self.accept(sample.stamp, self.newest_joint, "/joint_states") {
            return Vec::new();
        }
        self.newest_joint = Some(sample.stamp);
        self.first_joint.get_or_insert(sample.stamp);
        push_bounded(&mut self.joints, sample);
        self.drain()
    }

    pub fn add_imu(&mut self, sample: ImuSample) -> Vec<Estimate> {
        if !self.accept(sample.stamp, self.newest_imu, "/imu") {
            return Vec::new();
        }
        self.newest_imu = Some(sample.stamp);
        push_bounded(&mut self.imus, sample);
        self.drain()
    }

    /// Checks a new sample's stamp against its stream; resets on a clock jump back.
    fn accept(&mut self, stamp: i64, newest: Option<i64>, topic: &str) -> bool {
        match newest {
            Some(newest) if stamp == newest => {
                self.problem = Some(format!("dropped {topic}: repeated stamp"));
                false
            }
            Some(newest) if stamp < newest => {
                self.reset();
                true
            }
            _ => true,
        }
    }

    fn reset(&mut self) {
        let resets = self.resets + 1;
        *self = Self::new(self.params.clone());
        self.resets = resets;
    }

    fn drain(&mut self) -> Vec<Estimate> {
        let mut out = Vec::new();
        loop {
            let imu_first = match (self.imus.front(), self.joints.front()) {
                (Some(imu), Some(joint)) => imu.stamp <= joint.stamp,
                (Some(_), None) => true,
                (None, Some(_)) => false,
                (None, None) => break,
            };
            if imu_first {
                let stamp = self.imus.front().map_or(0, |s| s.stamp);
                // The joint stream must have reached it, or a joint state with an earlier stamp might still come.
                if self.newest_joint.is_none_or(|joint| joint < stamp) {
                    break;
                }
                if let Some(sample) = self.imus.pop_front() {
                    self.process_imu(&sample);
                }
            } else {
                let stamp = self.joints.front().map_or(0, |s| s.stamp);
                if !self.imu_absent() && self.newest_imu.is_none_or(|imu| imu < stamp) {
                    break;
                }
                if let Some(sample) = self.joints.pop_front() {
                    if let Some(estimate) = self.process_joints(&sample) {
                        out.push(estimate);
                    }
                }
            }
        }
        out
    }

    /// Predicts the filter to `stamp`. False if the stamp lies before what was already processed.
    fn advance(&mut self, stamp: i64) -> bool {
        let (Some(ekf), Some(processed)) = (self.ekf.as_mut(), self.processed) else {
            return false;
        };
        if stamp < processed {
            return false;
        }
        if stamp > processed {
            // Integrate the finished interval with its updated rates, then open the next one.
            ekf.integrate(self.pending, &self.params);
            self.pending = (stamp - processed) as f64 * 1e-9;
            ekf.predict_rates(self.pending, &self.params);
            self.processed = Some(stamp);
        }
        true
    }

    fn process_imu(&mut self, sample: &ImuSample) {
        if self.ekf.is_none() {
            return; // nothing to correct before the first joint state
        }
        if !self.advance(sample.stamp) {
            self.problem = Some("dropped /imu: older than the processed joint states".into());
            return;
        }
        let gate = Some(self.params.innovation_gate);
        let var = self.params.gyro_noise_std.powi(2);
        if let Some(ekf) = self.ekf.as_mut() {
            if !ekf.update_gyro(sample.gyro_z, var, gate) {
                self.rejected += 1;
                self.problem = Some(format!(
                    "rejected /imu gyro {:.3} rad/s: outlier",
                    sample.gyro_z
                ));
            }
        }
    }

    fn process_joints(&mut self, sample: &JointSample) -> Option<Estimate> {
        let reading = match self.wheels.update(sample, &self.params) {
            Ok(reading) => reading,
            Err(err) => {
                self.problem = Some(format!("dropped /joint_states: {err}"));
                return None;
            }
        };
        if self.ekf.is_none() {
            self.ekf = Some(Ekf::new(&self.params));
            self.processed = Some(sample.stamp);
        }
        if !self.advance(sample.stamp) {
            self.problem =
                Some("dropped /joint_states: older than the processed IMU samples".into());
            return None;
        }
        let wheels_only = self.imu_absent();
        let p = &self.params;
        let gate = Some(p.innovation_gate);
        let ekf = self.ekf.as_mut()?;
        let mut rejected: Vec<&str> = Vec::new();
        let speed = reading.speed();
        let speed_var = 0.5 * p.wheel_speed_std.powi(2) + (p.wheel_slip_std * speed).powi(2);
        self.standstill = reading.standstill;
        if reading.standstill {
            ekf.update_standstill();
        } else if !ekf.update_speed(speed, speed_var, gate) {
            rejected.push("wheel speed");
        }
        // The wheels' yaw rates err systematically in turns (slip, the bicycle model), and with the IMU the filter
        // would pull the gyro bias towards that error. So with an IMU they count only on straights (and the bias is
        // also learned at standstill); in turns the gyro alone measures the yaw rate.
        // A stalled steering servo (seen in the simulation while reversing) leaves the two front wheels pointing at
        // different turn centres; their mean curvature then means nothing, and "straight" can't be judged from it.
        let (left, right) = reading.steering_curvatures(p.wheelbase, p.track);
        let steering_ok = (left - right).abs() <= p.max_steering_mismatch;
        let curvature = 0.5 * (left + right);
        let straight = steering_ok && curvature.abs() < p.wheel_yaw_max_curvature;
        if !steering_ok && !reading.standstill {
            self.problem = Some(format!(
                "front steering angles disagree (curvature left {left:.2}, right {right:.2} 1/m): steering not used"
            ));
        }
        if !reading.standstill && (wheels_only || straight) {
            // Yaw rate from the rear wheels' speed difference.
            let diff_var = (2.0 * p.wheel_speed_std.powi(2)
                + 2.0 * (p.wheel_slip_std * speed).powi(2))
                / p.track.powi(2);
            if !ekf.update_yaw_rate(reading.differential_yaw_rate(p.track), diff_var, gate) {
                rejected.push("rear-wheel yaw rate");
            }
            // Yaw rate from the steering angles (bicycle model).
            let curvature_std = p.steering_std / p.wheelbase / std::f64::consts::SQRT_2;
            let steer_var = (speed * curvature_std).powi(2)
                + (p.steering_model_std * speed * curvature).powi(2)
                + curvature.powi(2) * speed_var;
            if steering_ok && !ekf.update_yaw_rate(speed * curvature, steer_var, gate) {
                rejected.push("steering yaw rate");
            }
        }
        if !rejected.is_empty() {
            self.rejected += rejected.len() as u64;
            self.problem = Some(format!("rejected outliers: {}", rejected.join(", ")));
        }
        Some(self.estimate(sample.stamp))
    }

    fn estimate(&mut self, stamp: i64) -> Estimate {
        let ekf = self.ekf.as_mut().expect("estimate needs a running filter");
        ekf.integrate(self.pending, &self.params);
        self.pending = 0.0;
        let (x, p) = (&ekf.x, &ekf.p);
        let pose = [X, Y, YAW];
        let twist = [V, W];
        Estimate {
            stamp,
            x: x[X],
            y: x[Y],
            yaw: x[YAW],
            speed: x[V],
            yaw_rate: x[W],
            gyro_bias: x[BIAS],
            pose_covariance: pose.map(|i| pose.map(|j| p[(i, j)])),
            twist_covariance: twist.map(|i| twist.map(|j| p[(i, j)])),
            standstill: self.standstill,
        }
    }
}

fn push_bounded<T>(queue: &mut VecDeque<T>, item: T) {
    queue.push_back(item);
    while queue.len() > MAX_QUEUE {
        queue.pop_front();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synth::{self, Leg};

    fn route() -> Vec<synth::Step> {
        synth::drive(
            &[
                Leg::new(2.0, 1.0, 0.0),
                Leg::new(2.0, 1.0, 0.5),
                Leg::new(1.0, 0.0, 0.0),
            ],
            Some(synth::Noise::sim(7)),
            &Params::default(),
        )
    }

    fn run(steps: &[synth::Step], imu_before_joints: bool) -> Vec<Estimate> {
        let mut odom = Odometry::new(Params::default());
        let mut out = Vec::new();
        for step in steps {
            if imu_before_joints {
                out.extend(odom.add_imu(step.imu));
                out.extend(odom.add_joints(step.joints.clone()));
            } else {
                out.extend(odom.add_joints(step.joints.clone()));
                out.extend(odom.add_imu(step.imu));
            }
        }
        out
    }

    #[test]
    fn the_callback_order_does_not_change_the_result() {
        let steps = route();
        let a = run(&steps, true);
        let b = run(&steps, false);
        // The joint stream runs a few samples ahead of the IMU, then the IMU catches up in one go.
        let mut odom = Odometry::new(Params::default());
        let mut c = Vec::new();
        for chunk in steps.chunks(5) {
            for step in chunk {
                c.extend(odom.add_joints(step.joints.clone()));
            }
            for step in chunk {
                c.extend(odom.add_imu(step.imu));
            }
        }
        assert_eq!(a.len(), steps.len());
        assert_eq!(a, b);
        assert_eq!(a, c);
    }

    #[test]
    fn without_imu_the_wheels_alone_drive_it() {
        let steps = route();
        let mut odom = Odometry::new(Params::default());
        let mut out = Vec::new();
        for step in &steps {
            out.extend(odom.add_joints(step.joints.clone()));
        }
        assert!(odom.imu_absent());
        // Waits for the IMU for imu_timeout (10 samples), then processes the backlog.
        assert_eq!(out.len(), steps.len());
        let (last, truth) = (out.last().unwrap(), &steps.last().unwrap().truth);
        assert!((last.x - truth.x).hypot(last.y - truth.y) < 0.1);
    }

    #[test]
    fn a_clock_reset_starts_again_at_the_origin() {
        let steps = route();
        let mut odom = Odometry::new(Params::default());
        for step in &steps {
            odom.add_imu(step.imu);
            odom.add_joints(step.joints.clone());
        }
        assert_eq!(odom.resets, 0);
        // The simulation restarts: the same drive again, from stamp 1 s.
        let mut out = Vec::new();
        for step in &steps[..10] {
            out.extend(odom.add_imu(step.imu));
            out.extend(odom.add_joints(step.joints.clone()));
        }
        assert_eq!(odom.resets, 1);
        assert_eq!(
            out.first().map(|e| (e.x, e.y, e.yaw)),
            Some((0.0, 0.0, 0.0))
        );
    }

    #[test]
    fn repeated_stamps_are_dropped() {
        let steps = route();
        let mut odom = Odometry::new(Params::default());
        odom.add_imu(steps[0].imu);
        assert_eq!(odom.add_joints(steps[0].joints.clone()).len(), 1);
        assert!(odom.add_joints(steps[0].joints.clone()).is_empty());
        assert!(odom.problem.take().unwrap().contains("repeated"));
    }
}
