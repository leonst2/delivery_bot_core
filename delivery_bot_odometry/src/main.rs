//! Wheel and IMU odometry with its own EKF (delivery_bot_core#7).
//!
//! The rclrs node around the `delivery_bot_odometry` library: `/joint_states` and `/imu` in, `/odom` and the TF
//! `odom -> base_link` out, once per joint state. The library processes the two inputs in stamp order, so the order in
//! which the callbacks run doesn't change the output.

use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use anyhow::{anyhow, Result};
use rclrs::*;
use ros_env::builtin_interfaces::msg::Time;
use ros_env::delivery_bot_interfaces::msg::Heartbeat;
use ros_env::geometry_msgs::msg::TransformStamped;
use ros_env::nav_msgs::msg::Odometry as OdometryMsg;
use ros_env::sensor_msgs::msg::{Imu, JointState};
use ros_env::tf2_msgs::msg::TFMessage;

use delivery_bot_odometry::{Estimate, ImuSample, JointSample, Odometry, Params};

/// A problem turns the heartbeat to WARN for this long.
const WARN_HOLD: Duration = Duration::from_secs(2);
/// Without a joint state for this long the heartbeat says the input stalled (simulation paused or stopped).
const STALL: Duration = Duration::from_secs(1);
/// Variance reported for what planar odometry doesn't estimate (z, roll, pitch and their rates).
const UNKNOWN_VARIANCE: f64 = 1e6;
/// Variance of the lateral and vertical velocity: zero for a car-like robot without slip, up to a little noise.
const NONHOLONOMIC_VARIANCE: f64 = 1e-4;

fn stamp_ns(stamp: &Time) -> i64 {
    stamp.sec as i64 * 1_000_000_000 + stamp.nanosec as i64
}

fn to_stamp(ns: i64) -> Time {
    Time {
        sec: ns.div_euclid(1_000_000_000) as i32,
        nanosec: ns.rem_euclid(1_000_000_000) as u32,
    }
}

struct Frames {
    odom: String,
    base: String,
}

/// `/odom` for an estimate. Covariances are row-major 6x6 over (x, y, z, roll, pitch, yaw).
fn odometry_msg(e: &Estimate, frames: &Frames) -> OdometryMsg {
    let mut msg = OdometryMsg::default();
    msg.header.stamp = to_stamp(e.stamp);
    msg.header.frame_id = frames.odom.clone();
    msg.child_frame_id = frames.base.clone();

    let pose = &mut msg.pose.pose;
    pose.position.x = e.x;
    pose.position.y = e.y;
    pose.orientation.z = (0.5 * e.yaw).sin();
    pose.orientation.w = (0.5 * e.yaw).cos();
    let planar = [0, 1, 5]; // x, y, yaw
    let cov = &mut msg.pose.covariance;
    for (i, &row) in planar.iter().enumerate() {
        for (j, &col) in planar.iter().enumerate() {
            cov[row * 6 + col] = e.pose_covariance[i][j];
        }
    }
    for k in [2, 3, 4] {
        cov[k * 6 + k] = UNKNOWN_VARIANCE;
    }

    msg.twist.twist.linear.x = e.speed;
    msg.twist.twist.angular.z = e.yaw_rate;
    let rates = [0, 5]; // vx, wz
    let cov = &mut msg.twist.covariance;
    for (i, &row) in rates.iter().enumerate() {
        for (j, &col) in rates.iter().enumerate() {
            cov[row * 6 + col] = e.twist_covariance[i][j];
        }
    }
    cov[6 + 1] = NONHOLONOMIC_VARIANCE;
    cov[2 * 6 + 2] = NONHOLONOMIC_VARIANCE;
    for k in [3, 4] {
        cov[k * 6 + k] = UNKNOWN_VARIANCE;
    }
    msg
}

fn transform_msg(e: &Estimate, frames: &Frames) -> TFMessage {
    let mut t = TransformStamped::default();
    t.header.stamp = to_stamp(e.stamp);
    t.header.frame_id = frames.odom.clone();
    t.child_frame_id = frames.base.clone();
    t.transform.translation.x = e.x;
    t.transform.translation.y = e.y;
    t.transform.rotation.z = (0.5 * e.yaw).sin();
    t.transform.rotation.w = (0.5 * e.yaw).cos();
    TFMessage {
        transforms: vec![t],
    }
}

struct State {
    odometry: Odometry,
    estimates: u64,
    last_joints: Option<Instant>,
    last_problem: Option<(Instant, String)>,
    resets: u64,
}

impl State {
    /// Remembers the library's latest problem for the heartbeat.
    fn collect_problem(&mut self) {
        if let Some(problem) = self.odometry.problem.take() {
            self.last_problem = Some((Instant::now(), problem));
        }
        if self.odometry.resets != self.resets {
            self.resets = self.odometry.resets;
            self.last_problem = Some((
                Instant::now(),
                "clock jumped back: odometry restarted at the origin".into(),
            ));
        }
    }

    fn heartbeat(&self) -> (u8, String) {
        if let Some((when, what)) = &self.last_problem {
            if when.elapsed() < WARN_HOLD {
                return (Heartbeat::WARN, what.clone());
            }
        }
        // No input is not a fault: the stack runs without the simulation in CI and before Play.
        let Some(last) = self.last_joints else {
            return (Heartbeat::OK, "waiting for /joint_states".into());
        };
        if last.elapsed() > STALL {
            return (
                Heartbeat::OK,
                format!("no /joint_states for {:.0} s", last.elapsed().as_secs_f64()),
            );
        }
        if self.odometry.imu_absent() {
            return (Heartbeat::WARN, "no /imu: wheels only".into());
        }
        (Heartbeat::OK, format!("{} estimates", self.estimates))
    }
}

fn lock(state: &Mutex<State>) -> MutexGuard<'_, State> {
    state
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn declare_params(node: &Node) -> Result<Params> {
    let d = Params::default();
    let f = |name: &str, default: f64| -> Result<f64> {
        Ok(node
            .declare_parameter(name)
            .default(default)
            .mandatory()?
            .get())
    };
    let params = Params {
        wheelbase: f("wheelbase", d.wheelbase)?,
        track: f("track", d.track)?,
        wheel_radius: f("wheel_radius", d.wheel_radius)?,
        wheel_speed_std: f("wheel_speed_std", d.wheel_speed_std)?,
        wheel_slip_std: f("wheel_slip_std", d.wheel_slip_std)?,
        wheel_scale_std: f("wheel_scale_std", d.wheel_scale_std)?,
        steering_std: f("steering_std", d.steering_std)?,
        steering_model_std: f("steering_model_std", d.steering_model_std)?,
        wheel_yaw_max_curvature: f("wheel_yaw_max_curvature", d.wheel_yaw_max_curvature)?,
        gyro_noise_std: f("gyro_noise_std", d.gyro_noise_std)?,
        gyro_bias_random_walk: f("gyro_bias_random_walk", d.gyro_bias_random_walk)?,
        gyro_bias_initial_std: f("gyro_bias_initial_std", d.gyro_bias_initial_std)?,
        accel_noise: f("accel_noise", d.accel_noise)?,
        yaw_accel_noise: f("yaw_accel_noise", d.yaw_accel_noise)?,
        position_noise: f("position_noise", d.position_noise)?,
        yaw_noise: f("yaw_noise", d.yaw_noise)?,
        standstill_speed: f("standstill_speed", d.standstill_speed)?,
        max_encoder_mismatch: f("max_encoder_mismatch", d.max_encoder_mismatch)?,
        innovation_gate: f("innovation_gate", d.innovation_gate)?,
        max_steering_mismatch: f("max_steering_mismatch", d.max_steering_mismatch)?,
        imu_timeout: f("imu_timeout", d.imu_timeout)?,
    };
    params
        .validate()
        .map_err(|err| anyhow!("invalid parameters: {err}"))?;
    Ok(params)
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("odometry")?;

    let params = declare_params(&node)?;
    let string = |name: &str, default: &str| -> Result<String> {
        let value: Arc<str> = node
            .declare_parameter(name)
            .default(Arc::from(default))
            .mandatory()?
            .get();
        Ok(value.to_string())
    };
    let frames = Arc::new(Frames {
        odom: string("odom_frame", "odom")?,
        base: string("base_frame", "base_link")?,
    });
    let publish_tf: bool = node
        .declare_parameter("publish_tf")
        .default(true)
        .mandatory()?
        .get();
    let heartbeat_period: f64 = node
        .declare_parameter("heartbeat_period")
        .default(0.25)
        .mandatory()?
        .get();

    let state = Arc::new(Mutex::new(State {
        odometry: Odometry::new(params),
        estimates: 0,
        last_joints: None,
        last_problem: None,
        resets: 0,
    }));

    let odom_publisher = node.create_publisher::<OdometryMsg>("/odom".keep_last(10).reliable())?;
    let tf_publisher = node.create_publisher::<TFMessage>("/tf".keep_last(100).reliable())?;
    let publish = {
        let frames = Arc::clone(&frames);
        move |estimates: &[Estimate]| {
            for e in estimates {
                if let Err(err) = odom_publisher.publish(odometry_msg(e, &frames)) {
                    eprintln!("failed to publish /odom: {err}");
                }
                if publish_tf {
                    if let Err(err) = tf_publisher.publish(transform_msg(e, &frames)) {
                        eprintln!("failed to publish /tf: {err}");
                    }
                }
            }
        }
    };
    let publish = Arc::new(publish);

    let s = Arc::clone(&state);
    let p = Arc::clone(&publish);
    let _joints = node.create_subscription::<JointState, _>(
        "/joint_states".keep_last(50),
        move |msg: JointState| {
            let estimates = {
                let mut state = lock(&s);
                state.last_joints = Some(Instant::now());
                let estimates = state.odometry.add_joints(JointSample {
                    stamp: stamp_ns(&msg.header.stamp),
                    name: msg.name,
                    position: msg.position,
                    velocity: msg.velocity,
                });
                state.estimates += estimates.len() as u64;
                state.collect_problem();
                estimates
            };
            p(&estimates);
        },
    )?;

    let s = Arc::clone(&state);
    let p = Arc::clone(&publish);
    let _imu = node.create_subscription::<Imu, _>("/imu".keep_last(50), move |msg: Imu| {
        let estimates = {
            let mut state = lock(&s);
            let estimates = state.odometry.add_imu(ImuSample {
                stamp: stamp_ns(&msg.header.stamp),
                gyro_z: msg.angular_velocity.z,
            });
            state.estimates += estimates.len() as u64;
            state.collect_problem();
            estimates
        };
        p(&estimates);
    })?;

    let heartbeat_publisher = node.create_publisher::<Heartbeat>("/heartbeat")?;
    let heartbeat_node = node.clone();
    let s = Arc::clone(&state);
    // Steady clock on purpose: with use_sim_time, a node-clock timer stops without /clock.
    let _timer = node.create_timer_repeating(
        Duration::from_secs_f64(heartbeat_period).steady_time(),
        move || {
            let (status, detail) = lock(&s).heartbeat();
            let mut msg = Heartbeat {
                node: heartbeat_node.name(),
                status,
                detail,
                ..Default::default()
            };
            if let Ok((sec, nanosec)) = heartbeat_node.get_clock().now().to_sec_nanosec() {
                msg.header.stamp.sec = sec;
                msg.header.stamp.nanosec = nanosec;
            }
            if let Err(err) = heartbeat_publisher.publish(&msg) {
                eprintln!("failed to publish heartbeat: {err}");
            }
        },
    )?;

    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn estimate() -> Estimate {
        Estimate {
            stamp: 3_500_000_000,
            x: 1.0,
            y: -2.0,
            yaw: 1.0,
            speed: 0.7,
            yaw_rate: 0.2,
            gyro_bias: 0.0,
            pose_covariance: [[0.1, 0.01, 0.02], [0.01, 0.2, 0.03], [0.02, 0.03, 0.3]],
            twist_covariance: [[0.4, 0.05], [0.05, 0.5]],
            standstill: false,
        }
    }

    fn frames() -> Frames {
        Frames {
            odom: "odom".into(),
            base: "base_link".into(),
        }
    }

    #[test]
    fn odometry_message_layout() {
        let msg = odometry_msg(&estimate(), &frames());
        assert_eq!(
            (msg.header.stamp.sec, msg.header.stamp.nanosec),
            (3, 500_000_000)
        );
        assert_eq!(msg.header.frame_id, "odom");
        assert_eq!(msg.child_frame_id, "base_link");
        let q = &msg.pose.pose.orientation;
        assert!((2.0 * q.z.atan2(q.w) - 1.0).abs() < 1e-12);
        let c = &msg.pose.covariance;
        assert_eq!((c[0], c[1], c[5]), (0.1, 0.01, 0.02));
        assert_eq!((c[6], c[7], c[11]), (0.01, 0.2, 0.03));
        assert_eq!((c[30], c[31], c[35]), (0.02, 0.03, 0.3));
        assert_eq!(c[14], UNKNOWN_VARIANCE);
        let t = &msg.twist.covariance;
        assert_eq!((t[0], t[5], t[30], t[35]), (0.4, 0.05, 0.05, 0.5));
        assert_eq!(msg.twist.twist.linear.x, 0.7);
        assert_eq!(msg.twist.twist.angular.z, 0.2);
    }

    #[test]
    fn transform_matches_the_pose() {
        let tf = transform_msg(&estimate(), &frames());
        let t = &tf.transforms[0];
        assert_eq!(
            (t.header.frame_id.as_str(), t.child_frame_id.as_str()),
            ("odom", "base_link")
        );
        assert_eq!(
            (t.transform.translation.x, t.transform.translation.y),
            (1.0, -2.0)
        );
    }
}
