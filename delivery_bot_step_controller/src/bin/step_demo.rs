//! step_demo: drives a series of steps through `/execute_step` and measures how well they were followed.
//!
//! For checks in the simulation before localization (#8) and the executive (#21) exist. From the robot's current pose
//! in `--frame` (default `odom`), it lays out a straight line or an arc, then sends the next `--step-size` of it as one
//! `ExecuteStep` goal after another, like the executive will. While the steps run it samples the robot's cross-track
//! error against the whole line, and at the end it prints the RMS and the step-length errors.
//!
//! ```text
//! ros2 run delivery_bot_step_controller step_demo [--shape straight|left|right] [--radius 2.0] [--steps 10]
//!     [--step-size 0.5] [--speed 0.5] [--reverse] [--frame odom]
//! ```

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::{anyhow, bail, Result};
use futures::FutureExt;
use rclrs::*;
use ros_env::delivery_bot_interfaces::action::{ExecuteStep, ExecuteStep_Goal};
use ros_env::geometry_msgs::msg::PoseStamped;
use ros_env::nav_msgs::msg::Path as PathMsg;
use ros_env::tf2_msgs::msg::TFMessage;

use delivery_bot_geometry::{
    closest_point, cross_track_error, yaw_from_quaternion, Path, Pose2, Segment, TfBuffer,
};

const SPIN: Duration = Duration::from_millis(10);
const SPACING: f64 = 0.05;

struct Options {
    shape: String,
    radius: f64,
    steps: usize,
    step_size: f64,
    speed: f64,
    reverse: bool,
    frame: String,
}

fn parse() -> Result<Options> {
    let mut o = Options {
        shape: "straight".to_owned(),
        radius: 2.0,
        steps: 10,
        step_size: 0.5,
        speed: 0.5,
        reverse: false,
        frame: "odom".to_owned(),
    };
    let args: Vec<String> = std::env::args()
        .skip(1)
        .take_while(|a| a != "--ros-args")
        .collect();
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        let mut value = || {
            it.next()
                .cloned()
                .ok_or_else(|| anyhow!("{arg} needs a value"))
        };
        match arg.as_str() {
            "--shape" => o.shape = value()?,
            "--radius" => o.radius = value()?.parse()?,
            "--steps" => o.steps = value()?.parse()?,
            "--step-size" => o.step_size = value()?.parse()?,
            "--speed" => o.speed = value()?.parse()?,
            "--frame" => o.frame = value()?,
            "--reverse" => o.reverse = true,
            other => bail!("unknown argument {other}"),
        }
    }
    if !["straight", "left", "right"].contains(&o.shape.as_str()) {
        bail!("--shape must be straight, left or right");
    }
    Ok(o)
}

/// The whole line or arc, a little longer than the steps need.
fn reference(o: &Options, start: Pose2) -> Path {
    let sign = if o.reverse { -1.0 } else { 1.0 };
    #[allow(clippy::cast_precision_loss)]
    let length = sign * (o.steps as f64 * o.step_size + 1.0);
    let segment = match o.shape.as_str() {
        "left" => Segment::left(length, o.radius),
        "right" => Segment::right(length, o.radius),
        _ => Segment::straight(length),
    };
    Path::new(start, vec![segment])
}

fn path_msg(path: &Path, s0: f64, s1: f64, frame: &str) -> PathMsg {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = ((s1 - s0) / SPACING).ceil().max(1.0) as usize;
    let mut msg = PathMsg::default();
    msg.header.frame_id = frame.to_owned();
    msg.poses = (0..=n)
        .map(|i| {
            #[allow(clippy::cast_precision_loss)]
            let pose = path.pose_at(s0 + (s1 - s0) * i as f64 / n as f64);
            let mut p = PoseStamped::default();
            p.header.frame_id = frame.to_owned();
            p.pose.position.x = pose.x;
            p.pose.position.y = pose.y;
            p.pose.orientation.z = (0.5 * pose.yaw).sin();
            p.pose.orientation.w = (0.5 * pose.yaw).cos();
            p
        })
        .collect();
    msg
}

fn rms(values: &[f64]) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    #[allow(clippy::cast_precision_loss)]
    let n = values.len() as f64;
    (values.iter().map(|v| v * v).sum::<f64>() / n).sqrt()
}

fn main() -> Result<()> {
    let o = parse()?;
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("step_demo")?;

    let tf = Arc::new(Mutex::new(TfBuffer::new(2_000_000_000, 200_000_000)));
    let insert = |tf: &Arc<Mutex<TfBuffer>>, msg: &TFMessage, is_static: bool| {
        let mut tf = tf.lock().unwrap_or_else(|p| p.into_inner());
        for t in &msg.transforms {
            let (p, q) = (&t.transform.translation, &t.transform.rotation);
            let stamp =
                i64::from(t.header.stamp.sec) * 1_000_000_000 + i64::from(t.header.stamp.nanosec);
            let pose = Pose2::new(p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w));
            tf.insert(
                &t.header.frame_id,
                &t.child_frame_id,
                stamp,
                pose,
                is_static,
            );
        }
    };
    let t = Arc::clone(&tf);
    let _tf =
        node.create_subscription::<TFMessage, _>("/tf".keep_last(100), move |m: TFMessage| {
            insert(&t, &m, false);
        })?;
    let t = Arc::clone(&tf);
    let _tf_static = node.create_subscription::<TFMessage, _>(
        "/tf_static".keep_last(100).reliable().transient_local(),
        move |m: TFMessage| insert(&t, &m, true),
    )?;
    let client = node.create_action_client::<ExecuteStep>("/execute_step")?;

    // The robot pose at the newest base_link transform, and that stamp.
    let robot = |frame: &str| -> Option<(i64, Pose2)> {
        let tf = tf.lock().unwrap_or_else(|p| p.into_inner());
        let stamp = tf.newest_stamp("base_link")?;
        tf.lookup(frame, "base_link", stamp)
            .ok()
            .map(|pose| (stamp, pose))
    };
    let spin = |executor: &mut Executor| {
        for err in executor.spin(SpinOptions::default().timeout(SPIN)) {
            if !matches!(
                err,
                RclrsError::RclError {
                    code: RclReturnCode::Timeout,
                    ..
                }
            ) {
                eprintln!("spin: {err}");
            }
        }
    };

    let deadline = Instant::now() + Duration::from_secs(10);
    let start = loop {
        spin(&mut executor);
        if let (Some((_, pose)), Ok(true)) = (robot(&o.frame), client.server_is_available()) {
            break pose;
        }
        if Instant::now() > deadline {
            bail!(
                "no {} -> base_link transform or no /execute_step server",
                o.frame
            );
        }
    };
    let line = reference(&o, start);
    println!(
        "{} {} steps of {} m from ({:.2}, {:.2}, {:.1}°) in {}",
        if o.reverse { "reverse" } else { "forward" },
        o.steps,
        o.step_size,
        start.x,
        start.y,
        start.yaw.to_degrees(),
        o.frame
    );

    let mut cross_track = Vec::new();
    let mut length_errors = Vec::new();
    let mut last_stamp = 0;
    for step in 0..o.steps {
        let Some((_, pose)) = robot(&o.frame) else {
            bail!("lost the {} -> base_link transform", o.frame);
        };
        let s0 = closest_point(&line, pose.position(), 0.0, f64::INFINITY).s;
        let goal = ExecuteStep_Goal {
            path: path_msg(&line, s0, (s0 + o.step_size).min(line.length()), &o.frame),
            step_size: o.step_size as f32,
            max_speed: o.speed as f32,
        };
        let mut requested = client.request_goal(goal);
        let goal_client = loop {
            spin(&mut executor);
            match requested.try_recv() {
                Ok(Some(goal_client)) => break goal_client,
                Ok(None) => bail!("step {step}: goal rejected"),
                Err(_) => {}
            }
        };
        let (status, result) = loop {
            spin(&mut executor);
            if let Some((stamp, pose)) = robot(&o.frame) {
                if stamp != last_stamp {
                    last_stamp = stamp;
                    let c = closest_point(&line, pose.position(), 0.0, f64::INFINITY);
                    cross_track.push(cross_track_error(&c.pose, pose.position()));
                }
            }
            if let Some(done) = goal_client.result.clone().now_or_never() {
                break done;
            }
        };
        let error = f64::from(result.distance_travelled) - o.step_size;
        length_errors.push(error);
        println!(
            "step {step}: {status:?} code {} travelled {:.3} m (error {:+.3}), final cross-track {:+.3} m",
            result.error_code, result.distance_travelled, error, result.final_cross_track_error
        );
        if !result.success {
            break;
        }
    }

    let mut sorted: Vec<f64> = length_errors.iter().map(|e| e.abs()).collect();
    sorted.sort_by(f64::total_cmp);
    let within = sorted.iter().filter(|e| **e <= 0.05).count();
    println!(
        "cross-track RMS {:.4} m (max {:.4} m, {} samples); step length error max {:.3} m, {} of {} within 0.05 m",
        rms(&cross_track),
        cross_track.iter().fold(0.0_f64, |m, e| m.max(e.abs())),
        cross_track.len(),
        sorted.last().copied().unwrap_or(0.0),
        within,
        sorted.len()
    );
    Ok(())
}
