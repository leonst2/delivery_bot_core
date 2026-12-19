//! Step controller node (delivery_bot_core#19): the `ExecuteStep` action on `/execute_step`.
//!
//! The rclrs node around the `delivery_bot_step_controller` library. A goal's path becomes a [`StepController`];
//! a control timer on the node clock (sim time in the simulation) feeds it the robot pose from `/tf`, the odometry
//! from `/odom`, and publishes its commands on `/drive_cmd_raw`, which the safety supervisor (#20) forwards to
//! `/drive_cmd`. Commands are published only while a step runs, including its stop phase, so the controller never
//! fights another command source between steps. With `viz: true` it also draws the running step on `/viz/step`
//! (delivery_bot_core#6): the step's path, the closest point and the preview point.

use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

use anyhow::{anyhow, Result};
use futures::channel::oneshot;
use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as TimeMsg;
use ros_env::delivery_bot_interfaces::action::{
    ExecuteStep, ExecuteStep_Feedback, ExecuteStep_Goal, ExecuteStep_Result,
};
use ros_env::delivery_bot_interfaces::msg::{AckermannCommand, Heartbeat};
use ros_env::geometry_msgs::msg::{Point, Pose};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::std_msgs::msg::ColorRGBA;
use ros_env::tf2_msgs::msg::TFMessage;
use ros_env::visualization_msgs::msg::{Marker, MarkerArray};

use delivery_bot_geometry::{yaw_from_quaternion, Pose2, TfBuffer};
use delivery_bot_step_controller::{Inputs, Outcome, Params, Phase, Report, StepController};

const TF_HISTORY_NS: i64 = 2_000_000_000;
const NS: f64 = 1e-9;

fn stamp_ns(stamp: &TimeMsg) -> i64 {
    i64::from(stamp.sec) * 1_000_000_000 + i64::from(stamp.nanosec)
}

fn to_stamp(ns: i64) -> TimeMsg {
    TimeMsg {
        sec: i32::try_from(ns.div_euclid(1_000_000_000)).unwrap_or(i32::MAX),
        nanosec: u32::try_from(ns.rem_euclid(1_000_000_000)).unwrap_or(0),
    }
}

fn pose2(pose: &Pose) -> Pose2 {
    let q = &pose.orientation;
    Pose2::new(
        pose.position.x,
        pose.position.y,
        yaw_from_quaternion(q.x, q.y, q.z, q.w),
    )
}

fn insert_transforms(tf: &mut TfBuffer, msg: &TFMessage, is_static: bool) {
    for t in &msg.transforms {
        let (p, q) = (&t.transform.translation, &t.transform.rotation);
        tf.insert(
            &t.header.frame_id,
            &t.child_frame_id,
            stamp_ns(&t.header.stamp),
            Pose2::new(p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)),
            is_static,
        );
    }
}

struct Odom {
    stamp: i64,
    pose: Pose2,
    speed: f64,
}

/// How a step ended, sent from the control timer to the goal's task.
struct Finished {
    outcome: Outcome,
    report: Report,
}

struct Active {
    id: u64,
    frame: String,
    controller: StepController,
    done: Option<oneshot::Sender<Finished>>,
    feedback: FeedbackPublisher<ExecuteStep>,
    last_tick: Option<i64>,
}

impl Active {
    fn finish(&mut self, outcome: Outcome) {
        if let Some(done) = self.done.take() {
            let report = self.controller.report();
            done.send(Finished { outcome, report }).ok();
        }
    }
}

struct State {
    params: Params,
    base_frame: String,
    tf: TfBuffer,
    odom: Option<Odom>,
    active: Option<Active>,
    /// The last steering command, kept across steps (the servo stays where it was).
    steering: f64,
    next_id: u64,
    problem: Option<String>,
}

impl State {
    /// The pose at the newest base_link transform (not at `now`: the node clock can lag behind the transforms),
    /// and the newest odometry, each only if it is at most `stale_timeout` old.
    fn inputs(&mut self, frame: &str, now: i64) -> Inputs {
        let stale_ns = (self.params.stale_timeout / NS) as i64;
        let newest = self.tf.newest_stamp(&self.base_frame);
        let pose = match newest {
            None => Err(format!("no transform to {}", self.base_frame)),
            Some(stamp) if now - stamp > stale_ns => Err(format!(
                "the newest transform to {} is {:.3} s old",
                self.base_frame,
                (now - stamp) as f64 * NS
            )),
            Some(stamp) => self.tf.lookup(frame, &self.base_frame, stamp),
        };
        let pose = match pose {
            Ok(pose) => Some(pose),
            Err(err) => {
                self.problem = Some(err);
                None
            }
        };
        let odom = self
            .odom
            .as_ref()
            .filter(|odom| now - odom.stamp <= stale_ns);
        if odom.is_none() {
            self.problem = Some("no current /odom".to_owned());
        } else if pose.is_some() {
            // Both fresh again: a short gap that the controller rode out leaves no warning behind (the problem is
            // only ever an input problem).
            self.problem = None;
        }
        Inputs {
            pose,
            odom_pose: odom.map(|o| o.pose),
            speed: odom.map(|o| o.speed),
        }
    }
}

fn lock(state: &Mutex<State>) -> MutexGuard<'_, State> {
    state
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn result_of(finished: &Finished, error_code: u8) -> ExecuteStep_Result {
    ExecuteStep_Result {
        success: error_code == ExecuteStep_Result::ERROR_NONE,
        distance_travelled: finished.report.travelled as f32,
        final_cross_track_error: finished.report.cross_track as f32,
        error_code,
    }
}

fn error_code(outcome: Outcome) -> u8 {
    match outcome {
        Outcome::Succeeded => ExecuteStep_Result::ERROR_NONE,
        Outcome::TrackingLost => ExecuteStep_Result::ERROR_TRACKING_LOST,
        Outcome::Timeout => ExecuteStep_Result::ERROR_TIMEOUT,
        Outcome::Cancelled => ExecuteStep_Result::ERROR_CANCELLED,
    }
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
        min_turning_radius: f("min_turning_radius", d.min_turning_radius)?,
        max_steering_rate: f("max_steering_rate", d.max_steering_rate)?,
        max_speed_forward: f("max_speed_forward", d.max_speed_forward)?,
        max_speed_reverse: f("max_speed_reverse", d.max_speed_reverse)?,
        default_speed: f("default_speed", d.default_speed)?,
        max_accel: f("max_accel", d.max_accel)?,
        max_decel: f("max_decel", d.max_decel)?,
        k_heading: f("k_heading", d.k_heading)?,
        k_cross_track: f("k_cross_track", d.k_cross_track)?,
        curvature_preview: f("curvature_preview", d.curvature_preview)?,
        creep_speed: f("creep_speed", d.creep_speed)?,
        stop_lead: f("stop_lead", d.stop_lead)?,
        distance_tolerance: f("distance_tolerance", d.distance_tolerance)?,
        stopped_speed: f("stopped_speed", d.stopped_speed)?,
        presteer_tolerance: f("presteer_tolerance", d.presteer_tolerance)?,
        max_cross_track_error: f("max_cross_track_error", d.max_cross_track_error)?,
        stale_timeout: f("stale_timeout", d.stale_timeout)?,
        input_loss_timeout: f("input_loss_timeout", d.input_loss_timeout)?,
        timeout_factor: f("timeout_factor", d.timeout_factor)?,
        timeout_extra: f("timeout_extra", d.timeout_extra)?,
        stop_timeout: f("stop_timeout", d.stop_timeout)?,
    };
    params
        .validate()
        .map_err(|err| anyhow!("invalid parameters: {err}"))?;
    Ok(params)
}

/// Runs one goal: builds its controller, hands it to the control timer and waits for the result or a cancel request.
async fn execute(
    node: Node,
    state: Arc<Mutex<State>>,
    requested: RequestedGoal<ExecuteStep>,
) -> TerminatedGoal {
    let goal: Arc<ExecuteStep_Goal> = Arc::clone(requested.goal());
    let executing = requested.accept().execute();
    let poses: Vec<Pose2> = goal.path.poses.iter().map(|p| pose2(&p.pose)).collect();
    let frame = goal.path.header.frame_id.clone();

    let (sender, receiver) = oneshot::channel();
    let id = {
        let mut st = lock(&state);
        let built = if frame.is_empty() {
            Err("the path has no frame_id".to_owned())
        } else {
            StepController::new(
                &st.params,
                &poses,
                f64::from(goal.step_size),
                f64::from(goal.max_speed),
                st.steering,
            )
            .map_err(|err| err.to_string())
        };
        let mut controller = match built {
            Ok(controller) => controller,
            Err(err) => {
                drop(st);
                log_warn!(node.logger(), "ExecuteStep rejected: {err}");
                return executing.aborted_with(ExecuteStep_Result {
                    error_code: ExecuteStep_Result::ERROR_INVALID_PATH,
                    ..Default::default()
                });
            }
        };
        // A new goal pre-empts the running one; its task reports it as cancelled. A replacement while the robot drives
        // continues at the current speed (continuous driving, delivery_bot_core#68): the replaced step's drive
        // command, or the measured speed when it was already braking to a stop.
        if let Some(mut previous) = st.active.take() {
            let commanded = previous.controller.commanded_speed();
            let measured = st.odom.as_ref().map_or(0.0, |odom| odom.speed);
            controller.continue_from(if commanded == 0.0 {
                measured
            } else {
                commanded
            });
            previous.finish(Outcome::Cancelled);
        }
        st.next_id += 1;
        let id = st.next_id;
        st.active = Some(Active {
            id,
            frame,
            controller,
            done: Some(sender),
            feedback: executing.feedback_publisher(),
            last_tick: None,
        });
        id
    };

    let finished = match executing.until_cancel_requested(receiver).await {
        Ok(Ok(finished)) => finished,
        Ok(Err(_)) => {
            return executing.aborted_with(ExecuteStep_Result {
                error_code: ExecuteStep_Result::ERROR_TRACKING_LOST,
                ..Default::default()
            })
        }
        Err(receiver) => {
            // Cancel requested: stop the robot first, then report.
            if let Some(active) = lock(&state).active.as_mut().filter(|a| a.id == id) {
                active.controller.cancel();
            }
            let cancelling = executing.begin_cancelling();
            return match receiver.await {
                Ok(finished) => cancelling
                    .cancelled_with(result_of(&finished, ExecuteStep_Result::ERROR_CANCELLED)),
                Err(_) => cancelling.cancelled_with(ExecuteStep_Result {
                    error_code: ExecuteStep_Result::ERROR_CANCELLED,
                    ..Default::default()
                }),
            };
        }
    };
    let code = error_code(finished.outcome);
    if finished.outcome == Outcome::Succeeded {
        executing.succeeded_with(result_of(&finished, code))
    } else {
        executing.aborted_with(result_of(&finished, code))
    }
}

/// Spacing of the drawn step path.
const VIZ_SPACING: f64 = 0.05;

fn colour(r: f32, g: f32, b: f32, a: f32) -> ColorRGBA {
    ColorRGBA { r, g, b, a }
}

fn marker(frame: &str, stamp: i64, id: i32, type_: i32, rgba: ColorRGBA, scale: f64) -> Marker {
    let mut m = Marker {
        ns: "step".to_owned(),
        id,
        type_,
        action: Marker::ADD,
        color: rgba,
        ..Default::default()
    };
    m.header.frame_id = frame.to_owned();
    m.header.stamp = to_stamp(stamp);
    m.pose.orientation.w = 1.0;
    m.scale.x = scale;
    m.scale.y = scale;
    m.scale.z = scale;
    m
}

fn point(pose: &Pose2, z: f64) -> Point {
    Point {
        x: pose.x,
        y: pose.y,
        z,
    }
}

/// `/viz/step`: the whole goal path (thin), the part this step drives (thick), the closest and the preview point.
/// `None` for the controller clears the markers (the step has ended).
fn step_markers(frame: &str, stamp: i64, controller: Option<&StepController>) -> MarkerArray {
    let mut clear = Marker {
        action: Marker::DELETEALL,
        ..Default::default()
    };
    clear.header.frame_id = frame.to_owned();
    clear.header.stamp = to_stamp(stamp);
    let mut markers = vec![clear];
    let Some(controller) = controller else {
        return MarkerArray { markers };
    };
    let path = controller.reference().path();
    let target = controller.report().target;
    let samples = |end: f64| -> Vec<Point> {
        let count = (end / VIZ_SPACING).ceil().max(1.0) as usize;
        (0..=count)
            .map(|i| point(&path.pose_at(end * i as f64 / count as f64), 0.05))
            .collect()
    };
    let mut whole = marker(
        frame,
        stamp,
        0,
        Marker::LINE_STRIP,
        colour(1.0, 1.0, 1.0, 0.4),
        0.02,
    );
    whole.points = samples(path.length());
    let mut step = marker(
        frame,
        stamp,
        1,
        Marker::LINE_STRIP,
        colour(0.2, 1.0, 0.4, 1.0),
        0.05,
    );
    step.points = samples(target);
    let (closest, preview) = controller.tracking_points();
    let mut closest_marker = marker(
        frame,
        stamp,
        2,
        Marker::SPHERE,
        colour(1.0, 1.0, 0.0, 1.0),
        0.08,
    );
    closest_marker.pose.position = point(&closest, 0.05);
    let mut preview_marker = marker(
        frame,
        stamp,
        3,
        Marker::SPHERE,
        colour(1.0, 0.3, 0.8, 1.0),
        0.08,
    );
    preview_marker.pose.position = point(&preview, 0.05);
    markers.extend([whole, step, closest_marker, preview_marker]);
    MarkerArray { markers }
}

/// One control cycle at sim time `now` (ns).
fn control(
    node: &Node,
    state: &Mutex<State>,
    publisher: &Publisher<AckermannCommand>,
    viz: Option<&Publisher<MarkerArray>>,
    now: i64,
) {
    let mut st = lock(state);
    let Some(frame) = st.active.as_ref().map(|a| a.frame.clone()) else {
        return;
    };
    let inputs = st.inputs(&frame, now);
    let base_frame = st.base_frame.clone();
    let tolerance = st.params.distance_tolerance;
    let Some(active) = st.active.as_mut() else {
        return;
    };
    let dt = active
        .last_tick
        .map_or(0.0, |last| (now - last) as f64 * NS)
        .clamp(0.0, 0.1);
    active.last_tick = Some(now);
    let command = active.controller.update(&inputs, dt);
    let report = active.controller.report();
    if let Some(viz) = viz {
        let done = matches!(report.phase, Phase::Done(_));
        let markers = step_markers(&frame, now, (!done).then_some(&active.controller));
        viz.publish(&markers).ok();
    }

    let mut msg = AckermannCommand {
        speed: command.speed as f32,
        steering_angle: command.steering_angle as f32,
        ..Default::default()
    };
    msg.header.stamp = to_stamp(now);
    msg.header.frame_id = base_frame;
    if let Err(err) = publisher.publish(&msg) {
        log_error!(node.logger(), "failed to publish /drive_cmd_raw: {err}");
    }
    active
        .feedback
        .publish(ExecuteStep_Feedback {
            distance_travelled: report.travelled as f32,
        })
        .ok();

    let Phase::Done(outcome) = report.phase else {
        st.steering = command.steering_angle;
        return;
    };
    active.finish(outcome);
    st.steering = command.steering_angle;
    st.active = None;
    st.problem = None;
    drop(st);
    log_info!(
        node.logger(),
        "step {outcome:?}: {:.3} m of {:.3} m along the path, {:.3} m travelled, cross-track RMS {:.3} m, final \
         {:.3} m, {:.2} s",
        report.progress,
        report.target,
        report.travelled,
        report.cross_track_rms,
        report.cross_track,
        report.elapsed
    );
    if report.travelled > report.target + tolerance {
        log_warn!(
            node.logger(),
            "step overshot: {:.3} m travelled for {:.3} m",
            report.travelled,
            report.target
        );
    }
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("step_controller")?;

    let params = declare_params(&node)?;
    let heartbeat_period: f64 = node
        .declare_parameter("heartbeat_period")
        .default(0.25)
        .mandatory()?
        .get();
    let control_rate: f64 = node
        .declare_parameter("control_rate")
        .default(50.0)
        .mandatory()?
        .get();
    if !(control_rate.is_finite() && control_rate > 0.0) {
        return Err(anyhow!("control_rate must be > 0, got {control_rate}"));
    }
    let base_frame: Arc<str> = node
        .declare_parameter("base_frame")
        .default(Arc::from("base_link"))
        .mandatory()?
        .get();
    let tolerance_ns = (params.stale_timeout / NS) as i64;
    let state = Arc::new(Mutex::new(State {
        params,
        base_frame: base_frame.to_string(),
        tf: TfBuffer::new(TF_HISTORY_NS, tolerance_ns),
        odom: None,
        active: None,
        steering: 0.0,
        next_id: 0,
        problem: None,
    }));

    let s = Arc::clone(&state);
    let _tf =
        node.create_subscription::<TFMessage, _>("/tf".keep_last(100), move |msg: TFMessage| {
            insert_transforms(&mut lock(&s).tf, &msg, false);
        })?;
    let s = Arc::clone(&state);
    let _tf_static = node.create_subscription::<TFMessage, _>(
        "/tf_static".keep_last(100).reliable().transient_local(),
        move |msg: TFMessage| insert_transforms(&mut lock(&s).tf, &msg, true),
    )?;
    let s = Arc::clone(&state);
    let _odom =
        node.create_subscription::<Odometry, _>("/odom".keep_last(10), move |msg: Odometry| {
            lock(&s).odom = Some(Odom {
                stamp: stamp_ns(&msg.header.stamp),
                pose: pose2(&msg.pose.pose),
                speed: msg.twist.twist.linear.x,
            });
        })?;

    let publisher = node.create_publisher::<AckermannCommand>("/drive_cmd_raw".keep_last(10))?;
    // Debug markers only with viz: true (stack.launch.py viz:=true); off on the robot to save bandwidth.
    let viz: bool = node
        .declare_parameter("viz")
        .default(false)
        .mandatory()?
        .get();
    let viz_publisher = if viz {
        Some(node.create_publisher::<MarkerArray>("/viz/step".keep_last(10))?)
    } else {
        None
    };
    let s = Arc::clone(&state);
    let control_node = node.clone();
    // Node clock: follows /clock in the simulation, so the loop pauses with it and dt is sim time.
    let _control = node.create_timer_repeating(
        Duration::from_secs_f64(1.0 / control_rate).node_time(),
        move |time: Time| {
            control(
                &control_node,
                &s,
                &publisher,
                viz_publisher.as_ref(),
                time.nsec,
            );
        },
    )?;

    let s = Arc::clone(&state);
    let action_node = node.clone();
    let _server = node.create_action_server::<ExecuteStep, _>(
        "/execute_step",
        move |requested: RequestedGoal<ExecuteStep>| {
            execute(action_node.clone(), Arc::clone(&s), requested)
        },
    )?;

    let heartbeat_publisher = node.create_publisher::<Heartbeat>("/heartbeat")?;
    let heartbeat_node = node.clone();
    let s = Arc::clone(&state);
    // Steady clock on purpose: with use_sim_time, a node-clock timer stops without /clock.
    let _heartbeat = node.create_timer_repeating(
        Duration::from_secs_f64(heartbeat_period).steady_time(),
        move || {
            let (status, detail) = {
                let st = lock(&s);
                match (&st.active, &st.problem) {
                    (Some(_), Some(problem)) => (Heartbeat::WARN, problem.clone()),
                    (Some(_), None) => (Heartbeat::OK, "executing a step".to_owned()),
                    (None, _) => (Heartbeat::OK, "idle".to_owned()),
                }
            };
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
    use ros_env::geometry_msgs::msg::Quaternion;

    #[test]
    fn step_markers_draw_the_step_or_clear() {
        let cleared = step_markers("map", 5, None);
        assert_eq!(cleared.markers.len(), 1);
        assert_eq!(cleared.markers[0].action, Marker::DELETEALL);
        let poses: Vec<Pose2> = (0..=20)
            .map(|i| Pose2::new(0.05 * f64::from(i), 0.0, 0.0))
            .collect();
        let controller = StepController::new(&Params::default(), &poses, 0.5, 0.0, 0.0).unwrap();
        let drawn = step_markers("map", 5, Some(&controller));
        let types: Vec<i32> = drawn.markers.iter().map(|m| m.type_).collect();
        assert_eq!(
            types[1..],
            [
                Marker::LINE_STRIP,
                Marker::LINE_STRIP,
                Marker::SPHERE,
                Marker::SPHERE
            ]
        );
        assert_eq!(drawn.markers[1].header.frame_id, "map");
        // The whole path is 1 m, the step 0.5 m.
        assert!((drawn.markers[1].points.last().unwrap().x - 1.0).abs() < 1e-9);
        assert!((drawn.markers[2].points.last().unwrap().x - 0.5).abs() < 1e-9);
    }

    #[test]
    fn stamps_convert_both_ways() {
        for ns in [0, 1, 1_500_000_000, 12_345_678_901] {
            assert_eq!(stamp_ns(&to_stamp(ns)), ns);
        }
    }

    #[test]
    fn pose_yaw_from_the_quaternion() {
        let half = 0.4_f64;
        let mut pose = Pose::default();
        pose.position.x = 1.0;
        pose.orientation = Quaternion {
            x: 0.0,
            y: 0.0,
            z: half.sin(),
            w: half.cos(),
        };
        let p = pose2(&pose);
        assert!((p.x - 1.0).abs() < 1e-12 && (p.yaw - 0.8).abs() < 1e-12);
    }

    #[test]
    fn outcomes_map_to_the_error_codes() {
        assert_eq!(
            error_code(Outcome::Succeeded),
            ExecuteStep_Result::ERROR_NONE
        );
        assert_eq!(
            error_code(Outcome::TrackingLost),
            ExecuteStep_Result::ERROR_TRACKING_LOST
        );
        assert_eq!(
            error_code(Outcome::Timeout),
            ExecuteStep_Result::ERROR_TIMEOUT
        );
        assert_eq!(
            error_code(Outcome::Cancelled),
            ExecuteStep_Result::ERROR_CANCELLED
        );
    }
}
