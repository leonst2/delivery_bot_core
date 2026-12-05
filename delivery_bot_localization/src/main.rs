//! Particle-filter localization (delivery_bot_core#8).
//!
//! The rclrs node around the `delivery_bot_localization` library (`runtime::Localizer`):
//! - `mcl`: `/map`, the scan topic, TF (odom → base_link, base_link → scanner), `/initialpose` and `/grid_step/state`
//!   in; TF `map → odom`, `/pose` and `/particles` out.
//! - `ground_truth`: `/ground_truth/odom` and TF odom → base_link in; TF `map → odom` and `/pose` out. For simulation
//!   runs only.

use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use anyhow::{anyhow, Result};
use rclrs::*;
use ros_env::builtin_interfaces::msg::Time;
use ros_env::delivery_bot_interfaces::msg::{GridStepState, Heartbeat};
use ros_env::geometry_msgs::msg::{
    Pose as PoseMsg, PoseArray, PoseWithCovarianceStamped, TransformStamped,
};
use ros_env::nav_msgs::msg::{OccupancyGrid, Odometry};
use ros_env::sensor_msgs::msg::LaserScan;
use ros_env::tf2_msgs::msg::TFMessage;

use delivery_bot_geometry::{yaw_from_quaternion, Pose2};
use delivery_bot_localization::runtime::{Localizer, Mode, Output, ScanSample, Settings};
use delivery_bot_localization::{OccupancyMap, Params};

/// A problem turns the heartbeat to WARN for this long.
const WARN_HOLD: Duration = Duration::from_secs(2);
/// Updates slower than this turn the heartbeat to WARN (card: < 20 ms with the default settings).
const SLOW_UPDATE: Duration = Duration::from_millis(20);
/// Scans without a map for this long turn the heartbeat to ERROR.
const MAP_TIMEOUT: Duration = Duration::from_secs(30);
/// Variance reported for what planar localization doesn't estimate (z, roll, pitch).
const UNKNOWN_VARIANCE: f64 = 1e6;
/// Smallest standard deviations taken from /initialpose (x/y in m, yaw in rad).
const MIN_INITIAL_STD: [f64; 3] = [0.05, 0.05, 0.02];

fn stamp_ns(stamp: &Time) -> i64 {
    stamp.sec as i64 * 1_000_000_000 + stamp.nanosec as i64
}

fn to_stamp(ns: i64) -> Time {
    Time {
        sec: ns.div_euclid(1_000_000_000) as i32,
        nanosec: ns.rem_euclid(1_000_000_000) as u32,
    }
}

fn pose2(p: &PoseMsg) -> Pose2 {
    let q = &p.orientation;
    Pose2::new(
        p.position.x,
        p.position.y,
        yaw_from_quaternion(q.x, q.y, q.z, q.w),
    )
}

fn pose_msg(p: &Pose2) -> PoseMsg {
    let mut msg = PoseMsg::default();
    msg.position.x = p.x;
    msg.position.y = p.y;
    msg.orientation.z = (0.5 * p.yaw).sin();
    msg.orientation.w = (0.5 * p.yaw).cos();
    msg
}

fn occupancy_map(msg: &OccupancyGrid) -> OccupancyMap {
    OccupancyMap {
        width: msg.info.width as usize,
        height: msg.info.height as usize,
        resolution: f64::from(msg.info.resolution),
        origin: pose2(&msg.info.origin),
        data: msg.data.clone(),
    }
}

/// `/pose`: covariance row-major 6x6 over (x, y, z, roll, pitch, yaw).
fn pose_with_covariance(
    stamp: i64,
    frame: &str,
    pose: &Pose2,
    covariance: &[[f64; 3]; 3],
) -> PoseWithCovarianceStamped {
    let mut msg = PoseWithCovarianceStamped::default();
    msg.header.stamp = to_stamp(stamp);
    msg.header.frame_id = frame.to_string();
    msg.pose.pose = pose_msg(pose);
    let planar = [0, 1, 5];
    for (i, &row) in planar.iter().enumerate() {
        for (j, &col) in planar.iter().enumerate() {
            msg.pose.covariance[row * 6 + col] = covariance[i][j];
        }
    }
    for k in [2, 3, 4] {
        msg.pose.covariance[k * 6 + k] = UNKNOWN_VARIANCE;
    }
    msg
}

struct State {
    localizer: Localizer,
    scan_topic: String,
    first_scan: Option<Instant>,
    first_ground_truth: Option<Instant>,
    last_problem: Option<(Instant, String)>,
    last_slow: Option<Instant>,
    last_grid_step: Option<u8>,
}

impl State {
    fn collect_problem(&mut self) {
        for line in self.localizer.log.drain(..) {
            println!("{line}");
        }
        if let Some(problem) = self.localizer.problem.take() {
            self.last_problem = Some((Instant::now(), problem));
        }
        if self.localizer.last_update_time > SLOW_UPDATE {
            self.last_slow = Some(Instant::now());
        }
    }

    fn heartbeat(&self) -> (u8, String) {
        let loc = &self.localizer;
        if let Some((when, what)) = &self.last_problem {
            if when.elapsed() < WARN_HOLD {
                return (Heartbeat::WARN, what.clone());
            }
        }
        // Missing input is not a fault: the stack runs without the simulation in CI and before Play.
        if loc.mode() == Mode::GroundTruth {
            if self.first_ground_truth.is_none() {
                return (Heartbeat::OK, "waiting for /ground_truth/odom".into());
            }
            if !loc.has_odometry() {
                return (Heartbeat::OK, "waiting for TF odom -> base_link".into());
            }
            return (
                Heartbeat::OK,
                format!("ground truth: {} poses", loc.updates),
            );
        }
        if !loc.has_map() {
            if self
                .first_scan
                .is_some_and(|first| first.elapsed() > MAP_TIMEOUT)
            {
                return (
                    Heartbeat::ERROR,
                    format!("no /map {} s after the first scan", MAP_TIMEOUT.as_secs()),
                );
            }
            return (Heartbeat::OK, "waiting for /map".into());
        }
        if self.first_scan.is_none() {
            return (Heartbeat::OK, format!("waiting for {}", self.scan_topic));
        }
        if !loc.has_odometry() {
            return (Heartbeat::OK, "waiting for TF odom -> base_link".into());
        }
        if loc.is_relocalizing() {
            return (
                Heartbeat::WARN,
                "robot lost: searching the map (relocalizing)".into(),
            );
        }
        if self
            .last_slow
            .is_some_and(|when| when.elapsed() < WARN_HOLD)
        {
            return (
                Heartbeat::WARN,
                format!(
                    "slow update: {:.1} ms",
                    loc.last_update_time.as_secs_f64() * 1e3
                ),
            );
        }
        if loc.laser_from_parameter {
            return (
                Heartbeat::WARN,
                "scanner pose from the laser_* parameters: no TF base_link -> scan frame".into(),
            );
        }
        match &loc.last_report {
            Some(r) if !r.measured => (
                Heartbeat::OK,
                format!(
                    "{} updates; last scan had only {} valid beams: odometry only",
                    loc.updates, r.beams
                ),
            ),
            Some(r) => (
                Heartbeat::OK,
                format!(
                    "{} updates, fit {:.2}, {} particles",
                    loc.updates, r.fit, r.particles
                ),
            ),
            None => (Heartbeat::OK, "waiting for the first update".into()),
        }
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
    let n = |name: &str, default: usize| -> Result<usize> {
        let value: i64 = node
            .declare_parameter(name)
            .default(default as i64)
            .mandatory()?
            .get();
        usize::try_from(value).map_err(|_| anyhow!("{name} must be >= 0, got {value}"))
    };
    let params = Params {
        min_particles: n("min_particles", d.min_particles)?,
        max_particles: n("max_particles", d.max_particles)?,
        kld_error: f("kld_error", d.kld_error)?,
        kld_z: f("kld_z", d.kld_z)?,
        bin_size_xy: f("bin_size_xy", d.bin_size_xy)?,
        bin_size_yaw: f("bin_size_yaw", d.bin_size_yaw)?,
        alpha_rot_rot: f("alpha_rot_rot", d.alpha_rot_rot)?,
        alpha_rot_trans: f("alpha_rot_trans", d.alpha_rot_trans)?,
        alpha_trans_trans: f("alpha_trans_trans", d.alpha_trans_trans)?,
        alpha_trans_rot: f("alpha_trans_rot", d.alpha_trans_rot)?,
        beam_count: n("beam_count", d.beam_count)?,
        min_beams: n("min_beams", d.min_beams)?,
        max_range: f("max_range", d.max_range)?,
        sigma_hit: f("sigma_hit", d.sigma_hit)?,
        z_hit: f("z_hit", d.z_hit)?,
        z_rand: f("z_rand", d.z_rand)?,
        beam_gain: f("beam_gain", d.beam_gain)?,
        update_min_d: f("update_min_d", d.update_min_d)?,
        update_min_a: f("update_min_a", d.update_min_a)?,
        alpha_slow: f("alpha_slow", d.alpha_slow)?,
        alpha_fast: f("alpha_fast", d.alpha_fast)?,
        lost_ratio: f("lost_ratio", d.lost_ratio)?,
        lost_fit: f("lost_fit", d.lost_fit)?,
        lost_updates: u32::try_from(n("lost_updates", d.lost_updates as usize)?)?,
        found_fit: f("found_fit", d.found_fit)?,
        found_cluster_weight: f("found_cluster_weight", d.found_cluster_weight)?,
        reloc_local_radius: f("reloc_local_radius", d.reloc_local_radius)?,
        reloc_local_yaw: f("reloc_local_yaw", d.reloc_local_yaw)?,
        reloc_local_updates: n("reloc_local_updates", d.reloc_local_updates)?,
        reloc_updates: n("reloc_updates", d.reloc_updates)?,
        reloc_step: f("reloc_step", d.reloc_step)?,
        reloc_yaws: n("reloc_yaws", d.reloc_yaws)?,
        reloc_beams: n("reloc_beams", d.reloc_beams)?,
        reloc_sigma: f("reloc_sigma", d.reloc_sigma)?,
        reloc_keep: n("reloc_keep", d.reloc_keep)?,
        reloc_fraction: f("reloc_fraction", d.reloc_fraction)?,
        min_clearance: f("min_clearance", d.min_clearance)?,
        seed: n("seed", d.seed as usize)? as u64,
    };
    params
        .validate()
        .map_err(|err| anyhow!("invalid parameters: {err}"))?;
    Ok(params)
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("localization")?;

    let params = declare_params(&node)?;
    let string = |name: &str, default: &str| -> Result<String> {
        let value: Arc<str> = node
            .declare_parameter(name)
            .default(Arc::from(default))
            .mandatory()?
            .get();
        Ok(value.to_string())
    };
    let float = |name: &str, default: f64| -> Result<f64> {
        Ok(node
            .declare_parameter(name)
            .default(default)
            .mandatory()?
            .get())
    };
    let mode = Mode::parse(&string("mode", "")?, &node.name()).map_err(|err| anyhow!(err))?;
    let settings = Settings {
        mode,
        map_frame: string("map_frame", "map")?,
        odom_frame: string("odom_frame", "odom")?,
        base_frame: string("base_frame", "base_link")?,
        initial_pose: Pose2::new(
            float("initial_x", 0.0)?,
            float("initial_y", 0.0)?,
            float("initial_yaw", 0.0)?,
        ),
        initial_std: {
            let xy = float("initial_std_xy", 0.25)?;
            [xy, xy, float("initial_std_yaw", 0.1)?]
        },
        // The URDF's lidar_link_joint, until description_publisher (core#5) publishes /tf_static.
        laser_fallback: Pose2::new(
            float("laser_x", 0.455)?,
            float("laser_y", 0.0)?,
            float("laser_yaw", 0.0)?,
        ),
    };
    let scan_topic = string("scan_topic", "/scan/filtered")?;
    let log_updates: bool = node
        .declare_parameter("log_updates")
        .default(false)
        .mandatory()?
        .get();
    let heartbeat_period: f64 = node
        .declare_parameter("heartbeat_period")
        .default(0.25)
        .mandatory()?
        .get();
    let map_frame = settings.map_frame.clone();
    let expected_frame = settings.map_frame.clone();
    let odom_frame = settings.odom_frame.clone();

    let mut localizer = Localizer::new(params, settings);
    localizer.log_updates = log_updates;
    let state = Arc::new(Mutex::new(State {
        localizer,
        scan_topic: scan_topic.clone(),
        first_scan: None,
        first_ground_truth: None,
        last_problem: None,
        last_slow: None,
        last_grid_step: None,
    }));

    let tf_publisher = node.create_publisher::<TFMessage>("/tf".keep_last(100).reliable())?;
    let pose_publisher =
        node.create_publisher::<PoseWithCovarianceStamped>("/pose".keep_last(10).reliable())?;
    let particle_publisher = node.create_publisher::<PoseArray>("/particles".keep_last(2))?;
    let publish = move |outputs: Vec<Output>| {
        for output in outputs {
            let result = match output {
                Output::MapToOdom { stamp, pose } => {
                    let mut t = TransformStamped::default();
                    t.header.stamp = to_stamp(stamp);
                    t.header.frame_id = map_frame.clone();
                    t.child_frame_id = odom_frame.clone();
                    t.transform.translation.x = pose.x;
                    t.transform.translation.y = pose.y;
                    t.transform.rotation.z = (0.5 * pose.yaw).sin();
                    t.transform.rotation.w = (0.5 * pose.yaw).cos();
                    tf_publisher.publish(TFMessage {
                        transforms: vec![t],
                    })
                }
                Output::Pose {
                    stamp,
                    pose,
                    covariance,
                } => pose_publisher.publish(pose_with_covariance(
                    stamp,
                    &map_frame,
                    &pose,
                    &covariance,
                )),
                Output::Particles { stamp, poses } => {
                    let mut msg = PoseArray::default();
                    msg.header.stamp = to_stamp(stamp);
                    msg.header.frame_id = map_frame.clone();
                    msg.poses = poses.iter().map(pose_msg).collect();
                    particle_publisher.publish(msg)
                }
            };
            if let Err(err) = result {
                eprintln!("failed to publish: {err}");
            }
        }
    };
    let publish = Arc::new(publish);

    let tf_callback = |is_static: bool| {
        let s = Arc::clone(&state);
        let p = Arc::clone(&publish);
        move |msg: TFMessage| {
            let outputs = {
                let mut st = lock(&s);
                let mut outputs = Vec::new();
                for t in &msg.transforms {
                    let (v, q) = (&t.transform.translation, &t.transform.rotation);
                    outputs.extend(st.localizer.add_transform(
                        &t.header.frame_id,
                        &t.child_frame_id,
                        stamp_ns(&t.header.stamp),
                        Pose2::new(v.x, v.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)),
                        is_static,
                    ));
                }
                st.collect_problem();
                outputs
            };
            p(outputs);
        }
    };
    let _tf = node.create_subscription::<TFMessage, _>("/tf".keep_last(100), tf_callback(false))?;
    let _tf_static = node.create_subscription::<TFMessage, _>(
        "/tf_static".keep_last(100).reliable().transient_local(),
        tf_callback(true),
    )?;

    // Kept alive until the end of main; which ones exist depends on the mode.
    let mut subscriptions: Vec<Box<dyn std::any::Any>> = Vec::new();
    match mode {
        Mode::Mcl => {
            let s = Arc::clone(&state);
            subscriptions.push(Box::new(node.create_subscription::<OccupancyGrid, _>(
                "/map".keep_last(1).reliable().transient_local(),
                move |msg: OccupancyGrid| {
                    let mut st = lock(&s);
                    let started = Instant::now();
                    match st.localizer.set_map(&occupancy_map(&msg)) {
                        Ok(()) => println!(
                            "map {}x{} at {} m: likelihood field ready in {:.0} ms",
                            msg.info.width,
                            msg.info.height,
                            msg.info.resolution,
                            started.elapsed().as_secs_f64() * 1e3
                        ),
                        Err(err) => {
                            st.last_problem =
                                Some((Instant::now(), format!("ignored /map: {err}")));
                        }
                    }
                },
            )?));

            let s = Arc::clone(&state);
            let p = Arc::clone(&publish);
            subscriptions.push(Box::new(node.create_subscription::<LaserScan, _>(
                scan_topic.as_str().sensor_data_qos().keep_last(5),
                move |msg: LaserScan| {
                    let outputs = {
                        let mut st = lock(&s);
                        st.first_scan.get_or_insert_with(Instant::now);
                        let outputs = st.localizer.add_scan(ScanSample {
                            stamp: stamp_ns(&msg.header.stamp),
                            frame: msg.header.frame_id,
                            angle_min: f64::from(msg.angle_min),
                            angle_increment: f64::from(msg.angle_increment),
                            range_min: f64::from(msg.range_min),
                            range_max: f64::from(msg.range_max),
                            ranges: msg.ranges,
                        });
                        st.collect_problem();
                        outputs
                    };
                    p(outputs);
                },
            )?));

            let s = Arc::clone(&state);
            subscriptions.push(Box::new(node.create_subscription::<PoseWithCovarianceStamped, _>(
                "/initialpose".keep_last(1).reliable(),
                move |msg: PoseWithCovarianceStamped| {
                    let mut st = lock(&s);
                    let frame = msg.header.frame_id.trim_start_matches('/');
                    if !frame.is_empty() && frame != expected_frame {
                        st.last_problem = Some((
                            Instant::now(),
                            format!("/initialpose ignored: frame '{frame}', expected '{expected_frame}'"),
                        ));
                        return;
                    }
                    let c = &msg.pose.covariance;
                    let std = [
                        c[0].max(0.0).sqrt().max(MIN_INITIAL_STD[0]),
                        c[7].max(0.0).sqrt().max(MIN_INITIAL_STD[1]),
                        c[35].max(0.0).sqrt().max(MIN_INITIAL_STD[2]),
                    ];
                    let pose = pose2(&msg.pose.pose);
                    println!(
                        "initial pose ({:.2}, {:.2}, {:.1} deg)",
                        pose.x,
                        pose.y,
                        pose.yaw.to_degrees()
                    );
                    st.localizer.set_initial_pose(pose, std);
                },
            )?));

            let s = Arc::clone(&state);
            subscriptions.push(Box::new(node.create_subscription::<GridStepState, _>(
                "/grid_step/state".keep_last(1).reliable().transient_local(),
                move |msg: GridStepState| {
                    let mut st = lock(&s);
                    if msg.state == GridStepState::HALT
                        && st.last_grid_step != Some(GridStepState::HALT)
                    {
                        st.localizer.halt(stamp_ns(&msg.header.stamp));
                    }
                    st.last_grid_step = Some(msg.state);
                },
            )?));
        }
        Mode::GroundTruth => {
            let s = Arc::clone(&state);
            let p = Arc::clone(&publish);
            subscriptions.push(Box::new(node.create_subscription::<Odometry, _>(
                "/ground_truth/odom".keep_last(50),
                move |msg: Odometry| {
                    let outputs = {
                        let mut st = lock(&s);
                        st.first_ground_truth.get_or_insert_with(Instant::now);
                        let outputs = st
                            .localizer
                            .add_ground_truth(stamp_ns(&msg.header.stamp), pose2(&msg.pose.pose));
                        st.collect_problem();
                        outputs
                    };
                    p(outputs);
                },
            )?));
        }
    }
    println!(
        "localization: mode {}, scans from {scan_topic}",
        match mode {
            Mode::Mcl => "mcl",
            Mode::GroundTruth => "ground_truth",
        }
    );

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
