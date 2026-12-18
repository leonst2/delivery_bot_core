//! Dynamic obstacle detection and tracking with prediction (delivery_bot_core#11).
//!
//! The rclrs node around the `delivery_bot_tracker` library: it turns messages into library calls and tracks into
//! `/tracked_obstacles`. `/perception/points` drives the perception cycles. `/stereo/points` and
//! `/perception/side_points` are optional; they are buffered and processed in stamp order before the next LiDAR
//! cloud, so the order in which callbacks run never changes the result. The callbacks only store messages in an
//! inbox; a worker thread does the processing, so a slow cycle skips LiDAR clouds instead of queueing them.

use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use anyhow::{anyhow, Result};
use rclrs::*;
use ros_env::builtin_interfaces::msg::Time;
use ros_env::delivery_bot_interfaces::msg::{Heartbeat, TrackedObstacle, TrackedObstacleArray};
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::sensor_msgs::msg::PointCloud2;
use ros_env::tf2_msgs::msg::TFMessage;

use delivery_bot_tracker::cloud::{read_xyz, CloudView, Field};
use delivery_bot_tracker::static_map::StaticMap;
use delivery_bot_tracker::tf::TfBuffer;
use delivery_bot_tracker::{Params, Pipeline, Pose2, Source, TrackOutput};

/// How much TF history to keep, and how far a lookup may lie past the newest transform (localization publishes
/// map -> odom at the scan rate, so it can lag behind a cloud).
const TF_HISTORY: Duration = Duration::from_secs(2);
const TF_TOLERANCE: Duration = Duration::from_millis(200);
/// Buffered optional clouds more than this away from the LiDAR cloud's stamp are dropped.
const MAX_PENDING_AGE_NS: i64 = 1_000_000_000;
const MAX_PENDING: usize = 64;
/// A dropped message turns the heartbeat to WARN for this long.
const WARN_HOLD: Duration = Duration::from_secs(2);

fn stamp_ns(stamp: &Time) -> i64 {
    stamp.sec as i64 * 1_000_000_000 + stamp.nanosec as i64
}

fn to_stamp(ns: i64) -> Time {
    Time {
        sec: ns.div_euclid(1_000_000_000) as i32,
        nanosec: ns.rem_euclid(1_000_000_000) as u32,
    }
}

fn points_of(msg: &PointCloud2) -> Result<Vec<[f64; 3]>, String> {
    read_xyz(&CloudView {
        fields: msg
            .fields
            .iter()
            .map(|f| Field {
                name: f.name.clone(),
                offset: f.offset as usize,
                datatype: f.datatype,
            })
            .collect(),
        data: &msg.data,
        width: msg.width as usize,
        height: msg.height as usize,
        point_step: msg.point_step as usize,
        row_step: msg.row_step as usize,
        is_bigendian: msg.is_bigendian,
    })
}

fn static_map_of(msg: &OccupancyGrid, margin: f64) -> Result<StaticMap, String> {
    let origin = &msg.info.origin;
    let q = &origin.orientation;
    StaticMap::from_occupancy(
        msg.info.width as usize,
        msg.info.height as usize,
        msg.info.resolution as f64,
        Pose2::from_translation_quaternion(
            origin.position.x,
            origin.position.y,
            q.x,
            q.y,
            q.z,
            q.w,
        ),
        &msg.data,
        margin,
    )
}

fn obstacle_msg(track: &TrackOutput) -> TrackedObstacle {
    let mut msg = TrackedObstacle {
        id: track.id,
        radius: track.radius as f32,
        position_covariance: track.position_covariance.map(|c| c as f32),
        prediction_horizon: track.prediction_horizon as f32,
        age: track.age as f32,
        ..Default::default()
    };
    msg.position.x = track.position[0];
    msg.position.y = track.position[1];
    msg.velocity.x = track.velocity[0];
    msg.velocity.y = track.velocity[1];
    msg.predicted_position.x = track.predicted_position[0];
    msg.predicted_position.y = track.predicted_position[1];
    msg
}

fn insert_transforms(tf: &mut TfBuffer, msg: &TFMessage, is_static: bool) {
    for t in &msg.transforms {
        let (p, q) = (&t.transform.translation, &t.transform.rotation);
        tf.insert(
            &t.header.frame_id,
            &t.child_frame_id,
            stamp_ns(&t.header.stamp),
            Pose2::from_translation_quaternion(p.x, p.y, q.x, q.y, q.z, q.w),
            is_static,
        );
    }
}

/// A cloud as the worker gets it: its stamp, the pose of its frame in `map` at that stamp (or why there is none),
/// and the message.
struct Located {
    source: Source,
    stamp: i64,
    pose: Result<Pose2, String>,
    msg: PointCloud2,
}

/// Everything the worker takes from the inbox at once.
struct Batch {
    map: Option<OccupancyGrid>,
    optional: Vec<Located>,
    lidar: Option<Located>,
    /// LiDAR clouds replaced by a newer one before the worker got to them.
    skipped: u64,
}

/// What the callbacks hand to the worker thread. They only store messages, so a slow perception cycle never backs up
/// the executor: rclrs takes every message off its DDS queue at once and queues the callback in an unbounded task
/// queue, so the subscriptions' `keep_last` depths bound nothing and a cycle slower than the LiDAR rate would make
/// `/tracked_obstacles` fall ever further behind. Here only the newest LiDAR cloud waits; an older one that the worker
/// didn't get to is skipped (and reported), as a `keep_last(1)` queue would do.
struct Inbox {
    tf: TfBuffer,
    map: Option<OccupancyGrid>,
    optional: Vec<(Source, PointCloud2)>,
    lidar: Option<PointCloud2>,
    skipped: u64,
}

impl Inbox {
    fn new() -> Self {
        Self {
            tf: TfBuffer::new(TF_HISTORY.as_nanos() as i64, TF_TOLERANCE.as_nanos() as i64),
            map: None,
            optional: Vec::new(),
            lidar: None,
            skipped: 0,
        }
    }

    fn push_lidar(&mut self, msg: PointCloud2) {
        if self.lidar.replace(msg).is_some() {
            self.skipped += 1;
        }
    }

    fn push_optional(&mut self, source: Source, msg: PointCloud2) {
        self.optional.push((source, msg));
        if self.optional.len() > MAX_PENDING {
            let oldest = (0..self.optional.len())
                .min_by_key(|&i| {
                    (
                        stamp_ns(&self.optional[i].1.header.stamp),
                        self.optional[i].0,
                        i,
                    )
                })
                .unwrap_or(0);
            self.optional.remove(oldest);
        }
    }

    /// A new map or LiDAR cloud is waiting (optional clouds alone wait for the next LiDAR cloud).
    fn has_work(&self) -> bool {
        self.map.is_some() || self.lidar.is_some()
    }

    fn locate(&self, source: Source, msg: PointCloud2, map_frame: &str) -> Located {
        let stamp = stamp_ns(&msg.header.stamp);
        Located {
            source,
            stamp,
            pose: self.tf.lookup(map_frame, &msg.header.frame_id, stamp),
            msg,
        }
    }

    /// Takes everything waiting, with the clouds' poses looked up in the TF received so far.
    fn take(&mut self, map_frame: &str) -> Batch {
        let optional = std::mem::take(&mut self.optional)
            .into_iter()
            .map(|(source, msg)| self.locate(source, msg, map_frame))
            .collect();
        let lidar = self
            .lidar
            .take()
            .map(|msg| self.locate(Source::Lidar, msg, map_frame));
        Batch {
            map: self.map.take(),
            optional,
            lidar,
            skipped: std::mem::take(&mut self.skipped),
        }
    }
}

/// An optional-source cloud waiting for the next LiDAR cloud, already paired with its frame's pose at its stamp.
struct Pending {
    stamp: i64,
    source: Source,
    pose: Pose2,
    points: Vec<[f64; 3]>,
}

/// What the heartbeat reports, copied from the worker after each batch.
#[derive(Clone, Default)]
struct Health {
    cycles: u64,
    tracks: usize,
    has_map: bool,
    last_problem: Option<(Instant, String)>,
}

impl Health {
    fn heartbeat(&self, worker_alive: bool) -> (u8, String) {
        if !worker_alive {
            return (Heartbeat::ERROR, "the processing thread stopped".into());
        }
        if let Some((when, what)) = &self.last_problem {
            if when.elapsed() < WARN_HOLD {
                return (Heartbeat::WARN, what.clone());
            }
        }
        // No input is not a fault: the stack runs without sensors in CI and before the simulation starts.
        let detail = if self.cycles == 0 {
            "waiting for /perception/points".to_owned()
        } else if !self.has_map {
            format!(
                "{} tracks, no /map yet (nothing is filtered as static)",
                self.tracks
            )
        } else {
            format!("{} tracks", self.tracks)
        };
        (Heartbeat::OK, detail)
    }
}

/// The worker's state: the pipeline and the optional clouds waiting for their LiDAR cloud.
struct State {
    pipeline: Pipeline,
    margin: f64,
    pending: Vec<Pending>,
    health: Health,
}

impl State {
    fn new(params: Params) -> Self {
        Self {
            margin: params.static_margin,
            pipeline: Pipeline::new(params),
            pending: Vec::new(),
            health: Health::default(),
        }
    }

    fn problem(&mut self, what: String) {
        self.health.last_problem = Some((Instant::now(), what));
    }

    fn topic(source: Source) -> &'static str {
        match source {
            Source::Lidar => "/perception/points",
            Source::Stereo => "/stereo/points",
            Source::Side => "/perception/side_points",
        }
    }

    /// The cloud's pose and points, or None (and a warning) when either is missing.
    fn prepare(&mut self, cloud: &Located) -> Option<(Pose2, Vec<[f64; 3]>)> {
        let topic = Self::topic(cloud.source);
        let pose = match &cloud.pose {
            Ok(pose) => *pose,
            Err(err) => {
                self.problem(format!("dropped {topic}: {err}"));
                return None;
            }
        };
        match points_of(&cloud.msg) {
            Ok(points) => Some((pose, points)),
            Err(err) => {
                self.problem(format!("dropped {topic}: {err}"));
                None
            }
        }
    }

    fn on_map(&mut self, msg: &OccupancyGrid) {
        match static_map_of(msg, self.margin) {
            Ok(map) => self.pipeline.set_map(map),
            Err(err) => self.problem(format!("ignored /map: {err}")),
        }
        self.health.has_map = self.pipeline.has_map();
    }

    fn on_optional(&mut self, cloud: &Located) {
        let Some((pose, points)) = self.prepare(cloud) else {
            return;
        };
        self.pending.push(Pending {
            stamp: cloud.stamp,
            source: cloud.source,
            pose,
            points,
        });
        if self.pending.len() > MAX_PENDING {
            self.pending.sort_by_key(|p| (p.stamp, p.source));
            self.pending.remove(0);
        }
    }

    /// Processes the buffered optional clouds up to the LiDAR stamp, then the LiDAR cloud. Returns the stamp and
    /// the tracks to publish.
    fn on_lidar(&mut self, cloud: &Located) -> Option<(i64, Vec<TrackOutput>)> {
        let (pose, points) = self.prepare(cloud)?;
        let stamp = cloud.stamp;
        // Far in the future means from before a clock reset (/sim/reset); far in the past is useless.
        self.pending
            .retain(|p| (p.stamp - stamp).abs() <= MAX_PENDING_AGE_NS);
        self.pending.sort_by_key(|p| (p.stamp, p.source));
        let due = self.pending.partition_point(|p| p.stamp <= stamp);
        for p in self.pending.drain(..due).collect::<Vec<_>>() {
            self.pipeline.process(p.source, p.stamp, &p.pose, &p.points);
        }
        if !self.pipeline.process(Source::Lidar, stamp, &pose, &points) {
            self.problem("dropped /perception/points: older than the last update".into());
            return None;
        }
        self.health.cycles += 1;
        let outputs = self.pipeline.outputs();
        self.health.tracks = outputs.len();
        Some((stamp, outputs))
    }

    /// One worker iteration: the new map, the optional clouds, then the newest LiDAR cloud.
    fn apply(&mut self, batch: Batch) -> Option<(i64, Vec<TrackOutput>)> {
        if let Some(map) = &batch.map {
            self.on_map(map);
        }
        for cloud in &batch.optional {
            self.on_optional(cloud);
        }
        if batch.skipped > 0 {
            self.problem(format!(
                "skipped {} /perception/points: processing is slower than the LiDAR",
                batch.skipped
            ));
        }
        batch.lidar.as_ref().and_then(|cloud| self.on_lidar(cloud))
    }
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// The worker thread: waits for a LiDAR cloud or a map, takes everything waiting, processes it outside the lock.
fn work(
    inbox: &(Mutex<Inbox>, Condvar),
    health: &Mutex<Health>,
    mut state: State,
    map_frame: &str,
    mut publish: impl FnMut(i64, Vec<TrackOutput>),
) {
    loop {
        let batch = {
            let mut guard = inbox
                .1
                .wait_while(lock(&inbox.0), |inbox| !inbox.has_work())
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            guard.take(map_frame)
        };
        if let Some((stamp, tracks)) = state.apply(batch) {
            publish(stamp, tracks);
        }
        *lock(health) = state.health.clone();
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
    let u = |name: &str, default: u32| -> Result<u32> {
        let value: i64 = node
            .declare_parameter(name)
            .default(default as i64)
            .mandatory()?
            .get();
        u32::try_from(value)
            .map_err(|_| anyhow!("parameter {name} must be a non-negative integer, got {value}"))
    };
    let params = Params {
        prediction_horizon: f("prediction_horizon", d.prediction_horizon)?,
        max_range: f("max_range", d.max_range)?,
        cluster_tolerance: f("cluster_tolerance", d.cluster_tolerance)?,
        cluster_tolerance_per_meter: f(
            "cluster_tolerance_per_meter",
            d.cluster_tolerance_per_meter,
        )?,
        min_cluster_points: u("min_cluster_points", d.min_cluster_points as u32)? as usize,
        max_cluster_extent: f("max_cluster_extent", d.max_cluster_extent)?,
        static_margin: f("static_margin", d.static_margin)?,
        surface_offset: f("surface_offset", d.surface_offset)?,
        object_length: f("object_length", d.object_length)?,
        object_width: f("object_width", d.object_width)?,
        heading_min_speed: f("heading_min_speed", d.heading_min_speed)?,
        heading_max_velocity_std: f("heading_max_velocity_std", d.heading_max_velocity_std)?,
        default_radius: f("default_radius", d.default_radius)?,
        accel_noise_smooth: f("accel_noise_smooth", d.accel_noise_smooth)?,
        accel_noise_turning: f("accel_noise_turning", d.accel_noise_turning)?,
        model_switch_probability: f("model_switch_probability", d.model_switch_probability)?,
        measurement_noise: f("measurement_noise", d.measurement_noise)?,
        point_measurement_noise: f("point_measurement_noise", d.point_measurement_noise)?,
        initial_speed_std: f("initial_speed_std", d.initial_speed_std)?,
        gate_chi2: f("gate_chi2", d.gate_chi2)?,
        min_gate_distance: f("min_gate_distance", d.min_gate_distance)?,
        max_gate_distance: f("max_gate_distance", d.max_gate_distance)?,
        birth_suppression: f("birth_suppression", d.birth_suppression)?,
        confirm_hits: u("confirm_hits", d.confirm_hits)?,
        confirm_window: u("confirm_window", d.confirm_window)?,
        max_misses: u("max_misses", d.max_misses)?,
        max_position_std: f("max_position_std", d.max_position_std)?,
        min_reported_speed: f("min_reported_speed", d.min_reported_speed)?,
        min_displacement: f("min_displacement", d.min_displacement)?,
        min_z: f("min_z", d.min_z)?,
        max_z: f("max_z", d.max_z)?,
    };
    params
        .validate()
        .map_err(|err| anyhow!("invalid parameters: {err}"))?;
    Ok(params)
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("tracker")?;

    let params = declare_params(&node)?;
    let heartbeat_period: f64 = node
        .declare_parameter("heartbeat_period")
        .default(0.25)
        .mandatory()?
        .get();
    let map_frame: Arc<str> = node
        .declare_parameter("map_frame")
        .default(Arc::from("map"))
        .mandatory()?
        .get();
    let inbox = Arc::new((Mutex::new(Inbox::new()), Condvar::new()));
    let health = Arc::new(Mutex::new(Health::default()));

    let publisher = node
        .create_publisher::<TrackedObstacleArray>("/tracked_obstacles".keep_last(10).reliable())?;

    let i = Arc::clone(&inbox);
    let _map = node.create_subscription::<OccupancyGrid, _>(
        "/map".keep_last(1).reliable().transient_local(),
        move |msg: OccupancyGrid| {
            lock(&i.0).map = Some(msg);
            i.1.notify_one();
        },
    )?;

    let i = Arc::clone(&inbox);
    let _tf = node
        .create_subscription::<TFMessage, _>("/tf".keep_last(100), move |msg: TFMessage| {
            insert_transforms(&mut lock(&i.0).tf, &msg, false)
        })?;
    let i = Arc::clone(&inbox);
    let _tf_static = node.create_subscription::<TFMessage, _>(
        "/tf_static".keep_last(100).reliable().transient_local(),
        move |msg: TFMessage| insert_transforms(&mut lock(&i.0).tf, &msg, true),
    )?;

    let i = Arc::clone(&inbox);
    let _stereo = node.create_subscription::<PointCloud2, _>(
        "/stereo/points".sensor_data_qos().keep_last(5),
        move |msg: PointCloud2| lock(&i.0).push_optional(Source::Stereo, msg),
    )?;
    let i = Arc::clone(&inbox);
    let _side = node.create_subscription::<PointCloud2, _>(
        "/perception/side_points".sensor_data_qos().keep_last(5),
        move |msg: PointCloud2| lock(&i.0).push_optional(Source::Side, msg),
    )?;
    let i = Arc::clone(&inbox);
    let _lidar = node.create_subscription::<PointCloud2, _>(
        "/perception/points".sensor_data_qos().keep_last(5),
        move |msg: PointCloud2| {
            lock(&i.0).push_lidar(msg);
            i.1.notify_one();
        },
    )?;

    let worker = {
        let (inbox, health) = (Arc::clone(&inbox), Arc::clone(&health));
        let frame_id = map_frame.to_string();
        std::thread::Builder::new()
            .name("tracker_worker".into())
            .spawn(move || {
                let publish = |stamp: i64, tracks: Vec<TrackOutput>| {
                    let mut out = TrackedObstacleArray {
                        obstacles: tracks.iter().map(obstacle_msg).collect(),
                        ..Default::default()
                    };
                    out.header.stamp = to_stamp(stamp);
                    out.header.frame_id = frame_id.clone();
                    if let Err(err) = publisher.publish(&out) {
                        eprintln!("failed to publish /tracked_obstacles: {err}");
                    }
                };
                work(&inbox, &health, State::new(params), &frame_id, publish);
            })?
    };

    let heartbeat_publisher = node.create_publisher::<Heartbeat>("/heartbeat")?;
    let heartbeat_node = node.clone();
    let h = Arc::clone(&health);
    // Steady clock on purpose: with use_sim_time, a node-clock timer stops without /clock.
    let _timer = node.create_timer_repeating(
        Duration::from_secs_f64(heartbeat_period).steady_time(),
        move || {
            let (status, detail) = lock(&h).heartbeat(!worker.is_finished());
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
    use ros_env::sensor_msgs::msg::PointField;

    fn cloud(frame: &str, stamp: i64, points: &[[f32; 3]]) -> PointCloud2 {
        let mut msg = PointCloud2 {
            height: 1,
            width: points.len() as u32,
            fields: ["x", "y", "z"]
                .iter()
                .enumerate()
                .map(|(i, name)| PointField {
                    name: (*name).into(),
                    offset: 4 * i as u32,
                    datatype: 7,
                    count: 1,
                })
                .collect(),
            is_bigendian: false,
            point_step: 12,
            row_step: 12 * points.len() as u32,
            data: points
                .iter()
                .flatten()
                .flat_map(|v| v.to_le_bytes())
                .collect(),
            is_dense: true,
            ..Default::default()
        };
        msg.header.frame_id = frame.into();
        msg.header.stamp = to_stamp(stamp);
        msg
    }

    /// The node without ROS: callbacks fill `inbox`, `run` is one worker iteration.
    struct Node {
        inbox: Inbox,
        state: State,
    }

    impl Node {
        fn new() -> Self {
            Self {
                inbox: Inbox::new(),
                state: State::new(Params::default()),
            }
        }

        fn run(&mut self) -> Option<(i64, Vec<TrackOutput>)> {
            let batch = self.inbox.take("map");
            self.state.apply(batch)
        }

        fn lidar(&mut self, msg: PointCloud2) -> Option<(i64, Vec<TrackOutput>)> {
            self.inbox.push_lidar(msg);
            self.run()
        }

        fn heartbeat(&self) -> u8 {
            self.state.health.heartbeat(true).0
        }
    }

    #[test]
    fn stamps_round_trip() {
        for ns in [0, 1, 999_999_999, 1_000_000_000, 12_345_678_901] {
            assert_eq!(stamp_ns(&to_stamp(ns)), ns);
        }
    }

    #[test]
    fn a_moving_cluster_becomes_a_track_in_map() {
        let mut s = Node::new();
        assert_eq!(s.heartbeat(), Heartbeat::OK);
        // Without TF the cloud is dropped and the heartbeat warns.
        assert!(s.lidar(cloud("base_link", 0, &[[3.0, 0.0, 0.3]])).is_none());
        assert_eq!(s.heartbeat(), Heartbeat::WARN);
        s.state.health.last_problem = None;
        let mut last = None;
        for k in 0..10i64 {
            let stamp = 1_000_000_000 + k * 100_000_000;
            // Robot at map (10, 0) facing map +y, through map -> odom -> base_link.
            s.inbox
                .tf
                .insert("map", "odom", stamp, Pose2::new(10.0, 0.0, 0.0), false);
            let facing_y = Pose2::new(0.0, 0.0, std::f64::consts::FRAC_PI_2);
            s.inbox
                .tf
                .insert("odom", "base_link", stamp, facing_y, false);
            // The long side of a cyclist 4 m ahead, riding to the robot's right (base_link -y = map +x) at 3 m/s.
            let y = -(k as f32) * 0.3;
            let points: Vec<[f32; 3]> = (0..7)
                .map(|i| [4.0, y - 0.9 + 0.3 * i as f32, 0.3])
                .collect();
            last = s.lidar(cloud("base_link", stamp, &points));
        }
        let (stamp, tracks) = last.unwrap();
        assert_eq!(stamp, 1_900_000_000);
        assert_eq!(tracks.len(), 1);
        let msg = obstacle_msg(&tracks[0]);
        // Its centre lies half the cyclist width behind the visible side: map y = 4.3.
        assert!((msg.position.y - 4.3).abs() < 0.2, "{:?}", msg.position);
        assert!(
            (msg.velocity.x - 3.0).abs() < 0.5 && msg.velocity.y.abs() < 0.5,
            "{:?}",
            msg.velocity
        );
        assert_eq!(s.heartbeat(), Heartbeat::OK);
    }

    #[test]
    fn optional_clouds_wait_for_the_lidar_cloud() {
        let mut s = Node::new();
        for k in 0..30i64 {
            s.inbox
                .tf
                .insert("map", "base_link", k * 50_000_000, Pose2::IDENTITY, false);
        }
        for stamp in [300_000_000, 200_000_000, 900_000_000] {
            s.inbox
                .push_optional(Source::Side, cloud("base_link", stamp, &[[5.0, 1.0, 0.0]]));
        }
        // Optional clouds alone don't wake the worker.
        assert!(!s.inbox.has_work());
        s.lidar(cloud("base_link", 400_000_000, &[])).unwrap();
        assert_eq!(s.state.pending.len(), 1);
        assert_eq!(s.state.pending[0].stamp, 900_000_000);
    }

    #[test]
    fn a_slow_worker_skips_to_the_newest_lidar_cloud() {
        let mut s = Node::new();
        for k in 0..30i64 {
            s.inbox
                .tf
                .insert("map", "base_link", k * 50_000_000, Pose2::IDENTITY, false);
        }
        // Three LiDAR clouds and a stereo cloud arrive while the worker is busy.
        for stamp in [100_000_000, 200_000_000, 300_000_000] {
            s.inbox.push_lidar(cloud("base_link", stamp, &[]));
        }
        s.inbox
            .push_optional(Source::Stereo, cloud("base_link", 150_000_000, &[]));
        assert!(s.inbox.has_work());
        // Only the newest one is processed, after the stereo cloud, and the skip is reported.
        let (stamp, _) = s.run().unwrap();
        assert_eq!(stamp, 300_000_000);
        assert_eq!(s.state.health.cycles, 1);
        assert_eq!(s.state.pipeline.last_stamp(), Some(300_000_000));
        assert_eq!(s.heartbeat(), Heartbeat::WARN);
        assert!(s
            .state
            .health
            .heartbeat(true)
            .1
            .starts_with("skipped 2 /perception/points"));
        assert!(!s.inbox.has_work());
        // The next cloud is processed normally.
        assert_eq!(
            s.lidar(cloud("base_link", 400_000_000, &[])).unwrap().0,
            400_000_000
        );
        assert_eq!(s.state.health.cycles, 2);
    }

    #[test]
    fn the_inbox_keeps_the_newest_optional_clouds() {
        let mut inbox = Inbox::new();
        for k in (0..MAX_PENDING as i64 + 3).rev() {
            inbox.push_optional(Source::Side, cloud("base_link", k * 10_000_000, &[]));
        }
        assert_eq!(inbox.optional.len(), MAX_PENDING);
        let oldest = inbox
            .optional
            .iter()
            .map(|(_, msg)| stamp_ns(&msg.header.stamp))
            .min();
        assert_eq!(oldest, Some(30_000_000));
    }

    #[test]
    fn a_new_map_wakes_the_worker() {
        let mut s = Node::new();
        let mut msg = OccupancyGrid::default();
        msg.info.width = 1;
        msg.info.height = 1;
        msg.info.resolution = 0.05;
        msg.info.origin.orientation.w = 1.0;
        msg.data = vec![100];
        s.inbox.map = Some(msg);
        assert!(s.inbox.has_work());
        assert!(s.run().is_none());
        assert!(s.state.pipeline.has_map() && s.state.health.has_map);
        assert!(s.inbox.map.is_none());
    }

    #[test]
    fn a_stopped_worker_is_an_error() {
        assert_eq!(Health::default().heartbeat(false).0, Heartbeat::ERROR);
    }

    #[test]
    fn the_map_message_is_converted_with_its_origin() {
        let mut msg = OccupancyGrid::default();
        msg.info.width = 2;
        msg.info.height = 1;
        msg.info.resolution = 0.5;
        msg.info.origin.position.x = -1.0;
        msg.info.origin.orientation.w = 1.0;
        msg.data = vec![0, 100];
        let map = static_map_of(&msg, 0.0).unwrap();
        // Cells span map x in [-1, -0.5) (free) and [-0.5, 0) (occupied).
        assert!(map.is_static([-0.3, 0.2]));
        assert!(!map.is_static([-0.8, 0.2]));
        assert!(!map.is_static([0.2, 0.2]));
    }
}
