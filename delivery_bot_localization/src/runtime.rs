//! The node's logic without ROS types: input handling, timing and outputs of both modes.
//!
//! - `mcl`: scans wait until odometry (TF odom → base_link) has reached their stamp, then the gate decides whether the
//!   filter predicts and updates. Each update outputs `/pose` and `/particles`; `map → odom` is output at every new
//!   odometry stamp with the latest correction, so lookups never go stale while the filter waits for motion.
//! - `ground_truth`: map → odom = /ground_truth/odom · (odom → base_link at the same stamp)⁻¹, for simulation runs.
//!
//! Odometry stamps jumping back by more than a second (/sim/reset, a restarted simulation) reset the gate and the
//! queues; the particles stay, so a teleport shows up as a kidnapping and the filter relocalizes.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use delivery_bot_geometry::{Pose2, TfBuffer};

use crate::field::{LikelihoodField, OccupancyMap};
use crate::filter::{Mcl, UpdateReport};
use crate::gate::UpdateGate;
use crate::map_to_odom;
use crate::params::Params;
use crate::sensor::{scan_points, Scan};

/// A jump back of the odometry stamps by more than this is a clock reset.
const RESET_JUMP_NS: i64 = 1_000_000_000;
/// TF history kept for the lookups at scan stamps.
const TF_HISTORY_NS: i64 = 5_000_000_000;
/// How far a lookup may lie outside the stored odometry and still use the nearest sample.
const TF_TOLERANCE_NS: i64 = 100_000_000;
/// Scans (or ground-truth samples) waiting for odometry at most; older ones are dropped.
const MAX_QUEUE: usize = 20;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Mcl,
    GroundTruth,
}

impl Mode {
    /// `mcl` or `ground_truth`; empty picks the mode from the node name (the stack starts the executable as
    /// `localization` or `ground_truth_localization`).
    pub fn parse(value: &str, node_name: &str) -> Result<Self, String> {
        match value {
            "mcl" => Ok(Self::Mcl),
            "ground_truth" => Ok(Self::GroundTruth),
            "" if node_name.starts_with("ground_truth") => Ok(Self::GroundTruth),
            "" => Ok(Self::Mcl),
            other => Err(format!("mode must be mcl or ground_truth, got '{other}'")),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Settings {
    pub mode: Mode,
    pub map_frame: String,
    pub odom_frame: String,
    pub base_frame: String,
    /// Where the filter starts before any /initialpose, and the standard deviations (x, y, yaw) around it.
    pub initial_pose: Pose2,
    pub initial_std: [f64; 3],
}

/// A LaserScan with owned ranges.
#[derive(Clone, Debug, PartialEq)]
pub struct ScanSample {
    pub stamp: i64,
    pub frame: String,
    pub angle_min: f64,
    pub angle_increment: f64,
    pub range_min: f64,
    pub range_max: f64,
    pub ranges: Vec<f32>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Output {
    MapToOdom {
        stamp: i64,
        pose: Pose2,
    },
    Pose {
        stamp: i64,
        pose: Pose2,
        /// (x, y, yaw)
        covariance: [[f64; 3]; 3],
    },
    Particles {
        stamp: i64,
        poses: Vec<Pose2>,
    },
}

pub struct Localizer {
    params: Params,
    settings: Settings,
    tf: TfBuffer,
    mcl: Option<Mcl>,
    initial: (Pose2, [f64; 3]),
    gate: UpdateGate,
    scans: VecDeque<ScanSample>,
    ground_truth: VecDeque<(i64, Pose2)>,
    correction: Option<Pose2>,
    newest_odom: Option<i64>,

    /// Filter updates (mcl) or ground-truth samples used (ground_truth).
    pub updates: u64,
    pub last_report: Option<UpdateReport>,
    pub last_update_time: Duration,
    /// Clock resets seen.
    pub resets: u64,
    /// The latest problem, for the heartbeat (the node takes it).
    pub problem: Option<String>,
    /// Log lines for the node (relocalization started or ended; with `log_updates`, every update).
    pub log: Vec<String>,
    /// Log every update, not only relocalization changes.
    pub log_updates: bool,
}

/// Standard deviations (x, y, yaw) reported on /pose in ground-truth mode.
const GT_POSE_STD: [f64; 3] = [0.001, 0.001, 0.001];

impl Localizer {
    #[must_use]
    pub fn new(params: Params, settings: Settings) -> Self {
        let gate = UpdateGate::new(params.update_min_d, params.update_min_a);
        let initial = (settings.initial_pose, settings.initial_std);
        Self {
            params,
            settings,
            tf: TfBuffer::new(TF_HISTORY_NS, TF_TOLERANCE_NS),
            mcl: None,
            initial,
            gate,
            scans: VecDeque::new(),
            ground_truth: VecDeque::new(),
            correction: None,
            newest_odom: None,
            updates: 0,
            last_report: None,
            last_update_time: Duration::ZERO,
            resets: 0,
            problem: None,
            log: Vec::new(),
            log_updates: false,
        }
    }

    #[must_use]
    pub fn mode(&self) -> Mode {
        self.settings.mode
    }

    #[must_use]
    pub fn has_map(&self) -> bool {
        self.mcl.is_some()
    }

    #[must_use]
    pub fn has_odometry(&self) -> bool {
        self.newest_odom.is_some()
    }

    #[must_use]
    pub fn is_relocalizing(&self) -> bool {
        self.mcl.as_ref().is_some_and(Mcl::is_relocalizing)
    }

    /// A new static map: rebuilds the likelihood field. A running filter keeps its particles (a chunked map's window
    /// moving with the robot, delivery_bot_core#73, or a reloaded map of the same place); without particles it starts
    /// at the initial pose.
    pub fn set_map(&mut self, map: &OccupancyMap) -> Result<(), String> {
        let field = LikelihoodField::new(map, &self.params)?;
        match self.mcl.as_mut() {
            Some(mcl) if !mcl.particles().is_empty() => mcl.set_field(field),
            _ => {
                let (pose, std) = self.initial;
                let mut mcl = Mcl::new(self.params.clone(), field);
                mcl.init_gaussian(&pose, std);
                self.mcl = Some(mcl);
            }
        }
        Ok(())
    }

    /// /initialpose: restart the filter around `pose`.
    pub fn set_initial_pose(&mut self, pose: Pose2, std: [f64; 3]) {
        self.initial = (pose, std);
        if let Some(mcl) = self.mcl.as_mut() {
            mcl.init_gaussian(&pose, std);
        }
    }

    /// The grid-step loop entered HALT: one update with the next scan.
    pub fn halt(&mut self, stamp: i64) {
        let stamp = if stamp > 0 {
            stamp
        } else {
            self.newest_odom.unwrap_or(0)
        };
        self.gate.request_halt(stamp);
    }

    /// One transform from /tf or /tf_static.
    pub fn add_transform(
        &mut self,
        parent: &str,
        child: &str,
        stamp: i64,
        pose: Pose2,
        is_static: bool,
    ) -> Vec<Output> {
        let (parent, child) = (
            parent.trim_start_matches('/'),
            child.trim_start_matches('/'),
        );
        // Our own map → odom (and anything else into odom) isn't needed for the lookups.
        if child == self.settings.odom_frame {
            return Vec::new();
        }
        self.tf.insert(parent, child, stamp, pose, is_static);
        if is_static || parent != self.settings.odom_frame || child != self.settings.base_frame {
            return Vec::new();
        }
        if self
            .newest_odom
            .is_some_and(|newest| stamp < newest - RESET_JUMP_NS)
        {
            self.reset();
        }
        if self.newest_odom.is_some_and(|newest| stamp <= newest) {
            return Vec::new();
        }
        self.newest_odom = Some(stamp);

        let mut out = self.process();
        if self.settings.mode == Mode::Mcl {
            if let Some(pose) = self.correction {
                out.push(Output::MapToOdom { stamp, pose });
            }
        }
        out
    }

    pub fn add_scan(&mut self, scan: ScanSample) -> Vec<Output> {
        if self.settings.mode != Mode::Mcl {
            return Vec::new();
        }
        if self.scans.len() >= MAX_QUEUE {
            self.scans.pop_front();
            self.problem = Some(format!(
                "scans wait for TF {} -> {}: dropped the oldest",
                self.settings.odom_frame, self.settings.base_frame
            ));
        }
        self.scans.push_back(scan);
        let mut out = self.process();
        if out.iter().any(|o| matches!(o, Output::Pose { .. })) {
            if let (Some(stamp), Some(pose)) = (self.newest_odom, self.correction) {
                out.push(Output::MapToOdom { stamp, pose });
            }
        }
        out
    }

    /// /ground_truth/odom (map → base_link), used in ground-truth mode only.
    pub fn add_ground_truth(&mut self, stamp: i64, pose: Pose2) -> Vec<Output> {
        if self.settings.mode != Mode::GroundTruth {
            return Vec::new();
        }
        if self.ground_truth.len() >= MAX_QUEUE {
            self.ground_truth.pop_front();
            self.problem = Some(format!(
                "ground truth waits for TF {} -> {}: dropped the oldest",
                self.settings.odom_frame, self.settings.base_frame
            ));
        }
        self.ground_truth.push_back((stamp, pose));
        self.process()
    }

    fn reset(&mut self) {
        self.gate.reset();
        self.scans.clear();
        self.ground_truth.clear();
        self.newest_odom = None;
        self.resets += 1;
        self.problem = Some("clock jumped back: odometry restarted, relocalizing if needed".into());
    }

    fn odometry_at(&mut self, stamp: i64) -> Option<Pose2> {
        match self
            .tf
            .lookup(&self.settings.odom_frame, &self.settings.base_frame, stamp)
        {
            Ok(pose) => Some(pose),
            Err(err) => {
                self.problem = Some(err);
                None
            }
        }
    }

    /// Handles every queued input that odometry has reached.
    fn process(&mut self) -> Vec<Output> {
        let mut out = Vec::new();
        let Some(newest) = self.newest_odom else {
            return out;
        };
        while self.ground_truth.front().is_some_and(|&(t, _)| t <= newest) {
            let Some((stamp, gt)) = self.ground_truth.pop_front() else {
                break;
            };
            let Some(odom) = self.odometry_at(stamp) else {
                continue;
            };
            let pose = map_to_odom(&gt, &odom);
            self.correction = Some(pose);
            self.updates += 1;
            out.push(Output::MapToOdom { stamp, pose });
            let mut covariance = [[0.0; 3]; 3];
            for (i, row) in covariance.iter_mut().enumerate() {
                row[i] = GT_POSE_STD[i] * GT_POSE_STD[i];
            }
            out.push(Output::Pose {
                stamp,
                pose: gt,
                covariance,
            });
        }
        while self.scans.front().is_some_and(|s| s.stamp <= newest) {
            let Some(scan) = self.scans.pop_front() else {
                break;
            };
            if let Some(output) = self.update(&scan) {
                out.extend(output);
            }
        }
        out
    }

    fn update(&mut self, scan: &ScanSample) -> Option<Vec<Output>> {
        let odom = self.odometry_at(scan.stamp)?;
        // While relocalizing or after a poor fit, every scan updates, also at standstill: the filter needs the
        // information more than it needs fresh motion.
        let relocalizing = self.mcl.as_ref()?.is_relocalizing();
        let poor = self
            .last_report
            .is_some_and(|r| r.fit < self.params.lost_fit);
        if !relocalizing && !poor && !self.gate.due(&odom, scan.stamp) {
            return None;
        }
        // The scanner's mount comes from /tf_static (description_publisher), never from a hard-coded offset.
        let laser = match self
            .tf
            .lookup(&self.settings.base_frame, &scan.frame, scan.stamp)
        {
            Ok(pose) => pose,
            Err(err) => {
                self.problem = Some(format!("scan skipped: {err}"));
                return None;
            }
        };
        let points = scan_points(
            &Scan {
                angle_min: scan.angle_min,
                angle_increment: scan.angle_increment,
                range_min: scan.range_min,
                range_max: scan.range_max,
                ranges: &scan.ranges,
            },
            &laser,
            self.params.beam_count,
            self.params.max_range,
        );
        if points.is_empty() {
            self.problem = Some("scan without valid beams".into());
            return None;
        }
        let mcl = self.mcl.as_mut()?;
        let start = Instant::now();
        if let Some(last) = self.gate.last() {
            mcl.predict(&last, &odom);
        }
        let report = mcl.update(&points);
        let estimate = mcl.estimate();
        self.last_update_time = start.elapsed();
        self.gate.done(odom, scan.stamp);
        self.correction = Some(map_to_odom(&estimate.pose, &odom));
        let was_relocalizing = self.last_report.is_some_and(|r| r.relocalizing);
        if report.relocalizing != was_relocalizing || self.log_updates {
            let what = match (was_relocalizing, report.relocalizing) {
                (false, true) => "lost: relocalizing",
                (true, false) => "relocalized",
                _ => "update",
            };
            self.log.push(format!(
                "{what} at stamp {:.3}: estimate ({:.2}, {:.2}, {:.1} deg), fit {:.3}, {} beams, {} particles",
                scan.stamp as f64 * 1e-9,
                estimate.pose.x,
                estimate.pose.y,
                estimate.pose.yaw.to_degrees(),
                report.fit,
                report.beams,
                report.particles
            ));
        }
        self.last_report = Some(report);
        self.updates += 1;
        Some(vec![
            Output::Pose {
                stamp: scan.stamp,
                pose: estimate.pose,
                covariance: estimate.covariance,
            },
            Output::Particles {
                stamp: scan.stamp,
                poses: mcl.particles().iter().map(|p| p.pose).collect(),
            },
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synth::{raycast, yard, LASER, RANGE_MAX, RANGE_MIN};

    const S: i64 = 1_000_000_000;
    const MS: i64 = 1_000_000;

    fn settings(mode: Mode) -> Settings {
        Settings {
            mode,
            map_frame: "map".into(),
            odom_frame: "odom".into(),
            base_frame: "base_link".into(),
            initial_pose: Pose2::new(2.0, 2.0, 0.3),
            initial_std: [0.1, 0.1, 0.05],
        }
    }

    /// A localizer that has the URDF's lidar mount from /tf_static.
    fn localizer(mode: Mode) -> Localizer {
        let mut loc = Localizer::new(Params::default(), settings(mode));
        loc.add_transform("base_link", "lidar_link", 0, LASER, true);
        loc
    }

    fn scan_at(truth: &Pose2, stamp: i64) -> ScanSample {
        ScanSample {
            stamp,
            frame: "lidar_link".into(),
            angle_min: -std::f64::consts::PI,
            angle_increment: 1f64.to_radians(),
            range_min: RANGE_MIN,
            range_max: RANGE_MAX,
            ranges: raycast(&yard(), &(*truth * LASER)),
        }
    }

    #[test]
    fn mode_from_the_node_name() {
        assert_eq!(Mode::parse("", "localization"), Ok(Mode::Mcl));
        assert_eq!(
            Mode::parse("", "ground_truth_localization"),
            Ok(Mode::GroundTruth)
        );
        assert_eq!(
            Mode::parse("mcl", "ground_truth_localization"),
            Ok(Mode::Mcl)
        );
        assert!(Mode::parse("amcl", "localization").is_err());
    }

    #[test]
    fn scans_wait_for_odometry() {
        let mut loc = localizer(Mode::Mcl);
        let truth = Pose2::new(2.0, 2.0, 0.3);
        // No map and no odometry yet: nothing happens.
        assert!(loc.add_scan(scan_at(&truth, S)).is_empty());
        loc.set_map(&yard()).unwrap();
        let odom = Pose2::default();
        assert!(loc
            .add_transform("odom", "base_link", S - 20 * MS, odom, false)
            .is_empty());
        // The scan at 1 s waits for odometry at 1 s or later.
        assert!(loc.add_scan(scan_at(&truth, S)).is_empty());
        let out = loc.add_transform("odom", "base_link", S + 20 * MS, odom, false);
        let pose = out.iter().find_map(|o| match o {
            Output::Pose { stamp, pose, .. } => Some((*stamp, *pose)),
            _ => None,
        });
        let (stamp, pose) = pose.expect("an update");
        assert_eq!(stamp, S);
        assert!(pose.distance(&truth) < 0.15, "{pose:?}");
        assert!(out.iter().any(|o| matches!(o, Output::Particles { .. })));
        // map → odom follows at the newest odometry stamp, and again at every later one.
        assert!(out
            .iter()
            .any(|o| matches!(o, Output::MapToOdom { stamp, .. } if *stamp == S + 20 * MS)));
        let out = loc.add_transform("odom", "base_link", S + 40 * MS, odom, false);
        assert_eq!(out.len(), 1);
        assert!(matches!(out[0], Output::MapToOdom { stamp, .. } if stamp == S + 40 * MS));
        assert_eq!(loc.updates, 1);
    }

    #[test]
    fn a_new_map_keeps_the_particles() {
        // delivery_bot_core#73: a chunked map's window moving with the robot must not scatter the filter.
        let mut loc = localizer(Mode::Mcl);
        loc.set_map(&yard()).unwrap();
        let particles = |loc: &Localizer| loc.mcl.as_ref().expect("a filter").particles().to_vec();
        let before = particles(&loc);
        assert!(!before.is_empty());
        let mut moved = yard();
        moved.origin = Pose2::new(
            moved.origin.x - 20.0 * moved.resolution,
            moved.origin.y,
            0.0,
        );
        moved.width += 20;
        moved.data = (0..moved.height)
            .flat_map(|y| {
                let row = &yard().data[y * (moved.width - 20)..(y + 1) * (moved.width - 20)];
                std::iter::repeat_n(0, 20)
                    .chain(row.iter().copied())
                    .collect::<Vec<i8>>()
            })
            .collect();
        loc.set_map(&moved).unwrap();
        assert_eq!(particles(&loc), before);
    }

    #[test]
    fn scans_need_the_lidar_mount_from_tf() {
        // No hard-coded scanner offset: without base_link -> lidar_link the scan is skipped and reported.
        let mut loc = Localizer::new(Params::default(), settings(Mode::Mcl));
        loc.set_map(&yard()).unwrap();
        let truth = Pose2::new(2.0, 2.0, 0.3);
        loc.add_transform("odom", "base_link", S, Pose2::default(), false);
        assert!(loc.add_scan(scan_at(&truth, S)).is_empty());
        assert_eq!(loc.updates, 0);
        let problem = loc.problem.take().expect("a problem");
        assert!(problem.contains("scan skipped"), "{problem}");
        // Once /tf_static has the mount, the next scan updates with it.
        loc.add_transform("base_link", "lidar_link", 0, LASER, true);
        loc.add_transform("odom", "base_link", 2 * S, Pose2::default(), false);
        let out = loc.add_scan(scan_at(&truth, 2 * S));
        let pose = out.iter().find_map(|o| match o {
            Output::Pose { pose, .. } => Some(*pose),
            _ => None,
        });
        let pose = pose.expect("an update");
        assert!(pose.distance(&truth) < 0.15, "{pose:?}");
        assert_eq!(loc.updates, 1);
    }

    #[test]
    fn gate_skips_scans_without_motion_until_halt() {
        let mut loc = localizer(Mode::Mcl);
        loc.set_map(&yard()).unwrap();
        let truth = Pose2::new(2.0, 2.0, 0.3);
        let odom = Pose2::default();
        loc.add_transform("odom", "base_link", 10 * S, odom, false);
        loc.add_scan(scan_at(&truth, 10 * S));
        assert_eq!(loc.updates, 1);
        loc.add_transform("odom", "base_link", 11 * S, odom, false);
        loc.add_scan(scan_at(&truth, 11 * S));
        assert_eq!(loc.updates, 1, "no motion, no update");
        loc.halt(11 * S + 500 * MS);
        loc.add_transform("odom", "base_link", 12 * S, odom, false);
        loc.add_scan(scan_at(&truth, 12 * S));
        assert_eq!(loc.updates, 2, "one update for the HALT");
        loc.add_transform("odom", "base_link", 13 * S, odom, false);
        loc.add_scan(scan_at(&truth, 13 * S));
        assert_eq!(loc.updates, 2);
    }

    #[test]
    fn poor_fit_keeps_updating_at_standstill() {
        let mut loc = localizer(Mode::Mcl);
        loc.set_map(&yard()).unwrap();
        loc.set_initial_pose(Pose2::new(15.0, 15.0, 2.0), [0.1, 0.1, 0.05]);
        let truth = Pose2::new(2.0, 2.0, 0.3);
        let odom = Pose2::default();
        for k in 1..=3 {
            loc.add_transform("odom", "base_link", k * S, odom, false);
            loc.add_scan(scan_at(&truth, k * S));
        }
        assert_eq!(loc.updates, 3, "a wrong pose must not wait for motion");
    }

    #[test]
    fn clock_reset_restarts_the_odometry_reference() {
        let mut loc = localizer(Mode::Mcl);
        loc.set_map(&yard()).unwrap();
        let truth = Pose2::new(2.0, 2.0, 0.3);
        loc.add_transform(
            "odom",
            "base_link",
            100 * S,
            Pose2::new(3.0, 0.0, 0.0),
            false,
        );
        loc.add_scan(scan_at(&truth, 100 * S));
        assert_eq!(loc.updates, 1);
        // Back to 1 s: a reset. The next scan updates without predicting across it.
        loc.add_transform("odom", "base_link", S, Pose2::default(), false);
        assert_eq!(loc.resets, 1);
        assert!(loc.problem.take().unwrap().contains("clock"));
        loc.add_scan(scan_at(&truth, S));
        assert_eq!(loc.updates, 2);
    }

    #[test]
    fn ground_truth_mode_composes_map_to_odom() {
        let mut loc = localizer(Mode::GroundTruth);
        let gt = Pose2::new(5.0, 3.0, std::f64::consts::FRAC_PI_2);
        let odom = Pose2::new(2.0, 0.0, 0.0);
        // Ground truth first: it waits for odometry at its stamp.
        assert!(loc.add_ground_truth(S, gt).is_empty());
        let out = loc.add_transform("odom", "base_link", S, odom, false);
        let m2o = out.iter().find_map(|o| match o {
            Output::MapToOdom { stamp, pose } if *stamp == S => Some(*pose),
            _ => None,
        });
        let m2o = m2o.expect("map -> odom");
        assert!((m2o * odom).distance(&gt) < 1e-9);
        assert!(out
            .iter()
            .any(|o| matches!(o, Output::Pose { pose, .. } if *pose == gt)));
        // Scans are ignored in this mode.
        assert!(loc.add_scan(scan_at(&gt, S)).is_empty());
    }
}
