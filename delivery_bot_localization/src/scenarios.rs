//! Acceptance scenarios of delivery_bot_core#8 on synthetic maps and the city map: tracking accuracy, convergence
//! from a wrong initial pose, the kidnapped robot, determinism and update time.

use std::time::{Duration, Instant};

use delivery_bot_geometry::angle_diff;
use delivery_bot_geometry::Pose2;

use crate::field::{LikelihoodField, OccupancyMap};
use crate::filter::Mcl;
use crate::gate::UpdateGate;
use crate::params::Params;
use crate::sensor::log_likelihood;
use crate::synth::{city, yard, World};

const MAX_POSITION_ERROR: f64 = 0.15;
const MAX_YAW_ERROR_DEG: f64 = 2.0;
/// Scan log-likelihood (all beams) within which an estimate counts as an alias of the truth.
const ALIAS_MARGIN: f64 = 5.0;

#[derive(Clone, Copy, Debug, PartialEq)]
struct Sample {
    estimate: Pose2,
    truth: Pose2,
    relocalizing: bool,
    fit: f64,
    /// Scan log-likelihood at the estimate minus at the truth (>= 0: the map can't tell the estimate from the truth).
    advantage: f64,
}

impl Sample {
    fn position_error(&self) -> f64 {
        self.estimate.distance(&self.truth)
    }
    fn yaw_error_deg(&self) -> f64 {
        angle_diff(self.estimate.yaw, self.truth.yaw)
            .abs()
            .to_degrees()
    }
    fn ok(&self) -> bool {
        self.position_error() < MAX_POSITION_ERROR && self.yaw_error_deg() < MAX_YAW_ERROR_DEG
    }
    /// On track, or at a pose the scan fits as well as the truth (an alias of the truth in the static map).
    fn ok_or_alias(&self) -> bool {
        self.ok() || self.advantage > -ALIAS_MARGIN
    }
}

struct Run {
    world: World,
    mcl: Mcl,
    gate: UpdateGate,
    params: Params,
    samples: Vec<Sample>,
    update_time: Vec<Duration>,
}

impl Run {
    fn new(map: OccupancyMap, start: Pose2, params: Params, world_seed: u64) -> Self {
        let field = LikelihoodField::new(&map, &params).unwrap();
        let world = World::new(map, start, world_seed);
        let mcl = Mcl::new(params.clone(), field);
        let gate = UpdateGate::new(params.update_min_d, params.update_min_a);
        Self {
            world,
            mcl,
            gate,
            params,
            samples: Vec::new(),
            update_time: Vec::new(),
        }
    }

    /// Drives until `updates` more filter updates have happened.
    fn run_updates(&mut self, updates: usize) {
        let target = self.samples.len() + updates;
        let mut stamp = 0;
        while self.samples.len() < target {
            self.world.advance();
            stamp += 1;
            let odom = self.world.odom;
            if !self.gate.due(&odom, stamp) && !self.mcl.is_relocalizing() {
                continue;
            }
            let points = self.world.scan(self.params.beam_count);
            let start = Instant::now();
            if let Some(last) = self.gate.last() {
                self.mcl.predict(&last, &odom);
            }
            let report = self.mcl.update(&points);
            let estimate = self.mcl.estimate();
            self.update_time.push(start.elapsed());
            self.gate.done(odom, stamp);
            let field = self.mcl.field();
            let advantage = log_likelihood(field, &estimate.pose, &points)
                - log_likelihood(field, &self.world.truth, &points);
            self.samples.push(Sample {
                advantage,
                estimate: estimate.pose,
                truth: self.world.truth,
                relocalizing: report.relocalizing,
                fit: report.fit,
            });
        }
    }

    /// Mean position and yaw error over the samples from `from` on.
    fn mean_errors(&self, from: usize) -> (f64, f64) {
        let tail = &self.samples[from..];
        #[allow(clippy::cast_precision_loss)]
        let n = tail.len() as f64;
        (
            tail.iter().map(Sample::position_error).sum::<f64>() / n,
            tail.iter().map(Sample::yaw_error_deg).sum::<f64>() / n,
        )
    }

    /// Updates after `from` until the estimate is within the tracking accuracy and stays there (None: never).
    fn updates_to_settle(&self, from: usize) -> Option<usize> {
        self.updates_to_settle_by(from, Sample::ok)
    }

    fn updates_to_settle_by(&self, from: usize, ok: impl Fn(&Sample) -> bool) -> Option<usize> {
        let tail = &self.samples[from..];
        let last_bad = tail.iter().rposition(|s| !ok(s));
        match last_bad {
            None => Some(1),
            Some(i) if i + 1 < tail.len() => Some(i + 2),
            Some(_) => None,
        }
    }

    fn report(&self, name: &str) {
        let (pos, yaw) = self.mean_errors(0);
        let max = self.update_time.iter().max().copied().unwrap_or_default();
        eprintln!(
            "{name}: {} updates, mean error {pos:.3} m / {yaw:.2} deg, slowest update {:.1} ms (debug build)",
            self.samples.len(),
            max.as_secs_f64() * 1e3
        );
    }
}

fn yard_start() -> Pose2 {
    Pose2::new(2.0, 2.0, 0.3)
}

#[test]
fn tracks_in_the_yard() {
    let mut run = Run::new(yard(), yard_start(), Params::default(), 1);
    run.mcl.init_gaussian(&yard_start(), [0.1, 0.1, 0.05]);
    run.run_updates(150);
    run.report("yard tracking");
    let (pos, yaw) = run.mean_errors(5);
    assert!(pos < MAX_POSITION_ERROR, "mean position error {pos:.3} m");
    assert!(yaw < MAX_YAW_ERROR_DEG, "mean yaw error {yaw:.2} deg");
    assert!(run.samples.iter().all(|s| !s.relocalizing));
    // KLD sampling shrinks the particle set while tracking.
    assert!(run.mcl.particles().len() < Params::default().max_particles);
}

#[test]
fn converges_from_one_metre_and_ten_degrees_off() {
    for (k, (dx, dy, dyaw)) in [(1.0, 0.0, 10.0), (0.0, -1.0, -10.0), (-0.7, 0.7, 10.0)]
        .into_iter()
        .enumerate()
    {
        let start = yard_start();
        let mut run = Run::new(yard(), start, Params::default(), 10 + k as u64);
        let guess = Pose2::new(
            start.x + dx,
            start.y + dy,
            start.yaw + f64::to_radians(dyaw),
        );
        run.mcl
            .init_gaussian(&guess, [1.0, 1.0, 15f64.to_radians()]);
        run.run_updates(40);
        run.report("yard convergence");
        let settled = run.updates_to_settle(0);
        assert!(
            settled.is_some_and(|n| n <= 5),
            "case {k}: settled after {settled:?} updates"
        );
    }
}

/// Teleports the robot (odometry doesn't notice) and counts the updates until the filter is back on track.
fn kidnap(run: &mut Run, to: Pose2, budget: usize) -> Option<usize> {
    run.world.truth = to;
    let from = run.samples.len();
    run.run_updates(budget + 20);
    for (k, s) in run.samples[from..].iter().enumerate() {
        eprintln!(
            "  kidnap +{}: error {:.2} m / {:.1} deg, fit {:.3}, estimate - truth {:.1}, relocalizing {}",
            k + 1,
            s.position_error(),
            s.yaw_error_deg(),
            s.fit,
            s.advantage,
            s.relocalizing
        );
    }
    run.updates_to_settle(from)
}

#[test]
fn recovers_from_a_kidnapping_in_the_yard() {
    for (k, &(x, y, yaw)) in [
        (20.0, 10.0, 2.5),
        (8.0, 17.0, -1.0),
        (26.0, 3.0, 0.5),
        (14.0, 9.0, 3.0),
    ]
    .iter()
    .enumerate()
    {
        let mut run = Run::new(yard(), yard_start(), Params::default(), 20 + k as u64);
        run.mcl.init_gaussian(&yard_start(), [0.1, 0.1, 0.05]);
        run.run_updates(20);
        let to = run.world.open_pose_near(x, y, yaw, 2.0);
        let settled = kidnap(&mut run, to, 10);
        run.report("yard kidnapping");
        assert!(
            settled.is_some_and(|n| n <= 10),
            "case {k}: recovered after {settled:?} updates"
        );
    }
}

#[test]
fn same_seed_same_estimates() {
    let estimates = |seed: u64| {
        let params = Params {
            seed,
            ..Params::default()
        };
        let mut run = Run::new(yard(), yard_start(), params, 3);
        run.mcl
            .init_gaussian(&Pose2::new(2.5, 2.0, 0.4), [1.0, 1.0, 0.3]);
        run.run_updates(30);
        let last_ok = run.samples.last().unwrap().ok();
        (
            run.samples.iter().map(|s| s.estimate).collect::<Vec<_>>(),
            last_ok,
        )
    };
    let (a, a_ok) = estimates(0);
    let (b, _) = estimates(0);
    let (c, c_ok) = estimates(1);
    assert_eq!(
        a, b,
        "same seed and inputs must give bit-identical estimates"
    );
    assert_ne!(a, c, "another seed draws other particles");
    assert!(a_ok && c_ok, "both seeds converge");
}

/// The robot's start in the city: the open pose nearest the map origin (the sim's spawn).
fn city_start(world: &World) -> Pose2 {
    world.open_pose_near(0.0, 0.0, 0.0, 3.0)
}

#[test]
fn tracks_and_recovers_in_the_city() {
    let map = city();
    let probe = World::new(map.clone(), Pose2::default(), 0);
    let start = city_start(&probe);
    let mut run = Run::new(map, start, Params::default(), 4);
    run.mcl.init_gaussian(&start, [0.1, 0.1, 0.05]);
    run.run_updates(200);
    run.report("city tracking");
    let (pos, yaw) = run.mean_errors(5);
    assert!(
        pos < MAX_POSITION_ERROR,
        "city mean position error {pos:.3} m"
    );
    assert!(yaw < MAX_YAW_ERROR_DEG, "city mean yaw error {yaw:.2} deg");

    // The exported city repeats itself: it is point-symmetric about the map centre, and along some streets places
    // several metres apart give the same scan. There a kidnapped robot can only be recovered up to such an alias
    // (a pose the scan fits as well as the truth). The yard test checks the strict criterion.
    let here = run.world.truth;
    let to = run
        .world
        .open_pose_near(here.x + 15.0, here.y - 10.0, here.yaw + 2.0, 4.0);
    let from = run.samples.len();
    kidnap(&mut run, to, 10);
    run.report("city kidnapping");
    let settled = run.updates_to_settle_by(from, Sample::ok_or_alias);
    assert!(
        settled.is_some_and(|n| n <= 10),
        "city: recovered after {settled:?} updates"
    );
}

#[test]
fn recovers_from_a_wrong_start_in_the_city() {
    // As in the simulation: the filter starts at the map origin, the robot stands 2 m away on the plaza, where the
    // scanner sees almost nothing (four corner posts beyond 7 m). The filter keeps the start pose with odometry until
    // the robot sees structure, then the local search finds the true pose (the map-wide one could pick a look-alike).
    let map = city();
    let probe = World::new(map.clone(), Pose2::default(), 0);
    let truth = probe.open_pose_near(-2.0, 0.0, 0.0, 1.0);
    let mut run = Run::new(map, truth, Params::default(), 6);
    run.mcl
        .init_gaussian(&Pose2::new(0.0, 0.0, 0.0), [0.25, 0.25, 0.1]);
    run.run_updates(200);
    run.report("city wrong start");
    let first_measured = run
        .samples
        .iter()
        .position(|s| !s.fit.is_nan())
        .expect("the robot reaches structure");
    for (k, s) in run.samples[first_measured..].iter().take(8).enumerate() {
        eprintln!(
            "  measured +{}: error {:.2} m / {:.1} deg, fit {:.3}, relocalizing {}",
            k + 1,
            s.position_error(),
            s.yaw_error_deg(),
            s.fit,
            s.relocalizing
        );
    }
    let settled = run.updates_to_settle(first_measured);
    assert!(
        settled.is_some_and(|n| n <= 10),
        "settled {settled:?} updates after the first scan with structure (update {first_measured})"
    );
}

/// Update time with the default settings on the city map, while tracking and while relocalizing after a kidnapping.
/// Only meaningful in a release build: `cargo test --release -- --ignored update_time`.
#[test]
#[ignore = "timing; run with --release"]
fn update_time() {
    let map = city();
    let probe = World::new(map.clone(), Pose2::default(), 0);
    let start = city_start(&probe);
    let mut run = Run::new(map, start, Params::default(), 5);
    run.mcl.init_gaussian(&start, [0.1, 0.1, 0.05]);
    run.run_updates(200);
    let here = run.world.truth;
    let to = run
        .world
        .open_pose_near(here.x - 20.0, here.y + 5.0, here.yaw - 1.0, 4.0);
    kidnap(&mut run, to, 10);
    let mut times = run.update_time[10..].to_vec();
    times.sort();
    let median = times[times.len() / 2];
    let max = *times.last().unwrap();
    eprintln!(
        "update time: median {:.2} ms, max {:.2} ms",
        median.as_secs_f64() * 1e3,
        max.as_secs_f64() * 1e3
    );
    assert!(max < Duration::from_millis(20), "slowest update {max:?}");
}

/// Likelihood field build time for a chunked map's window (delivery_bot_core#73): 3 x 3 chunks of 50 m at 0.05 m,
/// with a street grid of building blocks. A window switch costs this once per chunk border the robot crosses.
/// Only meaningful in a release build: `cargo test --release -- --ignored window_field_time`.
#[test]
#[ignore = "timing; run with --release"]
fn window_field_time() {
    let mut map = crate::synth::empty_map(150.0, 150.0, 0.05);
    for bx in 0..7 {
        for by in 0..7 {
            let (x, y) = (f64::from(bx) * 21.0 + 4.0, f64::from(by) * 21.0 + 4.0);
            crate::synth::fill(&mut map, x, y, x + 14.0, y + 14.0);
        }
    }
    let started = Instant::now();
    let field = LikelihoodField::new(&map, &Params::default()).expect("a field");
    let elapsed = started.elapsed();
    println!(
        "window 3000 x 3000 at 0.05 m: likelihood field in {:.0} ms ({} search candidates)",
        elapsed.as_secs_f64() * 1e3,
        field.candidates().len()
    );
}
