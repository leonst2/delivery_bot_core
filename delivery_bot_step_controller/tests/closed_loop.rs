//! The controller against the kinematic bicycle model, step after step like the executive drives it: each step is
//! the next 0.5 m of a long reference path from the robot's closest point, sampled every 5 cm.

use delivery_bot_geometry::{closest_point, cross_track_error, Path, Pose2, Segment};
use delivery_bot_step_controller::bicycle::Bicycle;
use delivery_bot_step_controller::{Command, Inputs, Outcome, Params, Phase, StepController};

const DT: f64 = 0.02;
const STEP: f64 = 0.5;
const MAX_CYCLES: usize = 2000;

/// Poses every 5 cm along `path` from `s0` to `s1`.
fn sample(path: &Path, s0: f64, s1: f64) -> Vec<Pose2> {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = ((s1 - s0) / 0.05).ceil().max(1.0) as usize;
    (0..=n)
        .map(|i| {
            #[allow(clippy::cast_precision_loss)]
            let s = s0 + (s1 - s0) * i as f64 / n as f64;
            path.pose_at(s)
        })
        .collect()
}

fn inputs(bike: &Bicycle) -> Inputs {
    Inputs {
        pose: Some(bike.pose),
        odom_pose: Some(bike.pose),
        speed: Some(bike.speed),
    }
}

struct StepLog {
    outcome: Outcome,
    target: f64,
    progress: f64,
    travelled: f64,
    commands: Vec<Command>,
}

/// Runs one step to its end. `disturb` may change the bicycle or the inputs each cycle.
fn run_step(
    params: &Params,
    bike: &mut Bicycle,
    poses: &[Pose2],
    steering: f64,
    mut disturb: impl FnMut(usize, &mut Bicycle, &mut Inputs, &mut StepController),
) -> StepLog {
    let mut controller = StepController::new(params, poses, STEP, 0.0, steering).unwrap();
    let mut commands = Vec::new();
    for cycle in 0..MAX_CYCLES {
        let mut current = inputs(bike);
        disturb(cycle, bike, &mut current, &mut controller);
        let command = controller.update(&current, DT);
        commands.push(command);
        bike.step(command, DT);
        if controller.is_done() {
            break;
        }
    }
    let report = controller.report();
    let Phase::Done(outcome) = report.phase else {
        panic!("step did not finish: {report:?}");
    };
    StepLog {
        outcome,
        target: report.target,
        progress: report.progress,
        travelled: report.travelled,
        commands,
    }
}

struct Run {
    steps: Vec<StepLog>,
    /// Cross-track errors against the long path, every cycle of every step.
    cross_track: Vec<f64>,
    final_cross_track: f64,
}

/// Drives `n` steps along `path` (all in its direction), starting at `start`.
fn drive(params: &Params, path: &Path, start: Pose2, n: usize) -> Run {
    let mut bike = Bicycle::new(start, params);
    let mut steering = 0.0;
    let mut steps = Vec::new();
    let mut cross_track = Vec::new();
    for _ in 0..n {
        let s0 = closest_point(path, bike.pose.position(), 0.0, f64::INFINITY).s;
        let poses = sample(path, s0, (s0 + STEP).min(path.length()));
        let log = run_step(params, &mut bike, &poses, steering, |_, bike, _, _| {
            let c = closest_point(path, bike.pose.position(), 0.0, f64::INFINITY);
            cross_track.push(cross_track_error(&c.pose, bike.pose.position()));
        });
        steering = log.commands.last().unwrap().steering_angle;
        steps.push(log);
    }
    let c = closest_point(path, bike.pose.position(), 0.0, f64::INFINITY);
    Run {
        steps,
        cross_track,
        final_cross_track: cross_track_error(&c.pose, bike.pose.position()),
    }
}

fn rms(values: &[f64]) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    let n = values.len() as f64;
    (values.iter().map(|v| v * v).sum::<f64>() / n).sqrt()
}

/// Every command within the steering limits; the step ends with a zero speed command.
fn check_commands(params: &Params, run: &Run) {
    let max = params.max_steering_angle();
    let mut previous: Option<f64> = None;
    for step in &run.steps {
        for c in &step.commands {
            assert!(c.steering_angle.abs() <= max + 1e-12, "{c:?}");
            if let Some(p) = previous {
                assert!(
                    (c.steering_angle - p).abs() <= params.max_steering_rate * DT + 1e-12,
                    "slew {p} -> {}",
                    c.steering_angle
                );
            }
            previous = Some(c.steering_angle);
        }
        assert_eq!(step.commands.last().unwrap().speed, 0.0);
    }
}

fn check_steps(params: &Params, run: &Run) {
    for (i, step) in run.steps.iter().enumerate() {
        assert_eq!(step.outcome, Outcome::Succeeded, "step {i}");
        assert!(
            (step.progress - step.target).abs() <= params.distance_tolerance,
            "step {i}: progress {} of {}",
            step.progress,
            step.target
        );
        assert!(
            (step.travelled - STEP).abs() <= params.distance_tolerance,
            "step {i}: travelled {}",
            step.travelled
        );
    }
}

fn straight(length: f64) -> Segment {
    Segment::straight(length)
}

fn reference_paths() -> Vec<(&'static str, Path)> {
    let r = 2.0;
    vec![
        ("straight", Path::new(Pose2::default(), vec![straight(6.0)])),
        (
            "left R2",
            Path::new(Pose2::default(), vec![Segment::left(6.0, r)]),
        ),
        (
            "right R2",
            Path::new(Pose2::default(), vec![Segment::right(6.0, r)]),
        ),
        (
            "reverse straight",
            Path::new(Pose2::default(), vec![straight(-6.0)]),
        ),
        (
            "reverse left R2",
            Path::new(Pose2::default(), vec![Segment::left(-6.0, r)]),
        ),
        (
            "S-curve",
            Path::new(
                Pose2::default(),
                vec![Segment::left(2.0, r), Segment::right(2.0, r), straight(2.0)],
            ),
        ),
    ]
}

#[test]
fn tracks_straights_and_arcs_step_by_step() {
    let params = Params::default();
    for (name, path) in reference_paths() {
        let run = drive(&params, &path, *path.start(), 10);
        check_steps(&params, &run);
        check_commands(&params, &run);
        let error = rms(&run.cross_track);
        assert!(error < 0.05, "{name}: cross-track RMS {error}");
        assert!(run.final_cross_track.abs() < 0.02, "{name}");
        println!("{name}: cross-track RMS {error:.4} m");
    }
}

#[test]
fn converges_from_an_offset_start() {
    let params = Params::default();
    for (name, path) in reference_paths() {
        let start = *path.start();
        for offset in [
            Pose2::new(start.x, start.y + 0.1, start.yaw),
            Pose2::new(start.x, start.y - 0.1, start.yaw + 5f64.to_radians()),
        ] {
            let run = drive(&params, &path, offset, 10);
            check_steps(&params, &run);
            check_commands(&params, &run);
            assert!(
                run.final_cross_track.abs() < 0.02,
                "{name} {offset:?}: final cross-track {}",
                run.final_cross_track
            );
        }
    }
}

#[test]
fn a_short_path_ends_at_its_end() {
    let params = Params::default();
    let path = Path::new(Pose2::default(), vec![straight(0.3)]);
    let mut bike = Bicycle::new(Pose2::default(), &params);
    let log = run_step(
        &params,
        &mut bike,
        &sample(&path, 0.0, 0.3),
        0.0,
        |_, _, _, _| {},
    );
    assert_eq!(log.outcome, Outcome::Succeeded);
    assert!((log.target - 0.3).abs() < 1e-9);
    assert!((log.progress - 0.3).abs() <= params.distance_tolerance);
    assert!(bike.speed.abs() < params.stopped_speed);
}

#[test]
fn presteers_before_moving() {
    let params = Params::default();
    let path = Path::new(Pose2::default(), vec![Segment::left(1.0, 1.25)]);
    let mut bike = Bicycle::new(Pose2::default(), &params);
    bike.steering = -params.max_steering_angle();
    let log = run_step(
        &params,
        &mut bike,
        &sample(&path, 0.0, 0.5),
        -params.max_steering_angle(),
        |_, _, _, _| {},
    );
    assert_eq!(log.outcome, Outcome::Succeeded);
    // From full right to full left at 7 rad/s takes about 0.11 s = 5 cycles at zero speed.
    let waiting = log.commands.iter().take_while(|c| c.speed == 0.0).count();
    assert!((5..=7).contains(&waiting), "{waiting}");
}

#[test]
fn aborts_when_pushed_off_the_path() {
    let params = Params::default();
    let path = Path::new(Pose2::default(), vec![straight(1.0)]);
    let mut bike = Bicycle::new(Pose2::default(), &params);
    let log = run_step(
        &params,
        &mut bike,
        &sample(&path, 0.0, 0.5),
        0.0,
        |cycle, bike, input, _| {
            if cycle == 40 {
                bike.pose.y += 0.4;
                *input = inputs(bike);
            }
        },
    );
    assert_eq!(log.outcome, Outcome::TrackingLost);
    assert!(log.commands[41..].iter().all(|c| c.speed == 0.0));
    assert!(bike.speed.abs() < params.stopped_speed);
}

#[test]
fn times_out_when_blocked() {
    let params = Params::default();
    let path = Path::new(Pose2::default(), vec![straight(0.5)]);
    let mut bike = Bicycle::new(Pose2::default(), &params);
    bike.speed_gain = 0.0;
    let log = run_step(
        &params,
        &mut bike,
        &sample(&path, 0.0, 0.5),
        0.0,
        |_, _, _, _| {},
    );
    assert_eq!(log.outcome, Outcome::Timeout);
    assert_eq!(log.commands.last().unwrap().speed, 0.0);
}

#[test]
fn cancel_and_lost_inputs_stop_the_robot() {
    let params = Params::default();
    let path = Path::new(Pose2::default(), vec![straight(1.0)]);
    let poses = sample(&path, 0.0, 0.5);

    let mut bike = Bicycle::new(Pose2::default(), &params);
    let log = run_step(
        &params,
        &mut bike,
        &poses,
        0.0,
        |cycle, _, _, controller| {
            if cycle == 30 {
                controller.cancel();
            }
        },
    );
    assert_eq!(log.outcome, Outcome::Cancelled);
    assert!(log.commands[30..].iter().all(|c| c.speed == 0.0));
    assert!(bike.speed.abs() < params.stopped_speed);

    let mut bike = Bicycle::new(Pose2::default(), &params);
    let log = run_step(&params, &mut bike, &poses, 0.0, |cycle, _, input, _| {
        if cycle >= 30 {
            input.pose = None;
        }
    });
    assert_eq!(log.outcome, Outcome::TrackingLost);
    assert!(log.commands[30..].iter().all(|c| c.speed == 0.0));
}

#[test]
fn stops_short_then_creeps_to_the_end() {
    // The pose reads 0.1 m ahead until the robot has stopped once, so that first stop is short of the end.
    let params = Params::default();
    let path = Path::new(Pose2::default(), vec![straight(1.0)]);
    let mut bike = Bicycle::new(Pose2::default(), &params);
    let mut fooled = true;
    let log = run_step(
        &params,
        &mut bike,
        &sample(&path, 0.0, 0.5),
        0.0,
        |_, bike, input, controller| {
            if fooled && matches!(controller.phase(), Phase::Stop(_)) && bike.speed.abs() < 0.02 {
                fooled = false;
            }
            if fooled {
                input.pose = Some(Pose2::new(bike.pose.x + 0.1, bike.pose.y, bike.pose.yaw));
            }
        },
    );
    assert_eq!(log.outcome, Outcome::Succeeded);
    assert!((log.progress - 0.5).abs() <= params.distance_tolerance);
    assert!((bike.pose.x - 0.5).abs() <= params.distance_tolerance);
    // Moving, stopped, moving again, stopped.
    let moving: Vec<bool> = log.commands.iter().map(|c| c.speed != 0.0).collect();
    let starts = usize::from(moving[0]) + moving.windows(2).filter(|w| !w[0] && w[1]).count();
    assert_eq!(starts, 2, "{moving:?}");
}

#[test]
fn deterministic() {
    let params = Params::default();
    let path = Path::new(
        Pose2::new(1.0, -2.0, 0.4),
        vec![Segment::left(2.0, 2.0), Segment::right(3.0, 1.5)],
    );
    let start = Pose2::new(1.05, -2.03, 0.45);
    let a = drive(&params, &path, start, 8);
    let b = drive(&params, &path, start, 8);
    for (x, y) in a.steps.iter().zip(&b.steps) {
        assert_eq!(x.commands.len(), y.commands.len());
        for (c, d) in x.commands.iter().zip(&y.commands) {
            assert_eq!(c.speed.to_bits(), d.speed.to_bits());
            assert_eq!(c.steering_angle.to_bits(), d.steering_angle.to_bits());
        }
    }
}

#[test]
fn rejects_bad_goals() {
    let params = Params::default();
    let path = Path::new(Pose2::default(), vec![straight(1.0)]);
    let poses = sample(&path, 0.0, 0.5);
    assert!(StepController::new(&params, &poses, 0.0, 0.0, 0.0).is_err());
    assert!(StepController::new(&params, &poses, f64::NAN, 0.0, 0.0).is_err());
    assert!(StepController::new(&params, &poses[..1], 0.5, 0.0, 0.0).is_err());
    // max_speed is capped by the direction's limit.
    let reverse = sample(&Path::new(Pose2::default(), vec![straight(-1.0)]), 0.0, 0.5);
    let c = StepController::new(&params, &reverse, 0.5, 5.0, 0.0).unwrap();
    assert!(c.report().timeout > 0.5 / params.max_speed_reverse);
}

#[test]
fn tracking_points_follow_the_progress() {
    // The debug visualization (delivery_bot_core#6) draws the closest point and the preview point: on a straight
    // path they are the progress and curvature_preview further on.
    let params = Params::default();
    let path = Path::new(
        Pose2::new(0.0, 0.0, 0.0),
        vec![Segment {
            curvature: 0.0,
            length: 2.0,
        }],
    );
    let poses = sample(&path, 0.0, 2.0);
    let mut controller = StepController::new(&params, &poses, STEP, 0.0, 0.0).unwrap();
    let (closest, preview) = controller.tracking_points();
    assert!(closest.x.abs() < 1e-9 && closest.y.abs() < 1e-9);
    assert!((preview.x - params.curvature_preview).abs() < 1e-9);
    let mut bike = Bicycle::new(Pose2::new(0.3, 0.02, 0.0), &params);
    bike.speed = 0.2;
    controller.update(&inputs(&bike), DT);
    let (closest, preview) = controller.tracking_points();
    assert!((closest.x - 0.3).abs() < 1e-9 && closest.y.abs() < 1e-9);
    assert!((preview.x - closest.x - params.curvature_preview).abs() < 1e-9);
}
