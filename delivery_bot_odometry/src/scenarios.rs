//! The card's acceptance criteria on synthetic drives (delivery_bot_core#7).

use delivery_bot_geometry::angle_diff;

use crate::fusion::{Estimate, Odometry};
use crate::params::Params;
use crate::synth::{self, Leg, Noise, Step};

fn run(steps: &[Step]) -> Vec<Estimate> {
    let mut odom = Odometry::new(Params::default());
    let mut out = Vec::new();
    for step in steps {
        out.extend(odom.add_joints(step.joints.clone()));
        out.extend(odom.add_imu(step.imu));
    }
    assert_eq!(out.len(), steps.len(), "one estimate per joint state");
    out
}

fn position_error(estimate: &Estimate, step: &Step) -> f64 {
    (estimate.x - step.truth.x).hypot(estimate.y - step.truth.y)
}

/// Final position error as a fraction of the distance travelled.
fn relative_drift(legs: &[Leg], noise: Option<Noise>) -> (f64, f64) {
    let steps = synth::drive(legs, noise, &Params::default());
    let out = run(&steps);
    let (last, step) = (out.last().unwrap(), steps.last().unwrap());
    let yaw_error = angle_diff(last.yaw, step.truth.yaw).abs();
    (position_error(last, step) / step.truth.distance, yaw_error)
}

fn stop_and_go() -> Vec<Leg> {
    vec![
        Leg::new(3.0, 1.0, 0.0),
        Leg::new(2.0, 0.0, 0.0),
        Leg::new(4.0, 0.6, 0.4),
        Leg::new(1.5, 0.0, 0.4),
        Leg::new(3.0, -0.5, -0.3),
        Leg::new(2.0, 0.0, 0.0),
    ]
}

/// About 50 m: straights, both turning directions, a tight turn, reversing and stops.
fn long_route() -> Vec<Leg> {
    vec![
        Leg::new(10.0, 1.2, 0.0),
        Leg::new(6.0, 1.0, 0.5),
        Leg::new(2.0, 0.0, 0.0),
        Leg::new(8.0, 1.0, -0.3),
        Leg::new(4.0, -0.5, 0.6),
        Leg::new(1.0, 0.0, 0.0),
        Leg::new(12.0, 1.2, 0.1),
        Leg::new(6.0, 0.8, -0.8),
        Leg::new(2.0, 0.0, 0.0),
    ]
}

#[test]
fn noiseless_drives_end_within_one_percent() {
    for (name, legs) in [
        ("straight 10 m", vec![Leg::new(10.5, 1.0, 0.0)]),
        (
            "R = 2 m circle",
            vec![Leg::new(2.0 * std::f64::consts::PI * 2.0 + 0.5, 1.0, 0.5)],
        ),
        ("stop and go", stop_and_go()),
    ] {
        let (drift, yaw) = relative_drift(&legs, None);
        println!("{name}: drift {:.4} %, yaw {:.5} rad", drift * 100.0, yaw);
        assert!(drift < 0.01, "{name}: drift {:.3} %", drift * 100.0);
        assert!(yaw < 0.01, "{name}: yaw error {yaw:.4} rad");
    }
}

#[test]
fn with_the_sim_noise_drift_stays_small() {
    for seed in 1..=3 {
        let (drift, yaw) = relative_drift(&long_route(), Some(Noise::sim(seed)));
        println!(
            "seed {seed}: drift {:.3} %, yaw {:.3} deg",
            drift * 100.0,
            yaw.to_degrees()
        );
        assert!(drift < 0.02, "seed {seed}: drift {:.2} %", drift * 100.0);
        assert!(
            yaw < 3f64.to_radians(),
            "seed {seed}: yaw error {:.2} deg",
            yaw.to_degrees()
        );
    }
}

#[test]
fn standstill_is_reported_within_0_2_s() {
    let steps = synth::drive(&stop_and_go(), Some(Noise::sim(5)), &Params::default());
    let out = run(&steps);
    let mut stops = 0;
    for i in 1..steps.len() {
        let stopped = steps[i].truth.speed.abs() < 0.02 && steps[i - 1].truth.speed.abs() >= 0.02;
        if !stopped {
            continue;
        }
        stops += 1;
        let reported = out[i..]
            .iter()
            .find(|e| e.standstill && e.speed.abs() < 0.02)
            .expect("standstill reported");
        let latency = (reported.stamp - out[i].stamp) as f64 * 1e-9;
        assert!(
            latency <= 0.2,
            "stop {stops}: standstill after {latency:.2} s"
        );
    }
    assert_eq!(stops, 3);
}

#[test]
fn covariance_grows_with_distance_and_not_at_standstill() {
    let steps = synth::drive(&stop_and_go(), Some(Noise::sim(2)), &Params::default());
    let out = run(&steps);
    let trace = |e: &Estimate| e.pose_covariance[0][0] + e.pose_covariance[1][1];
    for i in 1..out.len() {
        let (before, after) = (trace(&out[i - 1]), trace(&out[i]));
        // Forward only: reversing can shrink it, because the yaw error then moves the position back (correlation).
        if steps[i].truth.speed > 0.1 {
            assert!(after > before, "grows while driving (sample {i})");
        } else if out[i - 1].standstill && out[i].standstill {
            assert!(after - before < 1e-9, "flat at standstill (sample {i})");
        }
    }
    // After the first leg (3 m) and at the end (about 7 m, the reverse leg included).
    let (first, last) = (trace(&out[160]), trace(out.last().unwrap()));
    assert!(
        last > 1.5 * first,
        "grows over the drive: {first} -> {last}"
    );
}

#[test]
fn the_true_error_stays_within_three_sigma() {
    let mut inside = 0usize;
    let mut total = 0usize;
    for seed in 1..=10 {
        let steps = synth::drive(&long_route(), Some(Noise::sim(seed)), &Params::default());
        let out = run(&steps);
        for (e, s) in out.iter().zip(&steps) {
            let c = &e.pose_covariance;
            let ok = (e.x - s.truth.x).abs() <= 3.0 * c[0][0].sqrt()
                && (e.y - s.truth.y).abs() <= 3.0 * c[1][1].sqrt()
                && angle_diff(e.yaw, s.truth.yaw).abs() <= 3.0 * c[2][2].sqrt();
            inside += ok as usize;
            total += 1;
        }
    }
    let fraction = inside as f64 / total as f64;
    println!(
        "{:.2} % of {total} samples within 3 sigma",
        fraction * 100.0
    );
    assert!(fraction >= 0.99, "{:.2} % within 3 sigma", fraction * 100.0);
}

/// delivery_bot_core#47: grid steps like the step controller's (up at 0.5 m/s², then an instant stop), with the
/// sim's noise. Speed innovations at every speed change used to shift the position through the wheel scale's
/// correlation with it: 10-15 % too far in the simulation.
#[test]
fn grid_steps_with_instant_stops_keep_the_distance() {
    let mut legs = Vec::new();
    for _ in 0..20 {
        legs.push(Leg::new(1.6, 0.6, 0.0).with_accel(0.5));
        legs.push(Leg::new(1.0, 0.0, 0.0).with_accel(20.0));
    }
    for seed in 0..5 {
        let (drift, yaw) = relative_drift(&legs, Some(Noise::sim(seed)));
        assert!(drift < 0.02, "seed {seed}: drift {:.2} %", drift * 100.0);
        assert!(
            yaw < 3f64.to_radians(),
            "seed {seed}: yaw error {:.2} deg",
            yaw.to_degrees()
        );
    }
}

/// delivery_bot_core#47: in the simulation the left steering servo stalls at its left lock while the robot reverses
/// in a right turn. The two front wheels then point at different turn centres, the mean curvature looks straight,
/// and the steering yaw rate contradicted the gyro by about 0.3 rad/s. It must neither throw the position (it did
/// by 2.5 m in one step) nor end up in the estimate.
#[test]
fn a_stalled_steering_servo_does_not_throw_the_position() {
    let params = Params::default();
    let lock = crate::kinematics::steering_angles(0.8, params.wheelbase, params.track).0;
    let legs = vec![
        Leg::new(3.0, 0.5, 0.8),
        Leg::new(1.5, 0.0, 0.8),
        Leg::new(3.0, -0.5, -0.7).with_stuck_left_steering(lock),
        Leg::new(1.5, 0.0, -0.7),
        Leg::new(3.0, 0.5, 0.8),
        Leg::new(1.5, 0.0, 0.0),
    ];
    let steps = synth::drive(&legs, Some(Noise::sim(3)), &params);
    let mut odom = Odometry::new(params);
    let mut out = Vec::new();
    let mut problems = Vec::new();
    for step in &steps {
        out.extend(odom.add_joints(step.joints.clone()));
        out.extend(odom.add_imu(step.imu));
        problems.extend(odom.problem.take());
    }
    for pair in out.windows(2) {
        let jump = (pair[1].x - pair[0].x).hypot(pair[1].y - pair[0].y);
        assert!(jump < 0.03, "position jumped {jump:.3} m in one step");
    }
    let (last, step) = (out.last().unwrap(), steps.last().unwrap());
    let drift = position_error(last, step) / step.truth.distance;
    assert!(drift < 0.03, "drift {:.2} %", drift * 100.0);
    assert!(
        problems
            .iter()
            .any(|p| p.contains("steering angles disagree")),
        "the stalled servo is reported"
    );
}
