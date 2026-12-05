//! Replays a recording of the simulation's inputs through the odometry (delivery_bot_core#47 investigation).
//!
//! `ODOM_REPLAY=<file> cargo test --release replay -- --ignored --nocapture`. Lines: `J <stamp> name=pos:vel ...`,
//! `I <stamp> <gyro_z> <accel_x>`, `G <stamp> <x> <y> <yaw>` (other lines ignored).

use crate::fusion::{ImuSample, Odometry};
use crate::kinematics::JointSample;
use crate::params::Params;

enum Input {
    Joints(JointSample),
    Imu(ImuSample),
}

fn parse(path: &str) -> Vec<(i64, Input)> {
    let text = std::fs::read_to_string(path).expect("recording");
    let mut inputs = Vec::new();
    for line in text.lines() {
        let mut parts = line.split_whitespace();
        let (Some(kind), Some(stamp)) = (parts.next(), parts.next()) else {
            continue;
        };
        let Ok(stamp) = stamp.parse::<i64>() else {
            continue;
        };
        match kind {
            "J" => {
                let mut sample = JointSample {
                    stamp,
                    name: Vec::new(),
                    position: Vec::new(),
                    velocity: Vec::new(),
                };
                for item in parts {
                    let Some((name, values)) = item.split_once('=') else {
                        continue;
                    };
                    let Some((p, v)) = values.split_once(':') else {
                        continue;
                    };
                    sample.name.push(name.to_string());
                    sample.position.push(p.parse().unwrap_or(f64::NAN));
                    sample.velocity.push(v.parse().unwrap_or(f64::NAN));
                }
                inputs.push((stamp, Input::Joints(sample)));
            }
            "I" => {
                let gyro_z = parts.next().and_then(|v| v.parse().ok()).unwrap_or(0.0);
                inputs.push((stamp, Input::Imu(ImuSample { stamp, gyro_z })));
            }
            _ => {}
        }
    }
    // Joint states before the IMU sample of the same stamp, like the node would usually see them.
    inputs.sort_by_key(|(stamp, input)| (*stamp, matches!(input, Input::Imu(_))));
    inputs
}

#[test]
#[ignore = "needs ODOM_REPLAY=<recording>"]
fn replay() {
    let Ok(path) = std::env::var("ODOM_REPLAY") else {
        return;
    };
    let mut out = std::env::var("ODOM_REPLAY_OUT")
        .ok()
        .map(|p| std::fs::File::create(p).expect("output file"));
    let mut params = Params::default();
    if let Some(v) = std::env::var("ODOM_SCALE_STD")
        .ok()
        .and_then(|v| v.parse().ok())
    {
        params.wheel_scale_std = v;
    }
    let mut odometry = Odometry::new(params);
    let mut last: Option<(f64, f64)> = None;
    let mut jumps = 0;
    for (_, input) in parse(&path) {
        let estimates = match input {
            Input::Joints(sample) => odometry.add_joints(sample),
            Input::Imu(sample) => odometry.add_imu(sample),
        };
        for e in estimates {
            if let Some((x, y)) = last {
                // 0.05 m per 20 ms is 2.5 m/s, beyond the robot's top speed.
                if (e.x - x).hypot(e.y - y) > 0.05 {
                    jumps += 1;
                }
            }
            last = Some((e.x, e.y));
            if let Some(file) = out.as_mut() {
                use std::io::Write;
                writeln!(file, "E {} {} {} {} {}", e.stamp, e.x, e.y, e.yaw, e.speed).unwrap();
            }
        }
    }
    eprintln!(
        "replay: {jumps} position jumps, {} rejected outliers, {} resets",
        odometry.rejected, odometry.resets
    );
}
