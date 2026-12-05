//! Wheel kinematics: from one `/joint_states` sample to wheel speeds and steering angles, and from those to the
//! robot's speed, yaw rate and path curvature (Ackermann geometry, reference point = rear-axle centre = base_link).

use delivery_bot_geometry::normalize_angle;

use crate::params::Params;

pub const REAR_LEFT_WHEEL: &str = "rear_left_wheel_joint";
pub const REAR_RIGHT_WHEEL: &str = "rear_right_wheel_joint";
pub const FRONT_LEFT_STEERING: &str = "front_left_steering_joint";
pub const FRONT_RIGHT_STEERING: &str = "front_right_steering_joint";

/// One `/joint_states` message. `position` and `velocity` are either empty or as long as `name` (as in
/// sensor_msgs/JointState).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct JointSample {
    /// ns
    pub stamp: i64,
    pub name: Vec<String>,
    /// rad
    pub position: Vec<f64>,
    /// rad/s
    pub velocity: Vec<f64>,
}

impl JointSample {
    fn index(&self, joint: &str) -> Option<usize> {
        self.name.iter().position(|n| n == joint)
    }

    fn value(values: &[f64], index: usize) -> Option<f64> {
        values.get(index).copied().filter(|v| v.is_finite())
    }

    pub fn position_of(&self, joint: &str) -> Option<f64> {
        Self::value(&self.position, self.index(joint)?)
    }

    pub fn velocity_of(&self, joint: &str) -> Option<f64> {
        Self::value(&self.velocity, self.index(joint)?)
    }
}

/// What the wheels say about the motion at one sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelReading {
    /// m/s, ground speed of the rear wheels (+ = forward).
    pub rear_left: f64,
    pub rear_right: f64,
    /// rad, steering angles (+ = left).
    pub steer_left: f64,
    pub steer_right: f64,
    /// Both rear wheels (every available source) are slower than `standstill_speed`.
    pub standstill: bool,
    /// The speeds come from the encoder positions (false: from the reported velocities).
    pub from_encoders: bool,
}

impl WheelReading {
    /// m/s, speed of the rear-axle centre.
    pub fn speed(&self) -> f64 {
        0.5 * (self.rear_left + self.rear_right)
    }

    /// rad/s, yaw rate from the speed difference of the rear wheels.
    pub fn differential_yaw_rate(&self, track: f64) -> f64 {
        (self.rear_right - self.rear_left) / track
    }

    /// 1/m, curvature of the rear-axle centre's path from the two steering angles, averaged. Each front wheel points
    /// perpendicular to its line to the turn centre: tan(d_left) = L / (R - t/2), tan(d_right) = L / (R + t/2).
    pub fn curvature(&self, wheelbase: f64, track: f64) -> f64 {
        let (left, right) = self.steering_curvatures(wheelbase, track);
        0.5 * (left + right)
    }

    /// 1/m, the curvature each front wheel's angle implies on its own (equal for Ackermann steering).
    pub fn steering_curvatures(&self, wheelbase: f64, track: f64) -> (f64, f64) {
        let half = 0.5 * track;
        let (tl, tr) = (self.steer_left.tan(), self.steer_right.tan());
        (tl / (wheelbase + half * tl), tr / (wheelbase - half * tr))
    }
}

/// Steering angles of the left and right front wheel for a curvature (the inverse of [`WheelReading::curvature`]).
pub fn steering_angles(curvature: f64, wheelbase: f64, track: f64) -> (f64, f64) {
    let half = 0.5 * track;
    (
        (wheelbase * curvature).atan2(1.0 - half * curvature),
        (wheelbase * curvature).atan2(1.0 + half * curvature),
    )
}

/// Turns joint samples into [`WheelReading`]s. Keeps the previous sample's wheel positions for the encoder speeds.
#[derive(Clone, Debug, Default)]
pub struct WheelOdometry {
    previous: Option<(i64, Option<f64>, Option<f64>)>,
}

impl WheelOdometry {
    pub fn reset(&mut self) {
        self.previous = None;
    }

    pub fn update(
        &mut self,
        sample: &JointSample,
        params: &Params,
    ) -> Result<WheelReading, String> {
        let steer_left = sample
            .position_of(FRONT_LEFT_STEERING)
            .ok_or_else(|| format!("no position for {FRONT_LEFT_STEERING}"))?;
        let steer_right = sample
            .position_of(FRONT_RIGHT_STEERING)
            .ok_or_else(|| format!("no position for {FRONT_RIGHT_STEERING}"))?;

        let positions = (
            sample.position_of(REAR_LEFT_WHEEL),
            sample.position_of(REAR_RIGHT_WHEEL),
        );
        let previous = self
            .previous
            .replace((sample.stamp, positions.0, positions.1));
        let dt = previous.map_or(0.0, |(stamp, _, _)| (sample.stamp - stamp) as f64 * 1e-9);

        let mut from_encoders = true;
        let mut wheel = |joint: &str,
                         now: Option<f64>,
                         before: Option<f64>|
         -> Result<(f64, bool), String> {
            let reported = sample.velocity_of(joint);
            let encoder = match (now, before) {
                (Some(now), Some(before)) if dt > 0.0 => Some(normalize_angle(now - before) / dt),
                _ => None,
            };
            let rate = match (encoder, reported) {
                (Some(e), Some(r)) if (e - r).abs() > params.max_encoder_mismatch => {
                    from_encoders = false;
                    r
                }
                (Some(e), _) => e,
                (None, Some(r)) => {
                    from_encoders = false;
                    r
                }
                (None, None) => {
                    return Err(format!("no position history or velocity for {joint}"));
                }
            };
            // Standstill only if every source agrees: a slowly creeping wheel can show no new encoder tick.
            let still = rate.abs() * params.wheel_radius < params.standstill_speed
                && reported.is_none_or(|r| r.abs() * params.wheel_radius < params.standstill_speed);
            Ok((
                if still {
                    0.0
                } else {
                    rate * params.wheel_radius
                },
                still,
            ))
        };
        let before = previous.map(|(_, l, r)| (l, r)).unwrap_or((None, None));
        let (rear_left, left_still) = wheel(REAR_LEFT_WHEEL, positions.0, before.0)?;
        let (rear_right, right_still) = wheel(REAR_RIGHT_WHEEL, positions.1, before.1)?;

        Ok(WheelReading {
            rear_left,
            rear_right,
            steer_left,
            steer_right,
            standstill: left_still && right_still,
            from_encoders,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(stamp: i64, rl: (f64, f64), rr: (f64, f64), steer: (f64, f64)) -> JointSample {
        JointSample {
            stamp,
            // Unrelated joints and an unusual order: lookup is by name.
            name: vec![
                "front_left_suspension_joint".into(),
                REAR_RIGHT_WHEEL.into(),
                FRONT_LEFT_STEERING.into(),
                REAR_LEFT_WHEEL.into(),
                FRONT_RIGHT_STEERING.into(),
            ],
            position: vec![0.01, rr.0, steer.0, rl.0, steer.1],
            velocity: vec![0.0, rr.1, 0.0, rl.1, 0.0],
        }
    }

    #[test]
    fn curvature_round_trips_through_ackermann_angles() {
        let p = Params::default();
        for kappa in [-0.8, -0.5, -0.1, 0.0, 0.1, 0.5, 0.8] {
            let (l, r) = steering_angles(kappa, p.wheelbase, p.track);
            if kappa > 0.0 {
                assert!(l > r, "left wheel is the inner wheel in a left turn");
            }
            let reading = WheelReading {
                rear_left: 1.0,
                rear_right: 1.0,
                steer_left: l,
                steer_right: r,
                standstill: false,
                from_encoders: true,
            };
            assert!((reading.curvature(p.wheelbase, p.track) - kappa).abs() < 1e-12);
        }
    }

    #[test]
    fn speed_and_yaw_rate_from_the_rear_wheels() {
        let reading = WheelReading {
            rear_left: 0.9,
            rear_right: 1.1,
            steer_left: 0.0,
            steer_right: 0.0,
            standstill: false,
            from_encoders: true,
        };
        assert!((reading.speed() - 1.0).abs() < 1e-12);
        assert!((reading.differential_yaw_rate(0.5) - 0.4).abs() < 1e-12);
    }

    #[test]
    fn encoder_speed_after_the_first_sample() {
        let p = Params::default();
        let mut w = WheelOdometry::default();
        // First sample: no position history, so the reported velocities.
        let first = w
            .update(&sample(0, (1.0, 10.0), (2.0, 12.0), (0.0, 0.0)), &p)
            .unwrap();
        assert!(!first.from_encoders);
        assert!((first.rear_left - 10.0 * p.wheel_radius).abs() < 1e-12);
        // 20 ms later: the position differences (0.2 rad and 0.25 rad) win over the reported velocities.
        let second = w
            .update(
                &sample(20_000_000, (1.2, 9.0), (2.25, 13.0), (0.1, 0.09)),
                &p,
            )
            .unwrap();
        assert!(second.from_encoders);
        assert!((second.rear_left - 10.0 * p.wheel_radius).abs() < 1e-9);
        assert!((second.rear_right - 12.5 * p.wheel_radius).abs() < 1e-9);
        assert_eq!((second.steer_left, second.steer_right), (0.1, 0.09));
    }

    #[test]
    fn wrapped_positions_and_jumps() {
        let p = Params::default();
        let mut w = WheelOdometry::default();
        w.update(&sample(0, (3.1, 10.0), (3.1, 10.0), (0.0, 0.0)), &p)
            .unwrap();
        // Wrapped from +3.1 to -3.083 = +0.1 rad in 10 ms.
        let wrapped = w
            .update(
                &sample(
                    10_000_000,
                    (3.1 + 0.1 - 2.0 * std::f64::consts::PI, 10.0),
                    (3.2, 10.0),
                    (0.0, 0.0),
                ),
                &p,
            )
            .unwrap();
        assert!(wrapped.from_encoders);
        assert!((wrapped.rear_left - 10.0 * p.wheel_radius).abs() < 1e-9);
        // A jump (reset) disagrees with the reported velocity: the velocity is used.
        let jump = w
            .update(
                &sample(20_000_000, (0.0, 10.0), (0.0, 10.0), (0.0, 0.0)),
                &p,
            )
            .unwrap();
        assert!(!jump.from_encoders);
        assert!((jump.rear_left - 10.0 * p.wheel_radius).abs() < 1e-12);
    }

    #[test]
    fn standstill_needs_every_source() {
        let p = Params::default();
        let mut w = WheelOdometry::default();
        w.update(&sample(0, (1.0, 0.0), (1.0, 0.0), (0.0, 0.0)), &p)
            .unwrap();
        let still = w
            .update(
                &sample(20_000_000, (1.0, 0.01), (1.0, -0.01), (0.0, 0.0)),
                &p,
            )
            .unwrap();
        assert!(still.standstill);
        assert_eq!(still.speed(), 0.0);
        // No new encoder tick, but the reported velocity says it creeps faster than standstill_speed.
        let creeping = w
            .update(&sample(40_000_000, (1.0, 0.5), (1.0, 0.5), (0.0, 0.0)), &p)
            .unwrap();
        assert!(!creeping.standstill);
    }

    #[test]
    fn missing_joints_are_errors() {
        let p = Params::default();
        let mut w = WheelOdometry::default();
        let mut s = sample(0, (1.0, 1.0), (1.0, 1.0), (0.0, 0.0));
        s.name[2] = "something_else".into();
        assert!(w.update(&s, &p).unwrap_err().contains(FRONT_LEFT_STEERING));
        let mut s = sample(0, (1.0, 1.0), (1.0, 1.0), (0.0, 0.0));
        s.velocity.clear();
        let mut fresh = WheelOdometry::default();
        assert!(fresh.update(&s, &p).unwrap_err().contains("rear_"));
    }

    #[test]
    fn each_front_wheel_gives_its_own_curvature() {
        let p = Params::default();
        let (l, r) = steering_angles(0.5, p.wheelbase, p.track);
        let ackermann = WheelReading {
            rear_left: 1.0,
            rear_right: 1.0,
            steer_left: l,
            steer_right: r,
            standstill: false,
            from_encoders: true,
        };
        let (kl, kr) = ackermann.steering_curvatures(p.wheelbase, p.track);
        assert!((kl - 0.5).abs() < 1e-12 && (kr - 0.5).abs() < 1e-12);
        // A stalled left servo at the left lock while the right wheel steers right: the mean looks straight.
        let stalled = WheelReading {
            steer_left: steering_angles(0.8, p.wheelbase, p.track).0,
            steer_right: steering_angles(-0.8, p.wheelbase, p.track).1,
            ..ackermann
        };
        let (kl, kr) = stalled.steering_curvatures(p.wheelbase, p.track);
        assert!((kl - kr).abs() > p.max_steering_mismatch);
        assert!(stalled.curvature(p.wheelbase, p.track).abs() < 0.05);
    }
}
