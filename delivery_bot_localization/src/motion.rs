//! Odometry-based sampling motion model (Thrun et al., Probabilistic Robotics, sample_motion_model_odometry): the
//! odometry motion between two updates is split into rotation, translation, rotation, and each particle moves by a
//! noisy copy of it.

use delivery_bot_geometry::Pose2;
use delivery_bot_geometry::{angle_diff, normalize_angle, PI};

use crate::params::Params;
use crate::rng::Rng;

/// Rotation, translation, rotation. The translation is negative when the robot reversed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OdometryDelta {
    pub rot1: f64,
    pub trans: f64,
    pub rot2: f64,
}

/// m, below this the motion counts as a pure rotation (the direction of a tiny translation is noise).
const MIN_TRANS: f64 = 1e-4;

impl OdometryDelta {
    #[must_use]
    pub fn between(from: &Pose2, to: &Pose2) -> Self {
        let (dx, dy) = (to.x - from.x, to.y - from.y);
        let mut trans = dx.hypot(dy);
        let mut rot1 = if trans < MIN_TRANS {
            0.0
        } else {
            angle_diff(dy.atan2(dx), from.yaw)
        };
        // Reversing: drive backwards along the heading instead of turning around first.
        if rot1.abs() > 0.5 * PI {
            rot1 = normalize_angle(rot1 - PI);
            trans = -trans;
        }
        let rot2 = normalize_angle(angle_diff(to.yaw, from.yaw) - rot1);
        Self { rot1, trans, rot2 }
    }

    #[must_use]
    pub fn is_zero(&self) -> bool {
        self.rot1 == 0.0 && self.trans == 0.0 && self.rot2 == 0.0
    }

    /// The pose reached from `pose` by this motion, without noise.
    #[must_use]
    pub fn apply(&self, pose: &Pose2) -> Pose2 {
        let heading = pose.yaw + self.rot1;
        Pose2::new(
            pose.x + self.trans * heading.cos(),
            pose.y + self.trans * heading.sin(),
            normalize_angle(heading + self.rot2),
        )
    }

    /// A noisy copy of the motion.
    pub fn sample(&self, params: &Params, rng: &mut Rng) -> Self {
        let trans = self.trans.abs();
        let rot1_std = params.alpha_rot_rot * self.rot1.abs() + params.alpha_rot_trans * trans;
        let trans_std = params.alpha_trans_trans * trans
            + params.alpha_trans_rot * (self.rot1.abs() + self.rot2.abs());
        let rot2_std = params.alpha_rot_rot * self.rot2.abs() + params.alpha_rot_trans * trans;
        Self {
            rot1: self.rot1 + rng.normal(rot1_std),
            trans: self.trans + rng.normal(trans_std),
            rot2: self.rot2 + rng.normal(rot2_std),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: &Pose2, b: &Pose2) -> bool {
        (a.x - b.x).abs() < 1e-9
            && (a.y - b.y).abs() < 1e-9
            && angle_diff(a.yaw, b.yaw).abs() < 1e-9
    }

    #[test]
    fn noiseless_delta_reproduces_the_motion() {
        let cases = [
            (Pose2::new(0.0, 0.0, 0.0), Pose2::new(1.0, 0.0, 0.0)),
            (Pose2::new(1.0, 2.0, 0.5), Pose2::new(1.5, 2.4, 0.9)),
            (Pose2::new(-3.0, 1.0, 3.0), Pose2::new(-3.0, 1.0, -3.0)),
            (Pose2::new(0.0, 0.0, 0.3), Pose2::new(-0.4, -0.1, 0.25)),
        ];
        for (from, to) in cases {
            let delta = OdometryDelta::between(&from, &to);
            assert!(
                close(&delta.apply(&from), &to),
                "{from:?} -> {to:?}: {delta:?}"
            );
            // The same motion applied elsewhere is the same relative motion.
            let other = Pose2::new(5.0, -2.0, 1.2);
            let moved = delta.apply(&other);
            assert!(close(&(other.inverse() * moved), &(from.inverse() * to)));
        }
    }

    #[test]
    fn reversing_is_a_negative_translation() {
        let from = Pose2::new(0.0, 0.0, 0.0);
        let delta = OdometryDelta::between(&from, &Pose2::new(-0.2, 0.0, 0.0));
        assert!((delta.trans + 0.2).abs() < 1e-12);
        assert!(delta.rot1.abs() < 1e-12 && delta.rot2.abs() < 1e-12);
    }

    #[test]
    fn zero_motion_has_no_noise() {
        let p = Pose2::new(1.0, 1.0, 1.0);
        let delta = OdometryDelta::between(&p, &p);
        assert!(delta.is_zero());
        let mut rng = Rng::new(0);
        assert!(delta.sample(&Params::default(), &mut rng).is_zero());
    }

    #[test]
    fn noise_grows_with_the_distance() {
        let params = Params::default();
        let mut rng = Rng::new(5);
        let spread = |trans: f64, rng: &mut Rng| {
            let delta = OdometryDelta {
                rot1: 0.0,
                trans,
                rot2: 0.0,
            };
            let n = 2000;
            let sq: f64 = (0..n)
                .map(|_| (delta.sample(&params, rng).trans - trans).powi(2))
                .sum();
            (sq / f64::from(n)).sqrt()
        };
        let short = spread(0.1, &mut rng);
        let long = spread(1.0, &mut rng);
        assert!((short - 0.005).abs() < 0.001, "{short}");
        assert!((long - 0.05).abs() < 0.005, "{long}");
    }
}
