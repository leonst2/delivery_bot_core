//! The reference path of a step: the goal's poses turned back into constant-curvature segments.
//!
//! The planner's paths are arcs and straights sampled every 5 cm with the yaw along the robot heading. Between two
//! poses the heading turns by Δyaw over an arc whose chord is the distance between them, so each interval becomes one
//! segment with curvature Δyaw / arc length. On the planner's paths that rebuilds the arcs exactly (up to rounding),
//! and the geometry crate's exact closest-point and tracking-error functions work on the result.

use std::fmt;

use delivery_bot_geometry::{angle_diff, Path, Pose2, Segment};

/// Poses closer than this are duplicates (e.g. the cusp marker) and skipped.
const SAME_POSE: f64 = 1e-6;
/// The rebuilt path must pass every pose within this, or the yaws don't fit the positions.
const MAX_DEVIATION: f64 = 0.02;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PathError {
    /// Fewer than two poses.
    TooFewPoses,
    /// A coordinate or yaw is NaN or infinite.
    NotFinite,
    /// The path changes direction; a step never crosses a cusp.
    Cusp,
    /// The yaws don't match the motion between the poses (e.g. sideways).
    InconsistentHeading,
    /// All poses are the same point, or the step size is not positive.
    ZeroLength,
}

impl fmt::Display for PathError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            PathError::TooFewPoses => "the path has fewer than two poses",
            PathError::NotFinite => "the path has a NaN or infinite value",
            PathError::Cusp => "the path changes direction (a step must not cross a cusp)",
            PathError::InconsistentHeading => "the path's yaws don't match its motion",
            PathError::ZeroLength => "the path or the step size has zero length",
        })
    }
}

impl std::error::Error for PathError {}

// sin(u) / u, with the series near 0.
fn sinc(u: f64) -> f64 {
    if u.abs() < 1e-4 {
        1.0 - u * u / 6.0
    } else {
        u.sin() / u
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Reference {
    path: Path,
    direction: i32,
}

impl Reference {
    /// # Errors
    /// See [`PathError`].
    pub fn from_poses(poses: &[Pose2]) -> Result<Self, PathError> {
        if poses.len() < 2 {
            return Err(PathError::TooFewPoses);
        }
        if poses
            .iter()
            .any(|p| !(p.x.is_finite() && p.y.is_finite() && p.yaw.is_finite()))
        {
            return Err(PathError::NotFinite);
        }
        let mut segments = Vec::with_capacity(poses.len() - 1);
        let mut ends = Vec::with_capacity(poses.len() - 1);
        let mut direction = 0;
        for pair in poses.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let chord = a.distance(&b);
            if chord < SAME_POSE {
                continue;
            }
            let turn = angle_diff(b.yaw, a.yaw);
            let mean = a.yaw + 0.5 * turn;
            let along = (b.x - a.x) * mean.cos() + (b.y - a.y) * mean.sin();
            let dir = if along >= 0.0 { 1 } else { -1 };
            if direction == 0 {
                direction = dir;
            } else if dir != direction {
                return Err(PathError::Cusp);
            }
            let length = f64::from(dir) * chord / sinc(0.5 * turn);
            segments.push(Segment::new(turn / length, length));
            ends.push(b);
        }
        if segments.is_empty() {
            return Err(PathError::ZeroLength);
        }
        let path = Path::new(poses[0], segments);
        // Path::new drops nothing here (every length >= 1e-6), so segment i ends at ends[i].
        let fits = ends
            .iter()
            .enumerate()
            .all(|(i, end)| path.segment_start_pose(i + 1).distance(end) <= MAX_DEVIATION);
        if !fits {
            return Err(PathError::InconsistentHeading);
        }
        Ok(Self { path, direction })
    }

    #[must_use]
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// +1 forward, -1 reverse.
    #[must_use]
    pub fn direction(&self) -> i32 {
        self.direction
    }

    #[must_use]
    pub fn length(&self) -> f64 {
        self.path.length()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use delivery_bot_geometry::advance;

    /// Poses every `spacing` along a constant-curvature run (signed length: < 0 = reverse).
    pub fn sample(start: Pose2, curvature: f64, length: f64, spacing: f64) -> Vec<Pose2> {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n = (length.abs() / spacing).ceil() as usize;
        (0..=n)
            .map(|i| {
                #[allow(clippy::cast_precision_loss)]
                let t = i as f64 / n as f64;
                advance(&start, curvature, t * length)
            })
            .collect()
    }

    #[test]
    fn rebuilds_arcs_and_straights() {
        let start = Pose2::new(1.0, 2.0, 0.3);
        for (curvature, length) in [
            (0.0, 1.0),
            (0.5, 0.5),
            (-0.8, 0.7),
            (0.5, -0.5),
            (0.0, -0.3),
        ] {
            let poses = sample(start, curvature, length, 0.05);
            let r = Reference::from_poses(&poses).unwrap();
            assert_eq!(r.direction(), if length < 0.0 { -1 } else { 1 });
            assert!(
                (r.length() - length.abs()).abs() < 1e-9,
                "{curvature} {length}"
            );
            let end = advance(&start, curvature, length);
            assert!(r.path().end().distance(&end) < 1e-9);
            assert!((r.path().curvature_at(0.1) - curvature).abs() < 1e-9);
        }
    }

    #[test]
    fn skips_duplicates_and_rejects_bad_paths() {
        let mut poses = sample(Pose2::default(), 0.0, 0.5, 0.05);
        poses.push(*poses.last().unwrap());
        assert!(Reference::from_poses(&poses).is_ok());

        assert_eq!(
            Reference::from_poses(&poses[..1]),
            Err(PathError::TooFewPoses)
        );
        assert_eq!(
            Reference::from_poses(&[Pose2::default(), Pose2::default()]),
            Err(PathError::ZeroLength)
        );
        let mut nan = poses.clone();
        nan[3].yaw = f64::NAN;
        assert_eq!(Reference::from_poses(&nan), Err(PathError::NotFinite));

        // Forward 0.3 m, then back: a cusp.
        let mut cusp = sample(Pose2::default(), 0.0, 0.3, 0.05);
        cusp.extend(
            sample(*cusp.last().unwrap(), 0.0, -0.3, 0.05)
                .into_iter()
                .skip(1),
        );
        assert_eq!(Reference::from_poses(&cusp), Err(PathError::Cusp));

        // Moving along +x while facing +y.
        let sideways: Vec<Pose2> = (0..10)
            .map(|i| Pose2::new(0.05 * f64::from(i), 0.0, std::f64::consts::FRAC_PI_2))
            .collect();
        assert_eq!(
            Reference::from_poses(&sideways),
            Err(PathError::InconsistentHeading)
        );
    }

    #[test]
    fn rejects_a_step_into_the_route_guide() {
        // delivery_bot_core#84 (Spawn_East -> Goal_West, Augsburg): the planner's kinematic part ends at the subgoal
        // poses[5]; the route guide after it has no kinematics (it moves along pi, its yaw is 2.86 rad). A step
        // across is refused; the kinematic part alone passes.
        let poses = [
            Pose2::new(110.597296, -20.772243, 2.808401),
            Pose2::new(110.550068, -20.755898, 2.808401),
            Pose2::new(110.502840, -20.739552, 2.808401),
            Pose2::new(110.455612, -20.723207, 2.808401),
            Pose2::new(110.408340, -20.706993, 2.823312),
            Pose2::new(110.360573, -20.692307, 2.863293),
            Pose2::new(110.310573, -20.692307, 2.863293),
            Pose2::new(110.260573, -20.692307, 2.863293),
            Pose2::new(110.210573, -20.692307, 2.863293),
            Pose2::new(110.160573, -20.692307, 2.863293),
            Pose2::new(110.110573, -20.692307, 2.863293),
        ];
        assert!(Reference::from_poses(&poses[..6]).is_ok());
        assert_eq!(
            Reference::from_poses(&poses),
            Err(PathError::InconsistentHeading)
        );
    }
}
