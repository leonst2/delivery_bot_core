//! Beam selection and the likelihood-field beam model.

use delivery_bot_geometry::Pose2;

use crate::field::LikelihoodField;

/// A LaserScan without ROS types.
pub struct Scan<'a> {
    pub angle_min: f64,
    pub angle_increment: f64,
    pub range_min: f64,
    pub range_max: f64,
    pub ranges: &'a [f32],
}

/// Endpoints in `base_link` of up to `count` beams, spread evenly over the valid beams (finite, inside
/// [range_min, range_max) and not longer than `max_range`; a beam at range_max hit nothing). `laser` is the pose of the
/// scanner in `base_link`. Deterministic: the same scan gives the same beams.
#[must_use]
pub fn scan_points(scan: &Scan, laser: &Pose2, count: usize, max_range: f64) -> Vec<(f64, f64)> {
    let limit = scan.range_max.min(max_range);
    let valid: Vec<usize> = scan
        .ranges
        .iter()
        .enumerate()
        .filter(|&(_, &r)| {
            let r = f64::from(r);
            r.is_finite() && r >= scan.range_min && r < limit && r < scan.range_max
        })
        .map(|(i, _)| i)
        .collect();
    let take = count.min(valid.len());
    (0..take)
        .map(|k| {
            let i = valid[k * valid.len() / take];
            let r = f64::from(scan.ranges[i]);
            #[allow(clippy::cast_precision_loss)]
            let angle = scan.angle_min + i as f64 * scan.angle_increment;
            laser.transform((r * angle.cos(), r * angle.sin()))
        })
        .collect()
}

/// Every `points.len() / count`-th point (at most `count`), for a cheaper score.
#[must_use]
pub fn subset(points: &[(f64, f64)], count: usize) -> Vec<(f64, f64)> {
    let take = count.min(points.len());
    (0..take).map(|k| points[k * points.len() / take]).collect()
}

/// Sum of the beams' log-likelihoods for a robot at `pose`.
#[must_use]
pub fn log_likelihood(field: &LikelihoodField, pose: &Pose2, points: &[(f64, f64)]) -> f64 {
    let (s, c) = pose.yaw.sin_cos();
    let mut sum = 0f32;
    for &(bx, by) in points {
        sum += field.log_p(pose.x + c * bx - s * by, pose.y + s * bx + c * by);
    }
    f64::from(sum)
}

/// The same with the blurred field (coarse relocalization pass); `(sin, cos)` of the heading are passed in.
#[must_use]
pub fn log_likelihood_coarse(
    field: &LikelihoodField,
    x: f64,
    y: f64,
    sin_cos: (f64, f64),
    points: &[(f64, f64)],
) -> f32 {
    let (s, c) = sin_cos;
    let mut sum = 0f32;
    for &(bx, by) in points {
        sum += field.log_p_coarse(x + c * bx - s * by, y + s * bx + c * by);
    }
    sum
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::field::OccupancyMap;
    use crate::params::Params;

    #[test]
    fn selects_valid_beams_evenly() {
        let mut ranges = vec![5.0f32; 360];
        ranges[0] = f32::NAN;
        ranges[1] = f32::INFINITY;
        ranges[2] = 0.05; // below range_min
        ranges[3] = 12.0; // at range_max: no hit
        let scan = Scan {
            angle_min: -std::f64::consts::PI,
            angle_increment: 1f64.to_radians(),
            range_min: 0.1,
            range_max: 12.0,
            ranges: &ranges,
        };
        let laser = Pose2::new(0.455, 0.0, 0.0);
        let points = scan_points(&scan, &laser, 60, 12.0);
        assert_eq!(points.len(), 60);
        for &(x, y) in &points {
            assert!((((x - 0.455).powi(2) + y * y).sqrt() - 5.0).abs() < 1e-5);
        }
        // max_range cuts long beams.
        assert!(scan_points(&scan, &laser, 60, 4.0).is_empty());
        // The first valid beam is index 4 (angle -176 degrees).
        let first = points[0];
        let angle = (first.1).atan2(first.0 - 0.455).to_degrees();
        assert!((angle + 176.0).abs() < 1e-6, "{angle}");
        assert_eq!(scan_points(&scan, &laser, 1000, 12.0).len(), 356);
    }

    #[test]
    fn true_pose_scores_best() {
        // A 6 m x 4 m room at 0.05 m.
        let (w, h) = (120, 80);
        let mut data = vec![0i8; w * h];
        for x in 0..w {
            data[x] = 100;
            data[(h - 1) * w + x] = 100;
        }
        for y in 0..h {
            data[y * w] = 100;
            data[y * w + w - 1] = 100;
        }
        let map = OccupancyMap {
            width: w,
            height: h,
            resolution: 0.05,
            origin: Pose2::new(0.0, 0.0, 0.0),
            data,
        };
        let field = LikelihoodField::new(&map, &Params::default()).unwrap();
        // Robot at (2, 1.5) facing +x: walls at x = 0.025 / 5.975 and y = 0.025 / 3.975.
        let truth = Pose2::new(2.0, 1.5, 0.0);
        let points = [(3.975, 0.0), (-1.975, 0.0), (0.0, 2.475), (0.0, -1.475)];
        let best = log_likelihood(&field, &truth, &points);
        for wrong in [
            Pose2::new(2.2, 1.5, 0.0),
            Pose2::new(2.0, 1.7, 0.0),
            Pose2::new(2.0, 1.5, 0.5),
        ] {
            assert!(log_likelihood(&field, &wrong, &points) < best);
        }
        assert_eq!(subset(&points, 2), vec![points[0], points[2]]);
    }
}
