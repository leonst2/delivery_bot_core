//! When the filter updates: after the robot has moved more than `update_min_d` or turned more than `update_min_a`
//! since the last update (odometry), and once per HALT of the grid-step loop, with the first scan stamped at or after
//! the HALT.

use delivery_bot_geometry::angle_diff;
use delivery_bot_geometry::Pose2;

pub struct UpdateGate {
    min_distance: f64,
    min_angle: f64,
    /// Odometry pose (odom → base_link) at the last update.
    last: Option<Pose2>,
    /// Stamp of a HALT that still waits for its update.
    halt: Option<i64>,
}

impl UpdateGate {
    #[must_use]
    pub fn new(min_distance: f64, min_angle: f64) -> Self {
        Self {
            min_distance,
            min_angle,
            last: None,
            halt: None,
        }
    }

    /// The grid-step loop entered HALT at `stamp`.
    pub fn request_halt(&mut self, stamp: i64) {
        self.halt = Some(stamp);
    }

    /// The odometry pose of the last update (the start of the next prediction).
    #[must_use]
    pub fn last(&self) -> Option<Pose2> {
        self.last
    }

    /// Whether a scan stamped `stamp`, taken at odometry pose `odom`, should update the filter.
    #[must_use]
    pub fn due(&self, odom: &Pose2, stamp: i64) -> bool {
        let Some(last) = self.last else {
            return true;
        };
        let moved = (odom.x - last.x).hypot(odom.y - last.y) > self.min_distance;
        let turned = angle_diff(odom.yaw, last.yaw).abs() > self.min_angle;
        moved || turned || self.halt.is_some_and(|halt| stamp >= halt)
    }

    /// The filter updated with a scan stamped `stamp` at odometry pose `odom`.
    pub fn done(&mut self, odom: Pose2, stamp: i64) {
        self.last = Some(odom);
        if self.halt.is_some_and(|halt| stamp >= halt) {
            self.halt = None;
        }
    }

    /// Forget the odometry reference (odometry restarted, e.g. after /sim/reset). The next scan updates.
    pub fn reset(&mut self) {
        self.last = None;
        self.halt = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: i64 = 1_000_000_000;

    #[test]
    fn thresholds() {
        let mut gate = UpdateGate::new(0.1, 5f64.to_radians());
        let origin = Pose2::new(0.0, 0.0, 0.0);
        assert!(gate.due(&origin, 0));
        gate.done(origin, 0);
        assert!(!gate.due(&Pose2::new(0.09, 0.0, 0.0), S));
        assert!(gate.due(&Pose2::new(0.0, 0.11, 0.0), S));
        assert!(!gate.due(&Pose2::new(0.0, 0.0, 4f64.to_radians()), S));
        assert!(gate.due(&Pose2::new(0.0, 0.0, -6f64.to_radians()), S));
        // Measured from the last update, not accumulated per scan.
        gate.done(Pose2::new(0.05, 0.0, 0.0), S);
        assert!(!gate.due(&Pose2::new(0.14, 0.0, 0.0), 2 * S));
        assert_eq!(gate.last(), Some(Pose2::new(0.05, 0.0, 0.0)));
    }

    #[test]
    fn one_update_per_halt() {
        let mut gate = UpdateGate::new(0.1, 0.1);
        let p = Pose2::new(1.0, 1.0, 0.0);
        gate.done(p, 0);
        gate.request_halt(5 * S);
        // A scan from before the HALT doesn't serve it.
        assert!(!gate.due(&p, 4 * S));
        gate.done(p, 4 * S);
        assert!(gate.due(&p, 5 * S));
        gate.done(p, 5 * S);
        assert!(!gate.due(&p, 6 * S));
    }

    #[test]
    fn reset_updates_next() {
        let mut gate = UpdateGate::new(0.1, 0.1);
        gate.done(Pose2::new(3.0, 0.0, 0.0), 10 * S);
        gate.request_halt(20 * S);
        gate.reset();
        assert_eq!(gate.last(), None);
        assert!(gate.due(&Pose2::new(0.0, 0.0, 0.0), 0));
        gate.done(Pose2::new(0.0, 0.0, 0.0), 0);
        assert!(!gate.due(&Pose2::new(0.0, 0.0, 0.0), 30 * S));
    }
}
