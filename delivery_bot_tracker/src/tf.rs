//! The shared planar TF buffer (`delivery_bot_geometry::TfBuffer`) with the tracker's own `Pose2` at its boundary.

use delivery_bot_geometry as shared;

use crate::geometry::Pose2;

pub struct TfBuffer(shared::TfBuffer);

fn to_shared(pose: Pose2) -> shared::Pose2 {
    shared::Pose2::new(pose.x, pose.y, pose.yaw)
}

impl TfBuffer {
    /// `history_ns`: how much history to keep per frame. `tolerance_ns`: how far a lookup may lie outside the stored
    /// samples and still use the nearest one (e.g. map → odom from localization lags behind odom → base_link).
    pub fn new(history_ns: i64, tolerance_ns: i64) -> Self {
        Self(shared::TfBuffer::new(history_ns, tolerance_ns))
    }

    pub fn clear(&mut self) {
        self.0.clear();
    }

    /// Stores T_parent_child at `stamp`. Static transforms hold for every stamp.
    pub fn insert(&mut self, parent: &str, child: &str, stamp: i64, pose: Pose2, is_static: bool) {
        self.0
            .insert(parent, child, stamp, to_shared(pose), is_static);
    }

    /// T_target_source at `stamp`, following parents from `source` up to `target`.
    pub fn lookup(&self, target: &str, source: &str, stamp: i64) -> Result<Pose2, String> {
        let pose = self.0.lookup(target, source, stamp)?;
        Ok(Pose2::new(pose.x, pose.y, pose.yaw))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: i64 = 1_000_000_000;

    // The buffer itself is tested in delivery_bot_geometry; this only checks the conversion at the boundary.
    #[test]
    fn converts_poses_both_ways() {
        let mut tf = TfBuffer::new(2 * S, S / 5);
        tf.insert(
            "map",
            "odom",
            10 * S,
            Pose2::new(10.0, 0.0, std::f64::consts::FRAC_PI_2),
            false,
        );
        tf.insert(
            "odom",
            "base_link",
            10 * S,
            Pose2::new(1.0, 0.0, 0.0),
            false,
        );
        let pose = tf.lookup("map", "base_link", 10 * S).unwrap();
        assert!((pose.x - 10.0).abs() < 1e-9 && (pose.y - 1.0).abs() < 1e-9);
        assert!((pose.yaw - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        tf.clear();
        assert!(tf.lookup("map", "base_link", 10 * S).is_err());
    }
}
