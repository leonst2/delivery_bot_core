//! Particle-filter localization against the static map (delivery_bot_core#8).
//!
//! The algorithms live here, free of ROS, so `cargo test` covers them. `main.rs` is the rclrs node around them.

pub mod field;
pub mod filter;
pub mod gate;
pub mod motion;
pub mod params;
pub mod rng;
pub mod runtime;
pub mod sensor;

#[cfg(test)]
mod scenarios;
#[cfg(test)]
mod synth;

use delivery_bot_geometry::Pose2;

pub use field::{LikelihoodField, OccupancyMap};
pub use filter::{Estimate, Mcl, Particle, UpdateReport};
pub use gate::UpdateGate;
pub use params::Params;

/// map → odom from the robot's pose in the map (map → base_link) and the odometry pose (odom → base_link) at the
/// same time.
#[must_use]
pub fn map_to_odom(map_base: &Pose2, odom_base: &Pose2) -> Pose2 {
    *map_base * odom_base.inverse()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn map_to_odom_composes_back() {
        // Robot at map (5, 3) facing +y; odometry says it drove 2 m straight ahead from its origin.
        let map_base = Pose2::new(5.0, 3.0, std::f64::consts::FRAC_PI_2);
        let odom_base = Pose2::new(2.0, 0.0, 0.0);
        let m2o = map_to_odom(&map_base, &odom_base);
        assert!((m2o.x - 5.0).abs() < 1e-12 && (m2o.y - 1.0).abs() < 1e-12);
        let back = m2o * odom_base;
        assert!(back.distance(&map_base) < 1e-12);
    }
}
