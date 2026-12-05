//! Wheel and IMU odometry with its own EKF (delivery_bot_core#7).
//!
//! The algorithms live here, free of ROS, so `cargo test` covers them. `main.rs` is the rclrs node around them.

pub mod ekf;
pub mod fusion;
pub mod kinematics;
pub mod params;

#[cfg(test)]
mod replay;
#[cfg(test)]
mod scenarios;
#[cfg(test)]
mod synth;

pub use fusion::{Estimate, ImuSample, Odometry};
pub use kinematics::JointSample;
pub use params::Params;
