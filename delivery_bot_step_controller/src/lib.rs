//! Step controller (delivery_bot_core#19): drives exactly one grid step along the planned path and stops.
//!
//! The algorithms live here, free of ROS, so `cargo test` covers them. `main.rs` is the rclrs node around them
//! (`ExecuteStep` on `/execute_step`, `/drive_cmd_raw` out).

pub mod bicycle;
pub mod controller;
pub mod params;
pub mod profile;
pub mod reference;
pub mod steering;

pub use controller::{Command, Inputs, Outcome, Phase, Report, StepController};
pub use params::Params;
pub use reference::{PathError, Reference};
