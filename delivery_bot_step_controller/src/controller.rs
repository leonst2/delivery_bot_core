//! One step: pre-steer, drive along the reference path with the speed profile, stop, report.
//!
//! The controller is a pure state machine: [`StepController::update`] takes the current pose (in the path's frame),
//! the odometry pose and speed, and the time since the last call, and returns the command. The node calls it at the
//! control rate; the tests call it against a bicycle model. Same inputs, same commands.
//!
//! Continuous driving (delivery_bot_core#68): the executive sends the next step while the current one still drives,
//! as a replacing goal. [`StepController::continue_from`] then starts the new step at the current speed, without
//! pre-steering, so the robot doesn't stop between steps. Without a further step the profile brakes to 0 as usual.

use delivery_bot_geometry::{tracking_error, Pose2};

use crate::params::Params;
use crate::profile::{nominal_duration, speed_command, SpeedLimits};
use crate::reference::{PathError, Reference};
use crate::steering::{curvature_command, limit_steering, steering_for_curvature};

/// How far back from the last progress the closest-point search starts (the robot may roll back a little).
const SEARCH_BACK: f64 = 0.1;

/// How a step ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Succeeded,
    /// Cross-track error too large, or no pose / odometry for longer than `input_loss_timeout`.
    TrackingLost,
    Timeout,
    Cancelled,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Speed 0 until the steering reaches its start value.
    PreSteer,
    Drive,
    /// Speed 0 until the robot stands still; then the step ends with this outcome.
    Stop(Outcome),
    Done(Outcome),
}

/// Drive command for the Ackermann base: signed speed (m/s, + forward), steering angle (rad, + left).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Command {
    pub speed: f64,
    pub steering_angle: f64,
}

/// What the controller sees each cycle. `None` = missing or stale (the node decides).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Inputs {
    /// Robot (base_link) pose in the path's frame.
    pub pose: Option<Pose2>,
    /// Robot pose in the odometry frame (continuous), for the travelled distance.
    pub odom_pose: Option<Pose2>,
    /// Measured signed speed, m/s.
    pub speed: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Report {
    pub phase: Phase,
    /// Length the step should cover: min(step_size, path length).
    pub target: f64,
    /// Progress along the path (closest point).
    pub progress: f64,
    /// Odometry distance driven since the step started.
    pub travelled: f64,
    /// Last cross-track error, + = left of the path.
    pub cross_track: f64,
    /// RMS of the cross-track error over the drive phase.
    pub cross_track_rms: f64,
    pub elapsed: f64,
    pub timeout: f64,
}

pub struct StepController {
    params: Params,
    reference: Reference,
    target: f64,
    direction: f64,
    limits: SpeedLimits,
    timeout: f64,
    phase: Phase,
    steering: f64,
    speed: f64,
    elapsed: f64,
    stop_elapsed: f64,
    /// How long the pose or the odometry has been missing (0 while both are there).
    missing: f64,
    progress: f64,
    travelled: f64,
    last_odom: Option<Pose2>,
    cross_track: f64,
    cross_track_squares: f64,
    cross_track_samples: u32,
}

impl StepController {
    /// `steering`: the last steering command (the servo is still there). `max_speed` ≤ 0 uses `default_speed`.
    ///
    /// # Errors
    /// The path is unusable, or `step_size` isn't positive.
    pub fn new(
        params: &Params,
        poses: &[Pose2],
        step_size: f64,
        max_speed: f64,
        steering: f64,
    ) -> Result<Self, PathError> {
        if !(step_size.is_finite() && step_size > 0.0) {
            return Err(PathError::ZeroLength);
        }
        let reference = Reference::from_poses(poses)?;
        let target = step_size.min(reference.length());
        let direction = f64::from(reference.direction());
        let limit = if direction > 0.0 {
            params.max_speed_forward
        } else {
            params.max_speed_reverse
        };
        let requested = if max_speed.is_finite() && max_speed > 0.0 {
            max_speed
        } else {
            params.default_speed
        };
        let limits = SpeedLimits {
            max_speed: requested.min(limit),
            accel: params.max_accel,
            decel: params.max_decel,
            creep: params.creep_speed.min(requested.min(limit)),
            stop_lead: params.stop_lead,
        };
        let timeout =
            params.timeout_factor * nominal_duration(target, &limits) + params.timeout_extra;
        let max_angle = params.max_steering_angle();
        Ok(Self {
            params: params.clone(),
            reference,
            target,
            direction,
            limits,
            timeout,
            phase: Phase::PreSteer,
            steering: steering.clamp(-max_angle, max_angle),
            speed: 0.0,
            elapsed: 0.0,
            stop_elapsed: 0.0,
            missing: 0.0,
            progress: 0.0,
            travelled: 0.0,
            last_odom: None,
            cross_track: 0.0,
            cross_track_squares: 0.0,
            cross_track_samples: 0,
        })
    }

    /// Continues a moving robot: starts the drive phase at `speed` (signed, m/s; the replaced step's speed) instead
    /// of 0, without pre-steering. Does nothing when the robot is (nearly) still, moves against this step's
    /// direction, or the step has begun already: then the step starts from standstill as usual.
    pub fn continue_from(&mut self, speed: f64) {
        let along = self.direction * speed;
        if self.phase == Phase::PreSteer
            && self.elapsed == 0.0
            && along.is_finite()
            && along > self.params.stopped_speed
        {
            self.speed = along.min(self.limits.max_speed);
            self.phase = Phase::Drive;
        }
    }

    /// The signed speed of the last drive command; 0 outside the drive phase.
    #[must_use]
    pub fn commanded_speed(&self) -> f64 {
        if self.phase == Phase::Drive {
            self.direction * self.speed
        } else {
            0.0
        }
    }

    #[must_use]
    pub fn phase(&self) -> Phase {
        self.phase
    }

    #[must_use]
    pub fn is_done(&self) -> bool {
        matches!(self.phase, Phase::Done(_))
    }

    /// The last steering command.
    #[must_use]
    pub fn steering(&self) -> f64 {
        self.steering
    }

    #[must_use]
    pub fn reference(&self) -> &Reference {
        &self.reference
    }

    /// The closest point on the reference (the current progress) and the preview point `curvature_preview` ahead of
    /// it, where the feed-forward curvature is taken. For the debug visualization (delivery_bot_core#6).
    #[must_use]
    pub fn tracking_points(&self) -> (Pose2, Pose2) {
        let path = self.reference.path();
        let preview = (self.progress + self.params.curvature_preview).min(path.length());
        (path.pose_at(self.progress), path.pose_at(preview))
    }

    #[must_use]
    pub fn report(&self) -> Report {
        Report {
            phase: self.phase,
            target: self.target,
            progress: self.progress,
            travelled: self.travelled,
            cross_track: self.cross_track,
            cross_track_rms: if self.cross_track_samples == 0 {
                0.0
            } else {
                (self.cross_track_squares / f64::from(self.cross_track_samples)).sqrt()
            },
            elapsed: self.elapsed,
            timeout: self.timeout,
        }
    }

    /// Stops the robot and ends the step as cancelled (unless it has ended already).
    pub fn cancel(&mut self) {
        self.stop(Outcome::Cancelled);
    }

    fn stop(&mut self, outcome: Outcome) {
        if !matches!(self.phase, Phase::Done(_) | Phase::Stop(_)) {
            self.phase = Phase::Stop(outcome);
            self.stop_elapsed = 0.0;
        }
    }

    fn halted(&self) -> Command {
        Command {
            speed: 0.0,
            steering_angle: self.steering,
        }
    }

    /// One control cycle, `dt` seconds after the previous one.
    pub fn update(&mut self, inputs: &Inputs, dt: f64) -> Command {
        let dt = dt.max(0.0);
        if self.is_done() {
            return self.halted();
        }
        self.elapsed += dt;
        if let Some(odom) = inputs.odom_pose {
            if let Some(last) = self.last_odom {
                self.travelled += last.distance(&odom);
            }
            self.last_odom = Some(odom);
        }
        if let Some(pose) = inputs.pose {
            self.track(&pose);
        }

        if let Phase::Stop(outcome) = self.phase {
            return self.update_stop(outcome, inputs, dt);
        }
        if self.elapsed > self.timeout {
            self.stop(Outcome::Timeout);
            return self.update_stop(Outcome::Timeout, inputs, dt);
        }
        let (Some(pose), Some(_)) = (inputs.pose, inputs.speed) else {
            return self.update_without_inputs(inputs, dt);
        };
        self.missing = 0.0;
        if self.cross_track.abs() > self.params.max_cross_track_error {
            self.stop(Outcome::TrackingLost);
            return self.update_stop(Outcome::TrackingLost, inputs, dt);
        }

        let target_angle = self.steering_target(&pose);
        let max_angle = self.params.max_steering_angle();
        self.steering = limit_steering(
            self.steering,
            target_angle,
            max_angle,
            self.params.max_steering_rate,
            dt,
        );
        if self.phase == Phase::PreSteer {
            let gap = (target_angle.clamp(-max_angle, max_angle) - self.steering).abs();
            if gap > self.params.presteer_tolerance {
                return self.halted();
            }
            self.phase = Phase::Drive;
        }

        self.cross_track_squares += self.cross_track * self.cross_track;
        self.cross_track_samples += 1;
        self.speed = speed_command(self.speed, self.target - self.progress, &self.limits, dt);
        if self.speed == 0.0 {
            self.stop(Outcome::Succeeded);
            return self.update_stop(Outcome::Succeeded, inputs, dt);
        }
        Command {
            speed: self.direction * self.speed,
            steering_angle: self.steering,
        }
    }

    // A gap in the pose or odometry: brake along max_decel with the last steering (never speed up blind), and give
    // up only when the gap lasts longer than input_loss_timeout. The next cycle with inputs drives on.
    fn update_without_inputs(&mut self, inputs: &Inputs, dt: f64) -> Command {
        self.missing += dt;
        if self.missing > self.params.input_loss_timeout {
            self.stop(Outcome::TrackingLost);
            return self.update_stop(Outcome::TrackingLost, inputs, dt);
        }
        if self.phase != Phase::Drive {
            return self.halted();
        }
        self.speed = (self.speed - self.limits.decel * dt).max(0.0);
        Command {
            speed: self.direction * self.speed,
            steering_angle: self.steering,
        }
    }

    // Progress and cross-track error against the reference.
    fn track(&mut self, pose: &Pose2) {
        let error = tracking_error(
            self.reference.path(),
            pose,
            (self.progress - SEARCH_BACK).max(0.0),
            f64::INFINITY,
        );
        self.progress = error.s;
        self.cross_track = error.cross_track;
    }

    fn steering_target(&self, pose: &Pose2) -> f64 {
        let path = self.reference.path();
        let error = tracking_error(
            path,
            pose,
            (self.progress - SEARCH_BACK).max(0.0),
            f64::INFINITY,
        );
        let preview = (error.s + self.params.curvature_preview).min(path.length());
        let curvature = curvature_command(
            path.curvature_at(preview),
            error.cross_track,
            error.heading,
            self.direction,
            self.params.k_heading,
            self.params.k_cross_track,
        );
        steering_for_curvature(self.params.wheelbase, curvature)
    }

    fn update_stop(&mut self, outcome: Outcome, inputs: &Inputs, dt: f64) -> Command {
        self.speed = 0.0;
        self.stop_elapsed += dt;
        let stopped = inputs
            .speed
            .is_some_and(|v| v.abs() < self.params.stopped_speed);
        if stopped {
            // Stopped short of the end: drive on (creeping) while there is time.
            let short = self.target - self.progress > self.params.distance_tolerance;
            if outcome == Outcome::Succeeded
                && short
                && inputs.pose.is_some()
                && self.elapsed <= self.timeout
            {
                self.phase = Phase::Drive;
                return self.halted();
            }
            self.phase = Phase::Done(outcome);
        } else if self.stop_elapsed >= self.params.stop_timeout {
            // Never seen standing still (no odometry, or pushed): give up waiting.
            self.phase = Phase::Done(if outcome == Outcome::Succeeded {
                Outcome::TrackingLost
            } else {
                outcome
            });
        }
        self.halted()
    }
}
