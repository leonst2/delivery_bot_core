//! Controller parameters. The node reads them from ROS parameters with these defaults.

/// Vehicle limits, gains and thresholds of the step controller. Units: m, s, rad.
#[derive(Clone, Debug, PartialEq)]
pub struct Params {
    /// Rear axle to front axle (URDF).
    pub wheelbase: f64,
    /// At the rear-axle centre; sets the steering limit atan(wheelbase / min_turning_radius) = 21.4°.
    pub min_turning_radius: f64,
    /// Steering servo slew rate, rad/s.
    pub max_steering_rate: f64,
    /// m/s.
    pub max_speed_forward: f64,
    /// m/s, magnitude.
    pub max_speed_reverse: f64,
    /// Used when the goal's `max_speed` is 0 (or not a positive number), m/s.
    pub default_speed: f64,
    /// m/s².
    pub max_accel: f64,
    /// m/s², the braking curve towards the end of the step.
    pub max_decel: f64,
    /// Heading-error gain, 1/m.
    pub k_heading: f64,
    /// Cross-track-error gain, 1/m².
    pub k_cross_track: f64,
    /// The feed-forward curvature is taken this far ahead of the closest point (steering lag).
    pub curvature_preview: f64,
    /// Lowest speed before the end of the step, so the robot doesn't stall short of it, m/s.
    pub creep_speed: f64,
    /// The speed command drops to 0 when this much of the step is left (compensates the stopping lag).
    pub stop_lead: f64,
    /// A step is done when the progress along the path is within this of the step length.
    pub distance_tolerance: f64,
    /// |v| below this counts as stopped, m/s.
    pub stopped_speed: f64,
    /// Before moving, the steering is first brought this close to the start value, rad.
    pub presteer_tolerance: f64,
    /// Larger cross-track error aborts the step.
    pub max_cross_track_error: f64,
    /// Pose or odometry older than this counts as missing, s (checked by the node).
    pub stale_timeout: f64,
    /// Missing pose or odometry for longer than this aborts the step (tracking lost), s. Shorter gaps brake along
    /// `max_decel` and drive on when the inputs are back: the simulation delivers `/clock` in bursts ahead of the
    /// transforms, so single stale cycles are normal there.
    pub input_loss_timeout: f64,
    /// Step timeout = timeout_factor × nominal duration + timeout_extra.
    pub timeout_factor: f64,
    /// s.
    pub timeout_extra: f64,
    /// After this long in the stop phase without standing still, the step ends anyway, s.
    pub stop_timeout: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            wheelbase: 0.49,
            min_turning_radius: 1.25,
            max_steering_rate: 7.0,
            max_speed_forward: 2.0,
            max_speed_reverse: 0.6,
            default_speed: 0.5,
            max_accel: 0.5,
            max_decel: 0.5,
            k_heading: 3.0,
            k_cross_track: 4.0,
            curvature_preview: 0.05,
            creep_speed: 0.05,
            stop_lead: 0.0,
            distance_tolerance: 0.05,
            stopped_speed: 0.02,
            presteer_tolerance: 0.01,
            max_cross_track_error: 0.3,
            stale_timeout: 0.2,
            input_loss_timeout: 0.5,
            timeout_factor: 2.0,
            timeout_extra: 2.0,
            stop_timeout: 2.0,
        }
    }
}

impl Params {
    /// The steering limit, rad.
    #[must_use]
    pub fn max_steering_angle(&self) -> f64 {
        (self.wheelbase / self.min_turning_radius).atan()
    }

    /// # Errors
    /// Names the first parameter outside its valid range.
    pub fn validate(&self) -> Result<(), String> {
        let positive = [
            ("wheelbase", self.wheelbase),
            ("min_turning_radius", self.min_turning_radius),
            ("max_steering_rate", self.max_steering_rate),
            ("max_speed_forward", self.max_speed_forward),
            ("max_speed_reverse", self.max_speed_reverse),
            ("default_speed", self.default_speed),
            ("max_accel", self.max_accel),
            ("max_decel", self.max_decel),
            ("creep_speed", self.creep_speed),
            ("distance_tolerance", self.distance_tolerance),
            ("stopped_speed", self.stopped_speed),
            ("presteer_tolerance", self.presteer_tolerance),
            ("max_cross_track_error", self.max_cross_track_error),
            ("stale_timeout", self.stale_timeout),
            ("input_loss_timeout", self.input_loss_timeout),
            ("timeout_factor", self.timeout_factor),
            ("stop_timeout", self.stop_timeout),
        ];
        let non_negative = [
            ("k_heading", self.k_heading),
            ("k_cross_track", self.k_cross_track),
            ("curvature_preview", self.curvature_preview),
            ("stop_lead", self.stop_lead),
            ("timeout_extra", self.timeout_extra),
        ];
        for (name, value) in positive {
            if !(value.is_finite() && value > 0.0) {
                return Err(format!("{name} must be > 0, got {value}"));
            }
        }
        for (name, value) in non_negative {
            if !(value.is_finite() && value >= 0.0) {
                return Err(format!("{name} must be >= 0, got {value}"));
            }
        }
        if self.stop_lead >= self.distance_tolerance {
            return Err(format!(
                "stop_lead ({}) must be smaller than distance_tolerance ({})",
                self.stop_lead, self.distance_tolerance
            ));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_are_valid_and_match_the_robot() {
        let p = Params::default();
        assert!(p.validate().is_ok());
        assert!((p.max_steering_angle().to_degrees() - 21.4).abs() < 0.05);
    }

    #[test]
    fn invalid_values_are_named() {
        let p = Params {
            max_accel: 0.0,
            ..Params::default()
        };
        assert!(p.validate().unwrap_err().contains("max_accel"));
        let p = Params {
            k_heading: f64::NAN,
            ..Params::default()
        };
        assert!(p.validate().unwrap_err().contains("k_heading"));
        let p = Params {
            stop_lead: 0.05,
            ..Params::default()
        };
        assert!(p.validate().unwrap_err().contains("stop_lead"));
        let p = Params {
            input_loss_timeout: 0.0,
            ..Params::default()
        };
        assert!(p.validate().unwrap_err().contains("input_loss_timeout"));
    }
}
