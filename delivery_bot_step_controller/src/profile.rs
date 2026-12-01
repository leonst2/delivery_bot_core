//! Trapezoidal speed profile over the remaining distance of a step.

/// Limits of one step's speed profile (magnitudes).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpeedLimits {
    pub max_speed: f64,
    pub accel: f64,
    pub decel: f64,
    pub creep: f64,
    pub stop_lead: f64,
}

/// The next speed command (≥ 0): ramps up from `previous` with `accel`, stays under the braking curve
/// sqrt(2 · decel · (remaining − stop_lead)) but not below `creep`, and is 0 once `remaining ≤ stop_lead`.
#[must_use]
pub fn speed_command(previous: f64, remaining: f64, limits: &SpeedLimits, dt: f64) -> f64 {
    if remaining <= limits.stop_lead {
        return 0.0;
    }
    let braking = (2.0 * limits.decel * (remaining - limits.stop_lead)).sqrt();
    limits
        .max_speed
        .min(previous + limits.accel * dt)
        .min(braking.max(limits.creep))
        .max(0.0)
}

/// Rough duration of a step of `length` with these limits (accelerate, cruise, brake), s.
#[must_use]
pub fn nominal_duration(length: f64, limits: &SpeedLimits) -> f64 {
    let ramp_up = limits.max_speed * limits.max_speed / (2.0 * limits.accel);
    let ramp_down = limits.max_speed * limits.max_speed / (2.0 * limits.decel);
    if ramp_up + ramp_down <= length {
        limits.max_speed / limits.accel
            + limits.max_speed / limits.decel
            + (length - ramp_up - ramp_down) / limits.max_speed
    } else {
        // Triangle: peak speed v with v²/2a + v²/2d = length.
        let peak = (2.0 * length / (1.0 / limits.accel + 1.0 / limits.decel)).sqrt();
        peak / limits.accel + peak / limits.decel
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMITS: SpeedLimits = SpeedLimits {
        max_speed: 1.0,
        accel: 0.5,
        decel: 0.5,
        creep: 0.05,
        stop_lead: 0.0,
    };

    #[test]
    fn ramps_cruises_and_brakes() {
        let dt = 0.02;
        assert!((speed_command(0.0, 10.0, &LIMITS, dt) - 0.01).abs() < 1e-12);
        assert_eq!(speed_command(1.0, 10.0, &LIMITS, dt), 1.0);
        // Braking curve: 0.25 m left → sqrt(0.25) = 0.5 m/s.
        assert!((speed_command(1.0, 0.25, &LIMITS, dt) - 0.5).abs() < 1e-12);
        // Creep near the end, zero at it.
        assert_eq!(speed_command(0.06, 0.001, &LIMITS, dt), 0.05);
        assert_eq!(speed_command(0.05, 0.0, &LIMITS, dt), 0.0);
        assert_eq!(speed_command(0.05, -0.01, &LIMITS, dt), 0.0);
    }

    #[test]
    fn integrated_profile_covers_the_distance_within_the_nominal_time() {
        let dt = 0.02;
        for length in [0.5, 3.0] {
            let (mut s, mut v, mut t) = (0.0, 0.0, 0.0);
            while t < 100.0 {
                v = speed_command(v, length - s, &LIMITS, dt);
                if v == 0.0 {
                    break;
                }
                s += v * dt;
                t += dt;
            }
            assert!((s - length).abs() < 0.002, "{length}: {s}");
            assert!(t < nominal_duration(length, &LIMITS) + 1.0, "{length}: {t}");
        }
        assert!((nominal_duration(4.0, &LIMITS) - (4.0 + 2.0)).abs() < 1e-12);
    }
}
