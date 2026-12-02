//! Steering law: path-curvature feed-forward plus rear-axle feedback on heading and cross-track error.
//!
//! With the rear-axle errors e_y (+ = left of the path) and e_θ (robot yaw − path yaw), signed speed v and the path's
//! steering curvature κ_r, the errors evolve as ė_y = v·sin e_θ and ė_θ = v·(κ − κ_r·cos e_θ / (1 − κ_r·e_y)).
//! Choosing
//!
//!   κ = κ_r·cos e_θ / (1 − κ_r·e_y) − k_y·e_y·sin(e_θ)/e_θ − k_θ·sign(v)·e_θ
//!
//! makes V = e_y² + e_θ²/k_y non-increasing (V̇ = −2·k_θ·|v|·e_θ²/k_y) for either sign of v, so the same law
//! works forward and in reverse. It doesn't depend on the speed's magnitude, which keeps it well-behaved while the
//! robot ramps up and brakes within a 0.5 m step.

/// Commanded steering curvature (1/m, + = left). `direction`: +1 forward, -1 reverse.
#[must_use]
pub fn curvature_command(
    path_curvature: f64,
    cross_track: f64,
    heading: f64,
    direction: f64,
    k_heading: f64,
    k_cross_track: f64,
) -> f64 {
    // The denominator only gets small far outside the turning circle, where the step has been aborted already.
    let scale = (1.0 - path_curvature * cross_track).max(0.2);
    let sinc = if heading.abs() < 1e-6 {
        1.0
    } else {
        heading.sin() / heading
    };
    path_curvature * heading.cos() / scale
        - k_cross_track * cross_track * sinc
        - k_heading * direction * heading
}

/// Bicycle model at the rear axle: steering angle for a curvature.
#[must_use]
pub fn steering_for_curvature(wheelbase: f64, curvature: f64) -> f64 {
    (wheelbase * curvature).atan()
}

/// Moves `previous` towards `target` within ±`max_angle` and by at most `max_rate · dt`.
#[must_use]
pub fn limit_steering(previous: f64, target: f64, max_angle: f64, max_rate: f64, dt: f64) -> f64 {
    let step = max_rate * dt;
    let goal = target.clamp(-max_angle, max_angle);
    (previous + (goal - previous).clamp(-step, step)).clamp(-max_angle, max_angle)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn feed_forward_on_the_path() {
        assert_eq!(curvature_command(0.5, 0.0, 0.0, 1.0, 3.0, 4.0), 0.5);
        assert_eq!(curvature_command(-0.5, 0.0, 0.0, -1.0, 3.0, 4.0), -0.5);
    }

    #[test]
    fn feedback_signs() {
        // Left of a straight path: steer right, forward and in reverse.
        assert!(curvature_command(0.0, 0.1, 0.0, 1.0, 3.0, 4.0) < 0.0);
        assert!(curvature_command(0.0, 0.1, 0.0, -1.0, 3.0, 4.0) < 0.0);
        // Turned left of the path: steer right going forward, left going backward.
        assert!(curvature_command(0.0, 0.0, 0.1, 1.0, 3.0, 4.0) < 0.0);
        assert!(curvature_command(0.0, 0.0, 0.1, -1.0, 3.0, 4.0) > 0.0);
    }

    #[test]
    fn limits_angle_and_rate() {
        let max = 0.3734;
        assert!((limit_steering(0.0, 1.0, max, 7.0, 0.02) - 0.14).abs() < 1e-12);
        assert_eq!(limit_steering(0.3, 1.0, max, 7.0, 0.02), max);
        assert_eq!(limit_steering(0.1, 0.12, max, 7.0, 0.02), 0.12);
        assert_eq!(limit_steering(0.5, 0.5, max, 7.0, 0.02), max);
        assert!((steering_for_curvature(0.49, 0.8) - (0.49_f64 * 0.8).atan()).abs() < 1e-15);
    }
}
