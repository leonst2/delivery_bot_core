//! Filter parameters. The defaults are the ROS parameter defaults of the node; the README documents each one.

#[derive(Clone, Debug, PartialEq)]
pub struct Params {
    /// Particles while tracking (KLD sampling adapts between the two bounds).
    pub min_particles: usize,
    /// Particles at most: after an initial pose and while relocalizing.
    pub max_particles: usize,
    /// KLD sampling: bound on the error between the particle and the true distribution.
    pub kld_error: f64,
    /// KLD sampling: upper standard normal quantile of the confidence (2.33 = 99 %).
    pub kld_z: f64,
    /// m, histogram bin size in x and y (KLD sampling, clustering of the estimate).
    pub bin_size_xy: f64,
    /// rad, histogram bin size in yaw.
    pub bin_size_yaw: f64,

    /// Motion model (odometry sampling model): rotation noise per rotation (rad/rad).
    pub alpha_rot_rot: f64,
    /// Rotation noise per translation (rad/m).
    pub alpha_rot_trans: f64,
    /// Translation noise per translation (m/m).
    pub alpha_trans_trans: f64,
    /// Translation noise per rotation (m/rad).
    pub alpha_trans_rot: f64,

    /// Beams used per update, spread evenly over the valid beams of a scan.
    pub beam_count: usize,
    /// A scan with fewer valid beams doesn't weigh the particles (they only move with odometry).
    pub min_beams: usize,
    /// m, beams longer than this (or at the scanner's range_max) are skipped.
    pub max_range: f64,
    /// m, standard deviation of a beam endpoint around the nearest obstacle (likelihood field).
    pub sigma_hit: f64,
    /// Weight of the hit part of the beam model.
    pub z_hit: f64,
    /// Weight of the uniform part (unmapped and dynamic obstacles, noise).
    pub z_rand: f64,
    /// Exponent on the scan likelihood (< 1 tempers the over-confidence of treating the beams as independent).
    pub beam_gain: f64,

    /// m, odometry translation since the last update that triggers the next one.
    pub update_min_d: f64,
    /// rad, odometry rotation since the last update that triggers the next one.
    pub update_min_a: f64,

    /// Augmented MCL: averaging rate of the long-term scan fit.
    pub alpha_slow: f64,
    /// Augmented MCL: averaging rate of the short-term scan fit.
    pub alpha_fast: f64,
    /// The robot counts as lost when the short-term scan fit drops below this share of the long-term fit.
    pub lost_ratio: f64,
    /// Per-beam scan fit (0..1) below which an update counts as poor.
    pub lost_fit: f64,
    /// Consecutive poor updates after which the robot counts as lost (kidnapped) and the filter relocalizes.
    pub lost_updates: u32,
    /// Per-beam scan fit the best cluster needs to end the relocalization.
    pub found_fit: f64,
    /// Share of the particles in the best cluster needed to end the relocalization.
    pub found_cluster_weight: f64,
    /// m, radius of the local search around the last estimate that comes before the map-wide one.
    pub reloc_local_radius: f64,
    /// Updates of local search before the map-wide search starts.
    pub reloc_local_updates: usize,
    /// rad, the local search only tries headings this close to the last estimate's.
    pub reloc_local_yaw: f64,
    /// Updates for one search pass over the whole map while relocalizing.
    pub reloc_updates: usize,
    /// m, spacing of the candidate positions of the relocalization search.
    pub reloc_step: f64,
    /// Headings tried per candidate position.
    pub reloc_yaws: usize,
    /// Beams scored per candidate (coarse pass).
    pub reloc_beams: usize,
    /// m, standard deviation of the blurred likelihood field of the coarse pass.
    pub reloc_sigma: f64,
    /// Best candidates per update that are refined and injected as particles.
    pub reloc_keep: usize,
    /// Share of the particles replaced by search hypotheses per update while relocalizing.
    pub reloc_fraction: f64,
    /// m, candidate positions and injected particles keep at least this distance from obstacles.
    pub min_clearance: f64,

    /// Seed of the filter's random numbers: the same seed and inputs give the same estimates.
    pub seed: u64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            min_particles: 500,
            max_particles: 5000,
            kld_error: 0.05,
            kld_z: 2.33,
            bin_size_xy: 0.25,
            bin_size_yaw: 10f64.to_radians(),
            alpha_rot_rot: 0.05,
            alpha_rot_trans: 0.05,
            alpha_trans_trans: 0.05,
            alpha_trans_rot: 0.02,
            beam_count: 60,
            min_beams: 20,
            max_range: 12.0,
            sigma_hit: 0.1,
            z_hit: 0.9,
            z_rand: 0.1,
            beam_gain: 0.5,
            update_min_d: 0.1,
            update_min_a: 5f64.to_radians(),
            alpha_slow: 0.01,
            alpha_fast: 0.3,
            lost_ratio: 0.5,
            lost_fit: 0.4,
            lost_updates: 2,
            found_fit: 0.5,
            found_cluster_weight: 0.8,
            reloc_local_radius: 5.0,
            reloc_local_yaw: 30f64.to_radians(),
            reloc_local_updates: 3,
            reloc_updates: 5,
            reloc_step: 0.35,
            reloc_yaws: 24,
            reloc_beams: 12,
            reloc_sigma: 0.4,
            reloc_keep: 50,
            reloc_fraction: 0.5,
            min_clearance: 0.25,
            seed: 0,
        }
    }
}

impl Params {
    pub fn validate(&self) -> Result<(), String> {
        let positive = [
            ("kld_error", self.kld_error),
            ("kld_z", self.kld_z),
            ("bin_size_xy", self.bin_size_xy),
            ("bin_size_yaw", self.bin_size_yaw),
            ("max_range", self.max_range),
            ("sigma_hit", self.sigma_hit),
            ("beam_gain", self.beam_gain),
            ("reloc_step", self.reloc_step),
            ("reloc_local_radius", self.reloc_local_radius),
            ("reloc_local_yaw", self.reloc_local_yaw),
            ("reloc_sigma", self.reloc_sigma),
        ];
        for (name, value) in positive {
            if !(value.is_finite() && value > 0.0) {
                return Err(format!("{name} must be > 0, got {value}"));
            }
        }
        let non_negative = [
            ("alpha_rot_rot", self.alpha_rot_rot),
            ("alpha_rot_trans", self.alpha_rot_trans),
            ("alpha_trans_trans", self.alpha_trans_trans),
            ("alpha_trans_rot", self.alpha_trans_rot),
            ("update_min_d", self.update_min_d),
            ("update_min_a", self.update_min_a),
            ("min_clearance", self.min_clearance),
        ];
        for (name, value) in non_negative {
            if !(value.is_finite() && value >= 0.0) {
                return Err(format!("{name} must be >= 0, got {value}"));
            }
        }
        let fractions = [
            ("z_hit", self.z_hit),
            ("z_rand", self.z_rand),
            ("alpha_slow", self.alpha_slow),
            ("alpha_fast", self.alpha_fast),
            ("lost_ratio", self.lost_ratio),
            ("lost_fit", self.lost_fit),
            ("found_fit", self.found_fit),
            ("found_cluster_weight", self.found_cluster_weight),
            ("reloc_fraction", self.reloc_fraction),
        ];
        for (name, value) in fractions {
            if !(0.0..=1.0).contains(&value) {
                return Err(format!("{name} must be in [0, 1], got {value}"));
            }
        }
        if self.z_rand <= 0.0 {
            return Err(
                "z_rand must be > 0 (a beam needs a non-zero likelihood everywhere)".into(),
            );
        }
        let counts = [
            ("min_particles", self.min_particles),
            ("beam_count", self.beam_count),
            ("reloc_updates", self.reloc_updates),
            ("reloc_local_updates", self.reloc_local_updates),
            ("reloc_yaws", self.reloc_yaws),
            ("reloc_beams", self.reloc_beams),
            ("reloc_keep", self.reloc_keep),
        ];
        for (name, value) in counts {
            if value == 0 {
                return Err(format!("{name} must be > 0"));
            }
        }
        if self.max_particles < self.min_particles {
            return Err(format!(
                "max_particles ({}) must be >= min_particles ({})",
                self.max_particles, self.min_particles
            ));
        }
        if self.lost_updates == 0 {
            return Err("lost_updates must be > 0".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_are_valid() {
        assert_eq!(Params::default().validate(), Ok(()));
    }

    #[test]
    fn rejects_bad_values() {
        let bad = Params {
            sigma_hit: 0.0,
            ..Params::default()
        };
        assert!(bad.validate().unwrap_err().contains("sigma_hit"));
        let bad = Params {
            max_particles: 10,
            ..Params::default()
        };
        assert!(bad.validate().unwrap_err().contains("max_particles"));
        let bad = Params {
            z_rand: 0.0,
            ..Params::default()
        };
        assert!(bad.validate().unwrap_err().contains("z_rand"));
        let bad = Params {
            lost_fit: 1.5,
            ..Params::default()
        };
        assert!(bad.validate().unwrap_err().contains("lost_fit"));
    }
}
