//! Monte Carlo localization against the likelihood field.
//!
//! - Prediction: the odometry sampling model (`motion`).
//! - Correction: the likelihood-field beam model (`sensor`), in log space.
//! - Resampling: low-variance, when the effective sample size drops below half the particles, to a KLD-adaptive count.
//! - Kidnap detection (augmented MCL): short- and long-term averages of the scan fit; the robot counts as lost when
//!   the short-term fit falls below `lost_ratio` of the long-term one, or below `lost_fit` for `lost_updates` updates.
//! - Relocalization (the injection of augmented MCL, but targeted): a search over the whole map scores candidate poses
//!   against the scan (coarse with a blurred field, then refined) and injects the best ones as particles (sensor
//!   resetting). It first searches around the last estimate (`reloc_local_radius`); if that doesn't settle it, it
//!   covers the whole map once in `reloc_updates` updates. It ends once one cluster holds most of the weight and fits
//!   the scan again, after the local search alone or after a full map-wide pass. Uniform random injection would lock onto any plausible wrong pose in
//!   the city's repetitive streets.
//!
//! Every random number comes from one seeded `Rng`, and every loop runs in a fixed order, so the same seed and inputs
//! give bit-identical results.

use delivery_bot_geometry::Pose2;
use delivery_bot_geometry::{angle_diff, normalize_angle, PI, TWO_PI};

use crate::field::LikelihoodField;
use crate::motion::OdometryDelta;
use crate::params::Params;
use crate::rng::Rng;
use crate::sensor::{log_likelihood, log_likelihood_coarse, subset};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Particle {
    pub pose: Pose2,
    /// Normalised: the weights of all particles sum to 1.
    pub weight: f64,
}

/// The pose estimate: the weighted mean of the heaviest cluster and its covariance (x, y, yaw).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate {
    pub pose: Pose2,
    pub covariance: [[f64; 3]; 3],
    /// Share of the total weight in that cluster.
    pub cluster_weight: f64,
}

/// What one update did (for the heartbeat and the logs).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UpdateReport {
    /// Per-beam scan fit in (0, 1]: the geometric mean beam likelihood of the mean particle weight (NaN when the
    /// scan wasn't used).
    pub fit: f64,
    pub beams: usize,
    pub particles: usize,
    pub resampled: bool,
    /// Particles replaced by search hypotheses (relocalization).
    pub injected: usize,
    pub relocalizing: bool,
    /// False when the scan had fewer than `min_beams` valid beams: the particles only moved with odometry.
    pub measured: bool,
}

pub struct Mcl {
    params: Params,
    field: LikelihoodField,
    rng: Rng,
    particles: Vec<Particle>,
    w_slow: f64,
    w_fast: f64,
    poor_updates: u32,
    relocalizing: bool,
    /// Candidates of the map-wide search visited since the relocalization started.
    searched: usize,
    /// Centre of the local search that comes first when the filter gets lost (its last estimate), and the local
    /// search updates left.
    local_center: Option<(Pose2, usize)>,
    /// Visiting order of the search candidates (shuffled once), and where the next search continues.
    search_order: Vec<u32>,
    search_cursor: usize,
}

/// ln(sum(exp(values))).
fn log_sum_exp(values: impl Iterator<Item = f64> + Clone) -> f64 {
    let max = values.clone().fold(f64::NEG_INFINITY, f64::max);
    if !max.is_finite() {
        return max;
    }
    max + values.map(|v| (v - max).exp()).sum::<f64>().ln()
}

/// Particles needed for `bins` occupied histogram bins (Fox, KLD sampling).
#[must_use]
pub fn kld_count(bins: usize, error: f64, z: f64) -> f64 {
    if bins <= 1 {
        return 0.0;
    }
    #[allow(clippy::cast_precision_loss)]
    let k = (bins - 1) as f64;
    let a = 2.0 / (9.0 * k);
    k / (2.0 * error) * (1.0 - a + a.sqrt() * z).powi(3)
}

impl Mcl {
    /// A filter without particles; call `init_gaussian` or `init_global` before the first update.
    #[must_use]
    pub fn new(params: Params, field: LikelihoodField) -> Self {
        let mut rng = Rng::new(params.seed);
        #[allow(clippy::cast_possible_truncation)]
        let mut search_order: Vec<u32> = (0..field.candidates().len() as u32).collect();
        rng.shuffle(&mut search_order);
        Self {
            params,
            field,
            rng,
            particles: Vec::new(),
            w_slow: 0.0,
            w_fast: 0.0,
            poor_updates: 0,
            relocalizing: false,
            searched: 0,
            local_center: None,
            search_order,
            search_cursor: 0,
        }
    }

    /// Replaces the likelihood field and keeps the particles (delivery_bot_core#73: a chunked map's window moved, so
    /// the map around the robot is the same). The map-wide search starts over on the new field.
    pub fn set_field(&mut self, field: LikelihoodField) {
        #[allow(clippy::cast_possible_truncation)]
        let mut search_order: Vec<u32> = (0..field.candidates().len() as u32).collect();
        self.rng.shuffle(&mut search_order);
        self.field = field;
        self.search_order = search_order;
        self.search_cursor = 0;
        self.searched = 0;
    }

    #[must_use]
    pub fn particles(&self) -> &[Particle] {
        &self.particles
    }

    #[must_use]
    pub fn is_relocalizing(&self) -> bool {
        self.relocalizing
    }

    #[must_use]
    pub fn field(&self) -> &LikelihoodField {
        &self.field
    }

    fn reset_tracking(&mut self, relocalizing: bool) {
        self.w_slow = 0.0;
        self.w_fast = 0.0;
        self.poor_updates = 0;
        self.relocalizing = relocalizing;
        self.searched = 0;
        self.local_center = None;
    }

    fn set_uniform(&mut self, poses: Vec<Pose2>) {
        #[allow(clippy::cast_precision_loss)]
        let weight = 1.0 / poses.len() as f64;
        self.particles = poses
            .into_iter()
            .map(|pose| Particle { pose, weight })
            .collect();
    }

    /// `max_particles` particles around `mean` with standard deviations (x, y, yaw).
    pub fn init_gaussian(&mut self, mean: &Pose2, std: [f64; 3]) {
        let poses = (0..self.params.max_particles)
            .map(|_| {
                Pose2::new(
                    mean.x + self.rng.normal(std[0]),
                    mean.y + self.rng.normal(std[1]),
                    normalize_angle(mean.yaw + self.rng.normal(std[2])),
                )
            })
            .collect();
        self.set_uniform(poses);
        self.reset_tracking(false);
    }

    /// `max_particles` particles spread over the free space, and the relocalization search on.
    pub fn init_global(&mut self) {
        let poses = (0..self.params.max_particles)
            .map(|_| self.random_pose())
            .collect();
        self.set_uniform(poses);
        self.reset_tracking(true);
    }

    /// A pose at a random candidate position (jittered within its search cell) with a random heading.
    fn random_pose(&mut self) -> Pose2 {
        let candidates = self.field.candidates();
        if candidates.is_empty() {
            return Pose2::default();
        }
        let (x, y) = candidates[self.rng.below(candidates.len())];
        let step = self.params.reloc_step;
        Pose2::new(
            x + (self.rng.uniform() - 0.5) * step,
            y + (self.rng.uniform() - 0.5) * step,
            (self.rng.uniform() - 0.5) * TWO_PI,
        )
    }

    /// Moves every particle by a noisy copy of the odometry motion from `from` to `to` (odom → base_link poses).
    pub fn predict(&mut self, from: &Pose2, to: &Pose2) {
        let delta = OdometryDelta::between(from, to);
        if delta.is_zero() {
            return;
        }
        for particle in &mut self.particles {
            particle.pose = delta
                .sample(&self.params, &mut self.rng)
                .apply(&particle.pose);
        }
    }

    /// Weighs the particles with the scan (`points`: beam endpoints in base_link) and resamples when needed.
    pub fn update(&mut self, points: &[(f64, f64)]) -> UpdateReport {
        let n = self.particles.len();
        let mut report = UpdateReport {
            fit: 0.0,
            beams: points.len(),
            particles: n,
            resampled: false,
            injected: 0,
            relocalizing: self.relocalizing,
            measured: false,
        };
        // Too few beams (an open square: the scanner sees nothing within range) say nothing about the pose, and
        // fit any pose alike. Weighing with them would only invite look-alike poses; the particles keep moving with
        // odometry until the scanner sees structure again.
        if points.len() < self.params.min_beams || n == 0 {
            report.fit = f64::NAN;
            return report;
        }
        report.measured = true;

        // Correction in log space.
        let field = &self.field;
        let log_l: Vec<f64> = self
            .particles
            .iter()
            .map(|p| log_likelihood(field, &p.pose, points))
            .collect();
        #[allow(clippy::cast_precision_loss)]
        let (n_f, beams_f) = (n as f64, points.len() as f64);
        let mean_log_l = log_sum_exp(log_l.iter().copied()) - n_f.ln();
        report.fit = (mean_log_l / beams_f).exp();

        let gain = self.params.beam_gain;
        let log_w: Vec<f64> = self
            .particles
            .iter()
            .zip(&log_l)
            .map(|(p, l)| p.weight.ln() + gain * l)
            .collect();
        let total = log_sum_exp(log_w.iter().copied());
        for (p, lw) in self.particles.iter_mut().zip(&log_w) {
            p.weight = (lw - total).exp();
        }

        // Kidnap detection.
        if self.w_slow == 0.0 {
            self.w_slow = report.fit;
            self.w_fast = report.fit;
        } else {
            self.w_slow += self.params.alpha_slow * (report.fit - self.w_slow);
            self.w_fast += self.params.alpha_fast * (report.fit - self.w_fast);
        }
        if report.fit < self.params.lost_fit {
            self.poor_updates += 1;
        } else {
            self.poor_updates = 0;
        }
        if self.relocalizing {
            let estimate = self.estimate();
            // After the local search alone, or after a full map-wide pass (so that the true pose gets its chance
            // against the city's look-alike places).
            let pass_done = self.searched == 0 || self.searched >= self.search_order.len();
            // (searched stays 0 during the local updates)
            if pass_done
                && estimate.cluster_weight >= self.params.found_cluster_weight
                && self.cluster_fit(&estimate.pose, points) >= self.params.found_fit
            {
                self.reset_tracking(false);
                self.w_slow = report.fit;
                self.w_fast = report.fit;
            }
        } else if self.poor_updates >= self.params.lost_updates
            || self.w_fast < self.params.lost_ratio * self.w_slow
        {
            self.relocalizing = true;
            self.searched = 0;
            self.local_center = Some((self.estimate().pose, self.params.reloc_local_updates));
        }
        report.relocalizing = self.relocalizing;

        // Resampling, with search hypotheses injected while relocalizing.
        let n_eff = 1.0
            / self
                .particles
                .iter()
                .map(|p| p.weight * p.weight)
                .sum::<f64>();
        let hypotheses = if self.relocalizing {
            self.search(points)
        } else {
            Vec::new()
        };
        if n_eff < 0.5 * n_f || !hypotheses.is_empty() {
            let target = if self.relocalizing {
                self.params.max_particles
            } else {
                self.kld_target()
            };
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                clippy::cast_precision_loss
            )]
            let injected = if hypotheses.is_empty() {
                0
            } else {
                ((self.params.reloc_fraction * target as f64).round() as usize).min(target)
            };
            let mut poses = self.low_variance(target - injected);
            let jitter_xy = 0.25 * self.params.reloc_step;
            #[allow(clippy::cast_precision_loss)]
            let jitter_yaw = 0.25 * TWO_PI / self.params.reloc_yaws as f64;
            for k in 0..injected {
                let h = hypotheses[k % hypotheses.len()];
                poses.push(Pose2::new(
                    h.x + self.rng.normal(jitter_xy),
                    h.y + self.rng.normal(jitter_xy),
                    normalize_angle(h.yaw + self.rng.normal(jitter_yaw)),
                ));
            }
            self.set_uniform(poses);
            report.resampled = true;
            report.injected = injected;
            report.particles = self.particles.len();
        }
        report
    }

    /// Per-beam fit of a single pose.
    fn cluster_fit(&self, pose: &Pose2, points: &[(f64, f64)]) -> f64 {
        #[allow(clippy::cast_precision_loss)]
        let beams = points.len() as f64;
        (log_likelihood(&self.field, pose, points) / beams).exp()
    }

    fn bin(&self, pose: &Pose2) -> (i64, i64, i64) {
        let p = &self.params;
        #[allow(clippy::cast_possible_truncation)]
        (
            (pose.x / p.bin_size_xy).floor() as i64,
            (pose.y / p.bin_size_xy).floor() as i64,
            ((normalize_angle(pose.yaw) + PI) / p.bin_size_yaw).floor() as i64,
        )
    }

    fn yaw_bins(&self) -> i64 {
        #[allow(clippy::cast_possible_truncation)]
        let bins = (TWO_PI / self.params.bin_size_yaw).ceil() as i64;
        bins
    }

    /// Particle count for the current spread (KLD sampling), within [min_particles, max_particles].
    fn kld_target(&self) -> usize {
        let mut bins: Vec<(i64, i64, i64)> =
            self.particles.iter().map(|p| self.bin(&p.pose)).collect();
        bins.sort_unstable();
        bins.dedup();
        let count = kld_count(bins.len(), self.params.kld_error, self.params.kld_z);
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            clippy::cast_precision_loss
        )]
        let target =
            (count.ceil() as usize).clamp(self.params.min_particles, self.params.max_particles);
        target
    }

    /// `count` poses drawn by low-variance resampling.
    fn low_variance(&mut self, count: usize) -> Vec<Pose2> {
        if count == 0 || self.particles.is_empty() {
            return Vec::new();
        }
        #[allow(clippy::cast_precision_loss)]
        let step = 1.0 / count as f64;
        let start = self.rng.uniform() * step;
        let mut poses = Vec::with_capacity(count);
        let mut i = 0;
        let mut cumulative = self.particles[0].weight;
        for m in 0..count {
            #[allow(clippy::cast_precision_loss)]
            let u = start + m as f64 * step;
            while u > cumulative && i + 1 < self.particles.len() {
                i += 1;
                cumulative += self.particles[i].weight;
            }
            poses.push(self.particles[i].pose);
        }
        poses
    }

    /// The weighted mean of the heaviest histogram bin and its neighbours.
    #[must_use]
    pub fn estimate(&self) -> Estimate {
        let mut weights: Vec<((i64, i64, i64), f64)> = self
            .particles
            .iter()
            .map(|p| (self.bin(&p.pose), p.weight))
            .collect();
        weights.sort_unstable_by_key(|a| a.0);
        let mut best = ((0, 0, 0), f64::NEG_INFINITY);
        let mut i = 0;
        while i < weights.len() {
            let key = weights[i].0;
            let mut sum = 0.0;
            while i < weights.len() && weights[i].0 == key {
                sum += weights[i].1;
                i += 1;
            }
            if sum > best.1 {
                best = (key, sum);
            }
        }
        let center = best.0;
        let yaw_bins = self.yaw_bins();
        let near = |key: (i64, i64, i64)| {
            let yaw_gap = (key.2 - center.2).rem_euclid(yaw_bins);
            (key.0 - center.0).abs() <= 1
                && (key.1 - center.1).abs() <= 1
                && (yaw_gap <= 1 || yaw_gap >= yaw_bins - 1)
        };
        let members: Vec<&Particle> = self
            .particles
            .iter()
            .filter(|p| near(self.bin(&p.pose)))
            .collect();
        let total: f64 = members.iter().map(|p| p.weight).sum();
        if members.is_empty() || total <= 0.0 {
            return Estimate {
                pose: Pose2::default(),
                covariance: [[0.0; 3]; 3],
                cluster_weight: 0.0,
            };
        }
        let (mut x, mut y, mut s, mut c) = (0.0, 0.0, 0.0, 0.0);
        for p in &members {
            x += p.weight * p.pose.x;
            y += p.weight * p.pose.y;
            s += p.weight * p.pose.yaw.sin();
            c += p.weight * p.pose.yaw.cos();
        }
        let mean = Pose2::new(x / total, y / total, s.atan2(c));
        let mut cov = [[0.0; 3]; 3];
        for p in &members {
            let d = [
                p.pose.x - mean.x,
                p.pose.y - mean.y,
                angle_diff(p.pose.yaw, mean.yaw),
            ];
            for (r, row) in cov.iter_mut().enumerate() {
                for (k, value) in row.iter_mut().enumerate() {
                    *value += p.weight * d[r] * d[k];
                }
            }
        }
        for row in &mut cov {
            for value in row.iter_mut() {
                *value /= total;
            }
        }
        Estimate {
            pose: mean,
            covariance: cov,
            cluster_weight: total,
        }
    }

    /// Candidate indices for this update's search: first all candidates within `reloc_local_radius` of where the
    /// filter got lost (nearest first), afterwards the next `1 / reloc_updates` of the map in shuffled order.
    /// The second value is the heading of the local search's centre (None: every heading).
    fn next_candidates(&mut self) -> (Vec<usize>, Option<f64>) {
        let candidates = self.field.candidates();
        if let Some((center, left)) = self.local_center.take() {
            if left > 1 {
                self.local_center = Some((center, left - 1));
            }
            let r2 = self.params.reloc_local_radius * self.params.reloc_local_radius;
            let mut local: Vec<(f64, usize)> = candidates
                .iter()
                .enumerate()
                .map(|(i, &(x, y))| ((x - center.x).powi(2) + (y - center.y).powi(2), i))
                .filter(|&(d2, _)| d2 <= r2)
                .collect();
            local.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            if !local.is_empty() {
                return (
                    local.into_iter().map(|(_, i)| i).collect(),
                    Some(center.yaw),
                );
            }
        }
        let total = self.search_order.len();
        let chunk = total.div_ceil(self.params.reloc_updates);
        let indices = (0..chunk.min(total))
            .map(|offset| self.search_order[(self.search_cursor + offset) % total] as usize)
            .collect();
        self.search_cursor = (self.search_cursor + chunk) % total;
        self.searched += chunk;
        (indices, None)
    }

    /// One step of the relocalization search: scores this update's candidate positions (`next_candidates`) at
    /// `reloc_yaws` headings with a beam subset and the blurred field, refines the best `reloc_keep` with all beams
    /// and the sharp field, and returns them best first.
    fn search(&mut self, points: &[(f64, f64)]) -> Vec<Pose2> {
        if self.search_order.is_empty() {
            return Vec::new();
        }
        let (indices, local_yaw) = self.next_candidates();
        let p = &self.params;
        let coarse_points = subset(points, p.reloc_beams);
        #[allow(clippy::cast_precision_loss)]
        let yaw_step = TWO_PI / p.reloc_yaws as f64;
        #[allow(clippy::cast_precision_loss)]
        let headings: Vec<(f64, (f64, f64))> = (0..p.reloc_yaws)
            .map(|k| normalize_angle(-PI + k as f64 * yaw_step))
            // The local search keeps the heading near the last estimate: odometry keeps the heading well even when
            // the position is off, and it rules out the turned look-alikes of symmetric places.
            .filter(|&yaw| local_yaw.is_none_or(|c| angle_diff(yaw, c).abs() <= p.reloc_local_yaw))
            .map(|yaw| (yaw, yaw.sin_cos()))
            .collect();

        // Coarse pass: keep the best `reloc_keep` (score, order index, heading), sorted best first.
        let keep = p.reloc_keep;
        let mut best: Vec<(f32, usize, usize)> = Vec::with_capacity(keep + 1);
        let candidates = self.field.candidates();
        for &index in &indices {
            let (x, y) = candidates[index];
            for (k, &(_, sin_cos)) in headings.iter().enumerate() {
                let score = log_likelihood_coarse(&self.field, x, y, sin_cos, &coarse_points);
                if best.len() == keep && score <= best[keep - 1].0 {
                    continue;
                }
                let at = best.partition_point(|b| b.0 >= score);
                best.insert(at, (score, index, k));
                best.truncate(keep);
            }
        }

        // Refinement: a small grid around each with the sharp field and all beams.
        let half = 0.5 * p.reloc_step;
        let mut refined: Vec<(f64, Pose2)> = best
            .iter()
            .map(|&(_, index, k)| {
                let (x, y) = candidates[index];
                let yaw = headings[k].0;
                let mut top = (f64::NEG_INFINITY, Pose2::new(x, y, yaw));
                for i in -2..=2 {
                    for j in -2..=2 {
                        for a in -3..=3 {
                            let pose = Pose2::new(
                                x + f64::from(i) * 0.5 * half,
                                y + f64::from(j) * 0.5 * half,
                                normalize_angle(yaw + f64::from(a) * yaw_step / 6.0),
                            );
                            let score = log_likelihood(&self.field, &pose, points);
                            if score > top.0 {
                                top = (score, pose);
                            }
                        }
                    }
                }
                top
            })
            .collect();
        refined.sort_by(|a, b| b.0.total_cmp(&a.0));
        refined.into_iter().map(|(_, pose)| pose).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sparse_scans_only_predict() {
        use crate::field::OccupancyMap;
        let (w, h) = (100, 100);
        let mut data = vec![0i8; w * h];
        data[50 * w + 80] = 100;
        let map = OccupancyMap {
            width: w,
            height: h,
            resolution: 0.1,
            origin: Pose2::default(),
            data,
        };
        let params = Params::default();
        let mut mcl = Mcl::new(params.clone(), LikelihoodField::new(&map, &params).unwrap());
        mcl.init_gaussian(&Pose2::new(5.0, 5.0, 0.0), [0.3, 0.3, 0.1]);
        let before: Vec<f64> = mcl.particles().iter().map(|p| p.weight).collect();
        let points = vec![(3.0, 0.0); params.min_beams - 1];
        for _ in 0..5 {
            let report = mcl.update(&points);
            assert!(!report.measured && report.fit.is_nan() && !report.relocalizing);
        }
        let after: Vec<f64> = mcl.particles().iter().map(|p| p.weight).collect();
        assert_eq!(before, after);
    }

    #[test]
    fn kld_grows_with_the_bins() {
        assert_eq!(kld_count(1, 0.05, 2.33), 0.0);
        let few = kld_count(10, 0.05, 2.33);
        let many = kld_count(1000, 0.05, 2.33);
        assert!(few > 100.0 && few < 300.0, "{few}");
        assert!(many > 10.0 * few);
    }

    #[test]
    fn log_sum_exp_is_stable() {
        let v = [1000.0, 1000.0];
        assert!((log_sum_exp(v.iter().copied()) - (1000.0 + 2f64.ln())).abs() < 1e-9);
        let v = [-1000.0, -1001.0];
        assert!(log_sum_exp(v.iter().copied()).is_finite());
    }
}
