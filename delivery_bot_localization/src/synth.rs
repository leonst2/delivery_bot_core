//! Test mocks (the card's "hand-drawn map plus simulated scans from a small ray caster"): maps, a 2D ray caster with
//! the sim LiDAR's layout and noise, the city map from delivery_bot_map_server, and a robot that wanders through a map
//! with noisy odometry.

use delivery_bot_geometry::normalize_angle;
use delivery_bot_geometry::Pose2;

use crate::field::{LikelihoodField, OccupancyMap, OCCUPIED};
use crate::rng::Rng;
use crate::sensor::{scan_points, Scan};

/// The sim LiDAR: 360 beams over a full turn, 1 degree apart, 0.1 to 12 m, mounted at (0.455, 0) in base_link.
pub const BEAMS: usize = 360;
pub const RANGE_MIN: f64 = 0.1;
pub const RANGE_MAX: f64 = 12.0;
pub const LASER: Pose2 = Pose2::new(0.455, 0.0, 0.0);

pub fn empty_map(width_m: f64, height_m: f64, resolution: f64) -> OccupancyMap {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let (width, height) = (
        (width_m / resolution).round() as usize,
        (height_m / resolution).round() as usize,
    );
    OccupancyMap {
        width,
        height,
        resolution,
        origin: Pose2::new(0.0, 0.0, 0.0),
        data: vec![0; width * height],
    }
}

/// Marks the rectangle [x0, x1] x [y0, y1] (m, map frame) occupied.
pub fn fill(map: &mut OccupancyMap, x0: f64, y0: f64, x1: f64, y1: f64) {
    let r = map.resolution;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let to_cell = |v: f64, n: usize| (((v / r).floor().max(0.0)) as usize).min(n - 1);
    for j in to_cell(y0 - map.origin.y, map.height)..=to_cell(y1 - map.origin.y, map.height) {
        for i in to_cell(x0 - map.origin.x, map.width)..=to_cell(x1 - map.origin.x, map.width) {
            map.data[j * map.width + i] = 100;
        }
    }
}

/// A 30 m x 20 m walled yard at 0.05 m with an irregular set of boxes and walls (no symmetry).
pub fn yard() -> OccupancyMap {
    let mut map = empty_map(30.0, 20.0, 0.05);
    fill(&mut map, 0.0, 0.0, 30.0, 0.1);
    fill(&mut map, 0.0, 19.9, 30.0, 20.0);
    fill(&mut map, 0.0, 0.0, 0.1, 20.0);
    fill(&mut map, 29.9, 0.0, 30.0, 20.0);
    for &(x0, y0, x1, y1) in &[
        (5.0, 4.0, 6.0, 5.5),
        (11.0, 2.0, 11.4, 8.0),
        (16.0, 12.0, 19.0, 12.4),
        (22.0, 5.0, 23.5, 6.0),
        (7.0, 13.0, 7.8, 16.5),
        (25.0, 14.0, 27.5, 15.2),
        (14.0, 6.0, 14.6, 6.6),
        (3.0, 9.0, 4.2, 9.5),
        (19.5, 2.5, 20.0, 3.0),
    ] {
        fill(&mut map, x0, y0, x1, y1);
    }
    map
}

/// The exported city map (delivery_bot_map_server/maps/city), read like map_server's trinary mode.
pub fn city() -> OccupancyMap {
    let dir = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../delivery_bot_map_server/maps/city"
    );
    let yaml = std::fs::read_to_string(format!("{dir}/map.yaml")).expect("city map.yaml");
    let value = |key: &str| -> String {
        yaml.lines()
            .map(|l| l.split('#').next().unwrap_or("").trim())
            .find_map(|l| l.strip_prefix(key).and_then(|rest| rest.strip_prefix(':')))
            .unwrap_or_else(|| panic!("map.yaml has no {key}"))
            .trim()
            .to_string()
    };
    let resolution: f64 = value("resolution").parse().unwrap();
    let origin: Vec<f64> = value("origin")
        .trim_matches(|c| c == '[' || c == ']')
        .split(',')
        .map(|v| v.trim().parse().unwrap())
        .collect();
    let occupied: f64 = value("occupied_thresh").parse().unwrap();
    let free: f64 = value("free_thresh").parse().unwrap();
    let pgm = std::fs::read(format!("{dir}/{}", value("image"))).expect("city map image");

    // P5 header: magic, width, height, maxval, separated by whitespace, comments allowed.
    let mut tokens = Vec::new();
    let mut pos = 0;
    while tokens.len() < 4 {
        while pgm[pos].is_ascii_whitespace() {
            pos += 1;
        }
        if pgm[pos] == b'#' {
            while pgm[pos] != b'\n' {
                pos += 1;
            }
            continue;
        }
        let start = pos;
        while !pgm[pos].is_ascii_whitespace() {
            pos += 1;
        }
        tokens.push(String::from_utf8_lossy(&pgm[start..pos]).to_string());
    }
    assert_eq!(tokens[0], "P5");
    let (width, height): (usize, usize) = (tokens[1].parse().unwrap(), tokens[2].parse().unwrap());
    let maxval: f64 = tokens[3].parse().unwrap();
    let pixels = &pgm[pos + 1..pos + 1 + width * height];
    let mut data = vec![0i8; width * height];
    for row in 0..height {
        for col in 0..width {
            let p = (maxval - f64::from(pixels[row * width + col])) / maxval;
            data[(height - 1 - row) * width + col] = if p > occupied {
                100
            } else if p < free {
                0
            } else {
                -1
            };
        }
    }
    OccupancyMap {
        width,
        height,
        resolution,
        origin: Pose2::new(origin[0], origin[1], 0.0),
        data,
    }
}

fn occupied(map: &OccupancyMap, x: f64, y: f64) -> Option<bool> {
    let lx = (x - map.origin.x) / map.resolution;
    let ly = (y - map.origin.y) / map.resolution;
    if lx < 0.0 || ly < 0.0 {
        return None;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let (i, j) = (lx as usize, ly as usize);
    (i < map.width && j < map.height).then(|| map.data[j * map.width + i] >= OCCUPIED)
}

/// Ranges of a 360-beam scan from `laser` (map frame), stepping each ray by a quarter cell. No hit gives RANGE_MAX.
pub fn raycast(map: &OccupancyMap, laser: &Pose2) -> Vec<f32> {
    let step = 0.25 * map.resolution;
    (0..BEAMS)
        .map(|k| {
            #[allow(clippy::cast_precision_loss)]
            let angle = laser.yaw - std::f64::consts::PI + (k as f64).to_radians();
            let (s, c) = angle.sin_cos();
            let mut r = RANGE_MIN;
            while r < RANGE_MAX {
                match occupied(map, laser.x + c * r, laser.y + s * r) {
                    Some(true) => break,
                    None => return RANGE_MAX as f32,
                    Some(false) => r += step,
                }
            }
            #[allow(clippy::cast_possible_truncation)]
            let range = r.min(RANGE_MAX) as f32;
            range
        })
        .collect()
}

/// A robot that wanders through a map at 0.5 m/s with 10 Hz scans: the true pose, the odometry pose (drifting with
/// noise like the stack's odometry), and noisy scans (σ 0.02 m, 2 % dropouts).
pub struct World {
    pub map: OccupancyMap,
    clearance: LikelihoodField,
    pub truth: Pose2,
    pub odom: Pose2,
    rng: Rng,
    curvature: f64,
}

/// m per scan (0.5 m/s at 10 Hz).
pub const STEP: f64 = 0.05;

impl World {
    pub fn new(map: OccupancyMap, start: Pose2, seed: u64) -> Self {
        let clearance = LikelihoodField::new(&map, &crate::params::Params::default()).unwrap();
        Self {
            map,
            clearance,
            truth: start,
            odom: Pose2::default(),
            rng: Rng::new(seed),
            curvature: 0.0,
        }
    }

    pub fn clearance(&self, x: f64, y: f64) -> f64 {
        self.clearance.clearance(x, y).unwrap_or(0.0)
    }

    /// The free pose with the most clearance near (x, y), searched on a 0.25 m grid within `radius`.
    pub fn open_pose_near(&self, x: f64, y: f64, yaw: f64, radius: f64) -> Pose2 {
        let mut best = (f64::NEG_INFINITY, Pose2::new(x, y, yaw));
        let n = 2 * (radius / 0.25).round() as i32;
        for i in -n / 2..=n / 2 {
            for j in -n / 2..=n / 2 {
                let (px, py) = (x + f64::from(i) * 0.25, y + f64::from(j) * 0.25);
                let c = self.clearance(px, py).min(3.0);
                if c > best.0 {
                    best = (c, Pose2::new(px, py, yaw));
                }
            }
        }
        best.1
    }

    /// Steers toward open space: picks the curvature whose point 2 m along the arc has the most clearance.
    fn steer(&mut self) {
        let mut best = (f64::NEG_INFINITY, 0.0);
        for k in [0.0, 0.2, -0.2, 0.4, -0.4, 0.8, -0.8] {
            let mut p = self.truth;
            let mut worst = f64::INFINITY;
            for _ in 0..8 {
                p = arc(&p, 0.25, k);
                worst = worst.min(self.clearance(p.x, p.y));
            }
            // Prefer the current curvature a little, so the path doesn't zigzag.
            let score = worst.min(2.5) + if k == self.curvature { 0.05 } else { 0.0 };
            if score > best.0 {
                best = (score, k);
            }
        }
        self.curvature = best.1;
    }

    /// One scan period: drive STEP along the current arc, integrate noisy odometry.
    pub fn advance(&mut self) {
        self.steer();
        self.truth = arc(&self.truth, STEP, self.curvature);
        let ds = STEP * (1.0 + self.rng.normal(0.02));
        let dyaw = STEP * self.curvature * (1.0 + self.rng.normal(0.03)) + self.rng.normal(0.001);
        self.odom = arc(&self.odom, ds, dyaw / ds);
    }

    /// Beam endpoints in base_link from a noisy scan at the true pose.
    pub fn scan(&mut self, beam_count: usize) -> Vec<(f64, f64)> {
        let laser = self.truth * LASER;
        let mut ranges = raycast(&self.map, &laser);
        for r in &mut ranges {
            if self.rng.uniform() < 0.02 {
                *r = f32::INFINITY;
            } else if f64::from(*r) < RANGE_MAX {
                #[allow(clippy::cast_possible_truncation)]
                let noise = self.rng.normal(0.02) as f32;
                *r += noise;
            }
        }
        let scan = Scan {
            angle_min: -std::f64::consts::PI,
            angle_increment: 1f64.to_radians(),
            range_min: RANGE_MIN,
            range_max: RANGE_MAX,
            ranges: &ranges,
        };
        scan_points(&scan, &LASER, beam_count, RANGE_MAX)
    }
}

/// Drives `ds` along an arc of curvature `k`.
pub fn arc(p: &Pose2, ds: f64, k: f64) -> Pose2 {
    let dyaw = ds * k;
    let (dx, dy) = if dyaw.abs() < 1e-9 {
        (ds, 0.0)
    } else {
        (dyaw.sin() / k, (1.0 - dyaw.cos()) / k)
    };
    *p * Pose2::new(dx, dy, normalize_angle(dyaw))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raycast_hits_walls() {
        let map = yard();
        let ranges = raycast(&map, &Pose2::new(2.0, 2.0, 0.0));
        // Beam 180 points along +x: hits box (11.0, 2..8) at 9 m.
        assert!((ranges[180] - 9.0).abs() < 0.03, "{}", ranges[180]);
        // Beam 90 points along -y: the wall cells reach up to y = 0.15.
        assert!((ranges[90] - 1.85).abs() < 0.03, "{}", ranges[90]);
        // Beam 270 (+y) runs 17.9 m to the far wall: no hit.
        assert_eq!(f64::from(ranges[270]), RANGE_MAX);
    }

    #[test]
    fn arc_turns() {
        let p = arc(&Pose2::default(), std::f64::consts::PI * 1.25, 0.8);
        assert!((p.x).abs() < 1e-9 && (p.y - 2.5).abs() < 1e-9);
    }

    #[test]
    fn city_map_loads() {
        let map = city();
        assert_eq!((map.width, map.height), (2000, 2000));
        assert!(map.data.contains(&100));
        assert!(map.data.contains(&0));
    }
}
