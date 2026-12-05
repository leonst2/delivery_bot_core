//! The static map and the likelihood field precomputed from it with an exact Euclidean distance transform.

use delivery_bot_geometry::Pose2;

use crate::params::Params;

/// Cell value from which a cell counts as occupied (OccupancyGrid: 0 free, 100 occupied, -1 unknown).
pub const OCCUPIED: i8 = 50;

/// An OccupancyGrid without ROS types: row 0 is the lowest y, `origin` is the pose of cell (0, 0)'s corner.
#[derive(Clone, Debug, PartialEq)]
pub struct OccupancyMap {
    pub width: usize,
    pub height: usize,
    pub resolution: f64,
    pub origin: Pose2,
    pub data: Vec<i8>,
}

impl OccupancyMap {
    pub fn validate(&self) -> Result<(), String> {
        if self.width == 0 || self.height == 0 {
            return Err(format!("map is empty ({}x{})", self.width, self.height));
        }
        if !(self.resolution.is_finite() && self.resolution > 0.0) {
            return Err(format!("map resolution {} is not > 0", self.resolution));
        }
        if self.data.len() != self.width * self.height {
            return Err(format!(
                "map has {} cells, expected {}x{}",
                self.data.len(),
                self.width,
                self.height
            ));
        }
        Ok(())
    }
}

const FAR: f64 = 1e20;

/// Squared distance transform of one line (Felzenszwalb & Huttenlocher): `d[q] = min_p (q - p)^2 + f[p]`.
fn transform_line(f: &[f64], d: &mut [f64], v: &mut [usize], z: &mut [f64]) {
    let n = f.len();
    let parabola = |q: usize| f[q] + (q * q) as f64;
    let mut k = 0;
    v[0] = 0;
    z[0] = f64::NEG_INFINITY;
    z[1] = f64::INFINITY;
    for q in 1..n {
        let mut s = (parabola(q) - parabola(v[k])) / (2.0 * (q as f64 - v[k] as f64));
        while s <= z[k] {
            k -= 1; // z[0] = -inf ends the loop before k underflows
            s = (parabola(q) - parabola(v[k])) / (2.0 * (q as f64 - v[k] as f64));
        }
        k += 1;
        v[k] = q;
        z[k] = s;
        z[k + 1] = f64::INFINITY;
    }
    k = 0;
    for (q, out) in d.iter_mut().enumerate() {
        while z[k + 1] < q as f64 {
            k += 1;
        }
        let dq = q as f64 - v[k] as f64;
        *out = dq * dq + f[v[k]];
    }
}

/// Squared Euclidean distance (in cells) from every cell to the nearest `true` cell; `FAR` (1e20) without any.
#[must_use]
pub fn squared_distance_transform(sites: &[bool], width: usize, height: usize) -> Vec<f64> {
    let mut grid: Vec<f64> = sites.iter().map(|&s| if s { 0.0 } else { FAR }).collect();
    let n = width.max(height);
    let (mut f, mut d, mut v, mut z) = (vec![0.0; n], vec![0.0; n], vec![0; n], vec![0.0; n + 1]);
    for x in 0..width {
        for y in 0..height {
            f[y] = grid[y * width + x];
        }
        transform_line(&f[..height], &mut d[..height], &mut v, &mut z);
        for y in 0..height {
            grid[y * width + x] = d[y];
        }
    }
    for y in 0..height {
        let row = &mut grid[y * width..(y + 1) * width];
        f[..width].copy_from_slice(row);
        transform_line(&f[..width], &mut d[..width], &mut v, &mut z);
        row.copy_from_slice(&d[..width]);
    }
    grid.iter().map(|&value| value.min(FAR)).collect()
}

/// Distances are stored in half cells, so 255 steps cover 6.4 m at 0.05 m cells.
const STEPS_PER_CELL: f64 = 2.0;

/// Per cell: the log-likelihood of a beam ending there, `ln(z_hit * N(d; sigma) + z_rand / max_range)`, with `d` the
/// distance to the nearest obstacle. The distance is stored quantised (u8, half cells) so the 4 M cells of the city
/// map fit in 4 MB; two lookup tables turn it into the log-likelihood (the sharp one for tracking, a blurred one for
/// the coarse relocalization search).
pub struct LikelihoodField {
    width: usize,
    height: usize,
    resolution: f64,
    origin: Pose2,
    cos: f64,
    sin: f64,
    distance: Vec<u8>,
    fine: [f32; 256],
    coarse: [f32; 256],
    /// log-likelihood of a beam ending outside the map (only the uniform part).
    outside: f32,
    /// Candidate positions of the relocalization search: free, known cells with enough clearance, `reloc_step` apart.
    candidates: Vec<(f64, f64)>,
}

fn table(params: &Params, sigma: f64, resolution: f64) -> [f32; 256] {
    let floor = params.z_rand / params.max_range;
    let mut out = [0f32; 256];
    for (step, value) in out.iter_mut().enumerate() {
        let d = step as f64 * resolution / STEPS_PER_CELL;
        #[allow(clippy::cast_possible_truncation)]
        let log_p = (params.z_hit * (-0.5 * d * d / (sigma * sigma)).exp() + floor).ln() as f32;
        *value = log_p;
    }
    out
}

impl LikelihoodField {
    pub fn new(map: &OccupancyMap, params: &Params) -> Result<Self, String> {
        map.validate()?;
        let (width, height, resolution) = (map.width, map.height, map.resolution);
        let occupied: Vec<bool> = map.data.iter().map(|&v| v >= OCCUPIED).collect();
        let squared = squared_distance_transform(&occupied, width, height);
        let distance: Vec<u8> = squared
            .iter()
            .map(|&d2| {
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let steps = (d2.sqrt() * STEPS_PER_CELL).round().min(255.0) as u8;
                steps
            })
            .collect();
        let (sin, cos) = map.origin.yaw.sin_cos();
        #[allow(clippy::cast_possible_truncation)]
        let outside = (params.z_rand / params.max_range).ln() as f32;

        let mut candidates = Vec::new();
        let size_x = width as f64 * resolution;
        let size_y = height as f64 * resolution;
        let min_clearance_sq = (params.min_clearance / resolution).powi(2);
        let mut cy = 0.5 * params.reloc_step;
        while cy < size_y {
            let mut cx = 0.5 * params.reloc_step;
            while cx < size_x {
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let cell = (cy / resolution) as usize * width + (cx / resolution) as usize;
                if map.data[cell] >= 0
                    && map.data[cell] < OCCUPIED
                    && squared[cell] >= min_clearance_sq
                {
                    candidates.push((
                        map.origin.x + cos * cx - sin * cy,
                        map.origin.y + sin * cx + cos * cy,
                    ));
                }
                cx += params.reloc_step;
            }
            cy += params.reloc_step;
        }

        Ok(Self {
            width,
            height,
            resolution,
            origin: map.origin,
            cos,
            sin,
            distance,
            fine: table(params, params.sigma_hit, resolution),
            coarse: table(params, params.reloc_sigma, resolution),
            outside,
            candidates,
        })
    }

    #[inline]
    fn cell(&self, x: f64, y: f64) -> Option<usize> {
        let dx = x - self.origin.x;
        let dy = y - self.origin.y;
        let lx = (self.cos * dx + self.sin * dy) / self.resolution;
        let ly = (-self.sin * dx + self.cos * dy) / self.resolution;
        if lx < 0.0 || ly < 0.0 {
            return None;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let (i, j) = (lx as usize, ly as usize);
        (i < self.width && j < self.height).then(|| j * self.width + i)
    }

    /// Log-likelihood of a beam ending at map point (x, y).
    #[inline]
    #[must_use]
    pub fn log_p(&self, x: f64, y: f64) -> f32 {
        self.cell(x, y)
            .map_or(self.outside, |c| self.fine[usize::from(self.distance[c])])
    }

    /// The same with the blurred field of the relocalization search.
    #[inline]
    #[must_use]
    pub fn log_p_coarse(&self, x: f64, y: f64) -> f32 {
        self.cell(x, y)
            .map_or(self.outside, |c| self.coarse[usize::from(self.distance[c])])
    }

    /// The best possible per-beam log-likelihood (a beam ending exactly on an obstacle).
    #[must_use]
    pub fn best_log_p(&self) -> f32 {
        self.fine[0]
    }

    /// m, distance from (x, y) to the nearest obstacle (quantised to half cells; `None` outside the map).
    #[must_use]
    pub fn clearance(&self, x: f64, y: f64) -> Option<f64> {
        self.cell(x, y)
            .map(|c| f64::from(self.distance[c]) * self.resolution / STEPS_PER_CELL)
    }

    #[must_use]
    pub fn candidates(&self) -> &[(f64, f64)] {
        &self.candidates
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Rng;

    #[test]
    fn distance_transform_matches_brute_force() {
        let mut rng = Rng::new(3);
        for &(w, h, density) in &[
            (1, 1, 0.5),
            (7, 5, 0.1),
            (13, 9, 0.3),
            (20, 1, 0.2),
            (1, 17, 0.2),
        ] {
            for _ in 0..10 {
                let sites: Vec<bool> = (0..w * h).map(|_| rng.uniform() < density).collect();
                let fast = squared_distance_transform(&sites, w, h);
                for y in 0..h {
                    for x in 0..w {
                        let mut best = FAR;
                        for sy in 0..h {
                            for sx in 0..w {
                                if sites[sy * w + sx] {
                                    let (dx, dy) = (x as f64 - sx as f64, y as f64 - sy as f64);
                                    best = best.min(dx * dx + dy * dy);
                                }
                            }
                        }
                        assert_eq!(fast[y * w + x], best, "{w}x{h} at ({x}, {y})");
                    }
                }
            }
        }
    }

    fn wall_map() -> OccupancyMap {
        // 4 m x 2 m at 0.1 m, origin (-1, -1); a wall along x = 1 m (column 20).
        let (width, height) = (40, 20);
        let mut data = vec![0i8; width * height];
        for y in 0..height {
            data[y * width + 20] = 100;
        }
        data[0] = -1;
        OccupancyMap {
            width,
            height,
            resolution: 0.1,
            origin: Pose2::new(-1.0, -1.0, 0.0),
            data,
        }
    }

    #[test]
    fn field_peaks_on_obstacles() {
        let params = Params::default();
        let field = LikelihoodField::new(&wall_map(), &params).unwrap();
        let on_wall = field.log_p(1.05, 0.0);
        let near = field.log_p(0.85, 0.0);
        let far = field.log_p(-0.5, 0.0);
        assert_eq!(on_wall, field.best_log_p());
        assert!(on_wall > near && near > far, "{on_wall} {near} {far}");
        assert!((field.clearance(0.55, 0.0).unwrap() - 0.5).abs() < 0.051);
        assert_eq!(field.log_p(10.0, 0.0), field.log_p(-10.0, 5.0));
        assert!(field.log_p(10.0, 0.0) <= far);
        // The coarse field falls off more slowly.
        assert!(field.log_p_coarse(0.65, 0.0) > field.log_p(0.65, 0.0));
    }

    #[test]
    fn rotated_origin() {
        // The same map turned by 90 degrees about the world origin: the wall now runs along y = 1 m.
        let params = Params::default();
        let mut map = wall_map();
        map.origin = Pose2::new(1.0, -1.0, std::f64::consts::FRAC_PI_2);
        let field = LikelihoodField::new(&map, &params).unwrap();
        assert_eq!(field.log_p(0.0, 1.05), field.best_log_p());
    }

    #[test]
    fn candidates_keep_clearance() {
        let params = Params::default();
        let field = LikelihoodField::new(&wall_map(), &params).unwrap();
        assert!(!field.candidates().is_empty());
        for &(x, y) in field.candidates() {
            assert!(field.clearance(x, y).unwrap() >= params.min_clearance - 0.05);
        }
        // The unknown corner cell is never a candidate.
        assert!(field
            .candidates()
            .iter()
            .all(|&(x, y)| !(x < -0.9 && y < -0.9)));
    }

    #[test]
    fn rejects_bad_maps() {
        let params = Params::default();
        let mut map = wall_map();
        map.data.pop();
        assert!(LikelihoodField::new(&map, &params).is_err());
        let mut map = wall_map();
        map.resolution = 0.0;
        assert!(LikelihoodField::new(&map, &params).is_err());
    }
}
