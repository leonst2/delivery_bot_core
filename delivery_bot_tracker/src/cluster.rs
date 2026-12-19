//! Euclidean clustering on a grid index. Two points belong to the same cluster when a chain of points connects them
//! with small enough gaps. The allowed gap grows with the distance from the sensor, because neighbouring LiDAR rays
//! spread apart (at a grazing angle, points on a cyclist 11 m away are 0.6 m apart). The result depends only on the
//! set of points, not on their order.

use std::collections::BTreeMap;

#[derive(Clone, Debug, PartialEq)]
pub struct Cluster {
    pub points: Vec<[f64; 2]>,
    pub centroid: [f64; 2],
    /// Largest distance of a point from the centroid.
    pub radius: f64,
    /// Diagonal of the axis-aligned bounding box (the length of a straight wall at any angle).
    pub extent: f64,
}

/// Total order on points, so clustering and every sum over points run in a fixed order.
pub fn sort_points(points: &mut [[f64; 2]]) {
    points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
}

fn find(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

/// Allowed gaps: `base` near the sensor, `per_meter` times the distance of the farther point further out.
#[derive(Clone, Copy, Debug)]
pub struct Tolerance {
    pub sensor: [f64; 2],
    pub base: f64,
    pub per_meter: f64,
}

impl Tolerance {
    /// The same gap everywhere.
    pub fn fixed(base: f64) -> Self {
        Self {
            sensor: [0.0, 0.0],
            base,
            per_meter: 0.0,
        }
    }

    fn at(&self, range: f64) -> f64 {
        self.base.max(self.per_meter * range)
    }
}

/// Clusters of `points` in the order of their first point. Sorts the points first.
///
/// The points are binned into square cells with a diagonal of `base`, so all points of one cell are connected
/// without comparing them. Two neighbouring cells are compared point by point only until the first close pair
/// joins them, or not at all when they are already joined. The clusters are the connected components, so this is
/// the same result as comparing every pair, at a fraction of the cost for dense clouds (stereo).
pub fn euclidean_clusters(points: &[[f64; 2]], tolerance: Tolerance) -> Vec<Cluster> {
    let mut points = points.to_vec();
    sort_points(&mut points);
    let ranges: Vec<f64> = points
        .iter()
        .map(|p| (p[0] - tolerance.sensor[0]).hypot(p[1] - tolerance.sensor[1]))
        .collect();
    let largest_gap = tolerance.at(ranges.iter().copied().fold(0.0, f64::max));
    // Without a positive base gap the cells are as large as the largest gap and their points are compared too.
    let within_cell_connected = tolerance.base > 0.0;
    // Slightly smaller than the exact size, so rounding can't put two points just over `base` apart in one cell.
    let cell_size = if within_cell_connected {
        tolerance.base / std::f64::consts::SQRT_2 * (1.0 - 1e-9)
    } else {
        largest_gap
    };
    let mut parent: Vec<usize> = (0..points.len()).collect();
    if cell_size > 0.0 && cell_size.is_finite() {
        connect_close_points(
            &points,
            &ranges,
            tolerance,
            cell_size,
            largest_gap,
            within_cell_connected,
            &mut parent,
        );
    }
    let mut groups: BTreeMap<usize, Vec<[f64; 2]>> = BTreeMap::new();
    for (i, point) in points.iter().enumerate() {
        let root = find(&mut parent, i);
        groups.entry(root).or_default().push(*point);
    }
    groups.into_values().map(cluster_stats).collect()
}

/// Joins `a` and `b`. The smaller index becomes the root, so roots are the first point of each cluster.
fn union(parent: &mut [usize], a: usize, b: usize) {
    let (ra, rb) = (find(parent, a), find(parent, b));
    parent[ra.max(rb)] = ra.min(rb);
}

struct Cell {
    /// Point indices in ascending order.
    points: Vec<usize>,
    /// Largest range of its points from the sensor.
    max_range: f64,
}

fn connect_close_points(
    points: &[[f64; 2]],
    ranges: &[f64],
    tolerance: Tolerance,
    cell_size: f64,
    largest_gap: f64,
    within_cell_connected: bool,
    parent: &mut [usize],
) {
    let close = |i: usize, j: usize| {
        let gap = tolerance.at(ranges[i].max(ranges[j]));
        let (p, q) = (points[i], points[j]);
        (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) <= gap * gap
    };
    // BTreeMap: cells are visited in a fixed order (the components do not depend on it anyway).
    let mut cells: BTreeMap<(i64, i64), Cell> = BTreeMap::new();
    for (i, p) in points.iter().enumerate() {
        let key = (
            (p[0] / cell_size).floor() as i64,
            (p[1] / cell_size).floor() as i64,
        );
        let cell = cells.entry(key).or_insert(Cell {
            points: Vec::new(),
            max_range: 0.0,
        });
        cell.points.push(i);
        cell.max_range = cell.max_range.max(ranges[i]);
    }
    // Cells farther apart than `reach` along an axis are more than the largest gap apart (one cell spare for
    // rounding).
    let reach = (largest_gap / cell_size).floor() as i64 + 1;
    // Half of the neighbourhood (each unordered pair of cells once), nearest offsets first.
    let mut offsets: Vec<(i64, i64)> = (-reach..=reach)
        .flat_map(|dx| (-reach..=reach).map(move |dy| (dx, dy)))
        .filter(|&offset| offset > (0, 0))
        .collect();
    offsets.sort_by_key(|&(dx, dy)| (dx * dx + dy * dy, dx, dy));
    for (key, cell) in &cells {
        let first = cell.points[0];
        if within_cell_connected {
            for &i in &cell.points[1..] {
                union(parent, first, i);
            }
        } else {
            for (k, &i) in cell.points.iter().enumerate() {
                for &j in &cell.points[k + 1..] {
                    if close(i, j) {
                        union(parent, i, j);
                    }
                }
            }
        }
        for &(dx, dy) in &offsets {
            let Some(other) = cells.get(&(key.0 + dx, key.1 + dy)) else {
                continue;
            };
            // The nearest points of the two cells are at least about this far apart (shrunk for rounding).
            let gx = (dx.abs() - 1).max(0) as f64 * cell_size * (1.0 - 1e-9);
            let gy = (dy.abs() - 1).max(0) as f64 * cell_size * (1.0 - 1e-9);
            let gap = tolerance.at(cell.max_range.max(other.max_range));
            if gx * gx + gy * gy > gap * gap {
                continue;
            }
            if within_cell_connected {
                if find(parent, first) == find(parent, other.points[0]) {
                    continue;
                }
                if let Some((i, j)) = first_close_pair(&cell.points, &other.points, close) {
                    union(parent, i, j);
                }
            } else {
                for &i in &cell.points {
                    for &j in &other.points {
                        if close(i, j) {
                            union(parent, i, j);
                        }
                    }
                }
            }
        }
    }
}

fn first_close_pair(
    a: &[usize],
    b: &[usize],
    close: impl Fn(usize, usize) -> bool,
) -> Option<(usize, usize)> {
    a.iter()
        .flat_map(|&i| b.iter().map(move |&j| (i, j)))
        .find(|&(i, j)| close(i, j))
}

fn cluster_stats(points: Vec<[f64; 2]>) -> Cluster {
    let n = points.len() as f64;
    let centroid = [
        points.iter().map(|p| p[0]).sum::<f64>() / n,
        points.iter().map(|p| p[1]).sum::<f64>() / n,
    ];
    let radius = points
        .iter()
        .map(|p| (p[0] - centroid[0]).hypot(p[1] - centroid[1]))
        .fold(0.0, f64::max);
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in &points {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    Cluster {
        extent: (hi[0] - lo[0]).hypot(hi[1] - lo[1]),
        points,
        centroid,
        radius,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn separates_groups_by_the_tolerance() {
        let points = [
            [0.0, 0.0],
            [0.3, 0.0],
            [0.6, 0.0],
            [5.0, 5.0],
            [5.0, 5.2],
            [1.0, 0.0],
        ];
        let clusters = euclidean_clusters(&points, Tolerance::fixed(0.35));
        assert_eq!(clusters.len(), 3);
        assert_eq!(clusters[0].points.len(), 3);
        assert!((clusters[0].centroid[0] - 0.3).abs() < 1e-12);
        assert!((clusters[0].extent - 0.6).abs() < 1e-12);
        assert_eq!(clusters[1].points, vec![[1.0, 0.0]]);
        assert!((clusters[2].centroid[1] - 5.1).abs() < 1e-12);
    }

    #[test]
    fn chains_across_grid_cells() {
        // A diagonal line of points 0.3 apart: one cluster although it spans many cells.
        let points: Vec<[f64; 2]> = (0..20).map(|k| [k as f64 * 0.2, k as f64 * 0.2]).collect();
        let clusters = euclidean_clusters(&points, Tolerance::fixed(0.3));
        assert_eq!(clusters.len(), 1);
        assert!((clusters[0].extent - (19.0 * 0.2) * 2f64.sqrt()).abs() < 1e-9);
    }

    #[test]
    fn result_does_not_depend_on_the_input_order() {
        let mut points: Vec<[f64; 2]> = (0..60)
            .map(|k| [((k * 37) % 23) as f64 * 0.21, ((k * 11) % 7) as f64 * 0.4])
            .collect();
        let a = euclidean_clusters(&points, Tolerance::fixed(0.35));
        points.reverse();
        points.rotate_left(17);
        assert_eq!(a, euclidean_clusters(&points, Tolerance::fixed(0.35)));
    }

    #[test]
    fn the_gap_grows_with_range() {
        let tolerance = Tolerance {
            sensor: [0.0, 0.0],
            base: 0.35,
            per_meter: 0.05,
        };
        // 0.5 m apart: separate at 2 m, one cluster at 11 m (allowed gap 0.55 m).
        assert_eq!(
            euclidean_clusters(&[[2.0, 0.0], [2.0, 0.5]], tolerance).len(),
            2
        );
        assert_eq!(
            euclidean_clusters(&[[11.0, 0.0], [11.0, 0.5]], tolerance).len(),
            1
        );
    }

    #[test]
    fn handles_no_points() {
        assert!(euclidean_clusters(&[], Tolerance::fixed(0.35)).is_empty());
    }

    /// Every pair compared: the definition the grid version must match.
    fn reference(points: &[[f64; 2]], tolerance: Tolerance) -> Vec<Cluster> {
        let mut points = points.to_vec();
        sort_points(&mut points);
        let range = |p: &[f64; 2]| (p[0] - tolerance.sensor[0]).hypot(p[1] - tolerance.sensor[1]);
        let mut parent: Vec<usize> = (0..points.len()).collect();
        for i in 0..points.len() {
            for j in i + 1..points.len() {
                let gap = tolerance.at(range(&points[i]).max(range(&points[j])));
                let (p, q) = (points[i], points[j]);
                if (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) <= gap * gap {
                    union(&mut parent, i, j);
                }
            }
        }
        let mut groups: BTreeMap<usize, Vec<[f64; 2]>> = BTreeMap::new();
        for (i, point) in points.iter().enumerate() {
            let root = find(&mut parent, i);
            groups.entry(root).or_default().push(*point);
        }
        groups.into_values().map(cluster_stats).collect()
    }

    /// Fixed-seed linear congruential generator in [0, 1): repeatable test clouds without a random crate.
    fn lcg(seed: u64) -> impl FnMut() -> f64 {
        let mut state = seed;
        move || {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (state >> 11) as f64 / (1u64 << 53) as f64
        }
    }

    /// Dense blobs (stereo-like), sparse scatter and a gapped line, around a sensor away from the origin.
    fn mixed_cloud(seed: u64) -> Vec<[f64; 2]> {
        let mut next = lcg(seed);
        let mut points = Vec::new();
        for _ in 0..6 {
            let (cx, cy, size) = (
                100.0 + 20.0 * next(),
                30.0 + 20.0 * next(),
                0.2 + 1.5 * next(),
            );
            for _ in 0..150 {
                points.push([cx + size * next(), cy + size * next()]);
            }
        }
        for _ in 0..300 {
            points.push([100.0 + 20.0 * next(), 30.0 + 20.0 * next()]);
        }
        for k in 0..40 {
            points.push([105.0 + 0.3 * k as f64 + 0.25 * next(), 45.0]);
        }
        points
    }

    #[test]
    fn matches_comparing_every_pair() {
        let tolerances = [
            Tolerance::fixed(0.35),
            Tolerance {
                sensor: [110.0, 40.0],
                base: 0.35,
                per_meter: 0.05,
            },
            Tolerance {
                sensor: [100.0, 30.0],
                base: 0.1,
                per_meter: 0.08,
            },
            // No base gap: the fallback that compares points within a cell too.
            Tolerance {
                sensor: [110.0, 40.0],
                base: 0.0,
                per_meter: 0.05,
            },
        ];
        for seed in 1..=5 {
            let points = mixed_cloud(seed);
            for tolerance in tolerances {
                assert_eq!(
                    euclidean_clusters(&points, tolerance),
                    reference(&points, tolerance),
                    "seed {seed}, {tolerance:?}"
                );
            }
        }
    }

    #[test]
    fn points_exactly_one_gap_apart_join() {
        // On the boundary in x, in y and diagonally, where the grid's cell arithmetic rounds.
        let gap = 0.35;
        let d = gap / std::f64::consts::SQRT_2;
        for pair in [
            [[0.0, 0.0], [gap, 0.0]],
            [[1.0, -2.0], [1.0, -2.0 + gap]],
            [[3.0, 3.0], [3.0 + d, 3.0 + d]],
        ] {
            let tolerance = Tolerance::fixed(gap);
            assert_eq!(
                euclidean_clusters(&pair, tolerance),
                reference(&pair, tolerance)
            );
        }
    }
}
