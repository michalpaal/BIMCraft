//! Shapes fitted to a scan's points: what Scan to Model finds walls, floors and ceilings by ([scan to model](../../../../docs/areas/scan-to-model.md)).
//! Points thinned to one a cube, a grid to find each one's neighbours, each one's normal and how flat it lies among them
//! (principal components), and planes and lines fitted by least squares. All of it is in mm, and the same every run.

use std::collections::HashMap;

use rayon::prelude::*;

/// The most points fitting takes at once: past it a caller thins them first.
pub const MAX_FIT_POINTS: usize = 50_000_000;

/// A symmetric 3×3 matrix's eigenvalues, smallest first, and each one's unit vector (Jacobi's rotations).
pub fn eigen(m: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut a = m;
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..50 {
        let (mut p, mut q) = (0, 1);
        for i in 0..3 {
            for j in i + 1..3 {
                if a[i][j].abs() > a[p][q].abs() {
                    (p, q) = (i, j);
                }
            }
        }
        let scale = a[0][0].abs() + a[1][1].abs() + a[2][2].abs();
        if a[p][q].abs() <= 1e-15 * scale.max(f64::MIN_POSITIVE) {
            break;
        }
        let theta = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
        let (s, c) = theta.sin_cos();
        let mut b = a;
        for k in 0..3 {
            b[k][p] = c * a[k][p] - s * a[k][q];
            b[k][q] = s * a[k][p] + c * a[k][q];
        }
        let mut d = b;
        for k in 0..3 {
            d[p][k] = c * b[p][k] - s * b[q][k];
            d[q][k] = s * b[p][k] + c * b[q][k];
        }
        a = d;
        for row in &mut v {
            let (x, y) = (row[p], row[q]);
            row[p] = c * x - s * y;
            row[q] = s * x + c * y;
        }
    }
    let mut order = [0, 1, 2];
    order.sort_by(|&i, &j| a[i][i].total_cmp(&a[j][j]));
    let values = order.map(|i| a[i][i]);
    let vectors = order.map(|i| [v[0][i], v[1][i], v[2][i]]);
    (values, vectors)
}

/// The middle of `points` and their covariance about it; none for none.
fn spread<P: Copy + Into<[f64; 3]>>(points: impl Iterator<Item = P> + Clone) -> Option<([f64; 3], [[f64; 3]; 3])> {
    let (mut n, mut sum) = (0.0, [0.0; 3]);
    for p in points.clone() {
        let p: [f64; 3] = p.into();
        n += 1.0;
        for k in 0..3 {
            sum[k] += p[k];
        }
    }
    if n == 0.0 {
        return None;
    }
    let mid = sum.map(|v| v / n);
    let mut m = [[0.0; 3]; 3];
    for p in points {
        let p: [f64; 3] = p.into();
        let d = [p[0] - mid[0], p[1] - mid[1], p[2] - mid[2]];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += d[i] * d[j];
            }
        }
    }
    Some((mid, m.map(|r| r.map(|v| v / n))))
}

#[derive(Clone, Copy)]
struct F([f32; 3]);
impl From<F> for [f64; 3] {
    fn from(p: F) -> [f64; 3] {
        p.0.map(f64::from)
    }
}

/// A plane fitted to points: a point on it (their middle), its unit normal, and how far they lie from it (root mean square, mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    pub at: [f64; 3],
    pub normal: [f64; 3],
    pub rms: f64,
}

impl Plane {
    /// How far `p` is from it, signed by its normal, mm.
    pub fn distance(&self, p: [f64; 3]) -> f64 {
        (0..3).map(|k| (p[k] - self.at[k]) * self.normal[k]).sum()
    }
}

/// The plane through `points` by least squares, its normal pointing up (or to +x, +y when it stands); none for fewer than three
/// or points on a line.
pub fn fit_plane(points: &[[f32; 3]]) -> Option<Plane> {
    if points.len() < 3 || points.len() > MAX_FIT_POINTS {
        return None;
    }
    let (at, m) = spread(points.iter().map(|p| F(*p)))?;
    let (values, vectors) = eigen(m);
    if values[1].is_nan() || values[1] <= 1e-9 {
        return None;
    }
    let mut normal = vectors[0];
    let lead = if normal[2].abs() >= 0.5 {
        2
    } else if normal[0].abs() >= normal[1].abs() {
        0
    } else {
        1
    };
    if normal[lead] < 0.0 {
        normal = normal.map(|v| -v);
    }
    Some(Plane { at, normal, rms: values[0].max(0.0).sqrt() })
}

/// The plane through `points` (mm, f64) by least squares, as [`fit_plane`] fits it; none for fewer than three or points on a
/// line.
pub fn fit_plane_of(points: &[[f64; 3]]) -> Option<Plane> {
    if points.len() < 3 || points.len() > MAX_FIT_POINTS {
        return None;
    }
    let (at, m) = spread(points.iter().copied())?;
    let (values, vectors) = eigen(m);
    if values[1].is_nan() || values[1] <= 1e-9 {
        return None;
    }
    let mut normal = vectors[0];
    let lead = if normal[2].abs() >= 0.5 {
        2
    } else if normal[0].abs() >= normal[1].abs() {
        0
    } else {
        1
    };
    if normal[lead] < 0.0 {
        normal = normal.map(|v| -v);
    }
    Some(Plane { at, normal, rms: values[0].max(0.0).sqrt() })
}

/// A line fitted to points seen from above: a point on it (their middle), its unit direction, where they begin and end along it
/// from that point, and how far they lie from it (root mean square, mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    pub at: [f64; 2],
    pub dir: [f64; 2],
    pub from: f64,
    pub to: f64,
    pub rms: f64,
}

impl Line {
    /// How far `p` is from it, signed (left of its direction positive), mm.
    pub fn offset(&self, p: [f64; 2]) -> f64 {
        -(p[0] - self.at[0]) * self.dir[1] + (p[1] - self.at[1]) * self.dir[0]
    }

    /// Where `p` falls along it from its point, mm.
    pub fn along(&self, p: [f64; 2]) -> f64 {
        (p[0] - self.at[0]) * self.dir[0] + (p[1] - self.at[1]) * self.dir[1]
    }
}

/// The line through `points` by least squares, pointing east (or north when it runs north–south); none for fewer than two or
/// all on one spot.
pub fn fit_line(points: &[[f64; 2]]) -> Option<Line> {
    if points.len() < 2 || points.len() > MAX_FIT_POINTS {
        return None;
    }
    let n = points.len() as f64;
    let at = [points.iter().map(|p| p[0]).sum::<f64>() / n, points.iter().map(|p| p[1]).sum::<f64>() / n];
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for p in points {
        let (dx, dy) = (p[0] - at[0], p[1] - at[1]);
        xx += dx * dx;
        xy += dx * dy;
        yy += dy * dy;
    }
    if xx + yy <= 1e-9 {
        return None;
    }
    let angle = 0.5 * (2.0 * xy).atan2(xx - yy);
    let mut dir = [angle.cos(), angle.sin()];
    if dir[0] < -1e-9 || (dir[0].abs() <= 1e-9 && dir[1] < 0.0) {
        dir = dir.map(|v| -v);
    }
    let mut line = Line { at, dir, from: 0.0, to: 0.0, rms: 0.0 };
    let (mut from, mut to, mut sq) = (f64::INFINITY, f64::NEG_INFINITY, 0.0);
    for p in points {
        let t = line.along(*p);
        from = from.min(t);
        to = to.max(t);
        sq += line.offset(*p).powi(2);
    }
    line.from = from;
    line.to = to;
    line.rms = (sq / n).sqrt();
    Some(line)
}

fn key(p: [f32; 3], cube: f64) -> (i64, i64, i64) {
    let k = |v: f32| (f64::from(v) / cube).floor() as i64;
    (k(p[0]), k(p[1]), k(p[2]))
}

/// `points` thinned to the first in each cube `cube` mm wide, in their order; all of them for no cube.
pub fn thin(points: &[[f32; 3]], cube: f64) -> Vec<[f32; 3]> {
    thin_kept(points, cube).into_iter().filter_map(|i| points.get(i).copied()).collect()
}

/// Which of `points` [`thin`] keeps, in order: so what goes with each point (its intensity) can be kept with it.
pub fn thin_kept(points: &[[f32; 3]], cube: f64) -> Vec<usize> {
    if !(cube.is_finite() && cube > 0.0) {
        return (0..points.len()).collect();
    }
    let mut seen = std::collections::HashSet::with_capacity(points.len() / 4);
    (0..points.len()).filter(|&i| seen.insert(key(points[i], cube))).collect()
}

/// Points in cubes `cell` mm wide: their neighbours found by looking only in the cubes round them.
pub struct Grid<'a> {
    points: &'a [[f32; 3]],
    cell: f64,
    cells: HashMap<(i64, i64, i64), Vec<u32>>,
}

impl<'a> Grid<'a> {
    pub fn new(points: &'a [[f32; 3]], cell: f64) -> Grid<'a> {
        let cell = if cell.is_finite() && cell > 0.0 { cell } else { 1.0 };
        let mut cells: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
        for (i, p) in points.iter().enumerate().take(u32::MAX as usize) {
            cells.entry(key(*p, cell)).or_default().push(i as u32);
        }
        Grid { points, cell, cells }
    }

    /// The points within `r` of `p`, `r` no more than its cell.
    pub fn near(&self, p: [f32; 3], r: f64) -> impl Iterator<Item = [f32; 3]> + Clone + '_ {
        let (x, y, z) = key(p, self.cell);
        let r2 = r * r;
        (-1..=1)
            .flat_map(move |i| (-1..=1).flat_map(move |j| (-1..=1).map(move |k| (x + i, y + j, z + k))))
            .filter_map(|c| self.cells.get(&c))
            .flatten()
            .filter_map(|&i| self.points.get(i as usize).copied())
            .filter(move |q| (0..3).map(|k| f64::from(q[k] - p[k]).powi(2)).sum::<f64>() <= r2)
    }
}

/// A point's normal among its neighbours and how flat they lie: the smallest of their spread's three parts over the sum
/// (nought on a plane, a third for points scattered every way).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Normal {
    pub normal: [f32; 3],
    pub curvature: f32,
}

/// Each point's [`Normal`] among those within `r` of it, none where it has fewer than five; on every core.
pub fn normals(points: &[[f32; 3]], r: f64) -> Vec<Option<Normal>> {
    let grid = Grid::new(points, r);
    points
        .par_iter()
        .map(|p| {
            let near = grid.near(*p, r);
            if near.clone().take(5).count() < 5 {
                return None;
            }
            let (_, m) = spread(near.map(F))?;
            let (values, vectors) = eigen(m);
            let sum = values.iter().sum::<f64>();
            if sum.is_nan() || sum <= 0.0 {
                return None;
            }
            let n = vectors[0];
            let n = if n[2] < 0.0 { n.map(|v| -v) } else { n };
            Some(Normal { normal: n.map(|v| v as f32), curvature: (values[0].max(0.0) / sum) as f32 })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A plane's points a step apart, `lift` mm up for each mm east, with a millimetre of noise the same every time.
    fn sloped(n: usize, step: f32, lift: f32) -> Vec<[f32; 3]> {
        let noise = |i: usize| ((i.wrapping_mul(2_654_435_761) % 1000) as f32 / 1000.0 - 0.5) * 2.0;
        (0..n * n)
            .map(|i| {
                let (x, y) = ((i % n) as f32 * step, (i / n) as f32 * step);
                [x, y, 1010.0 + x * lift + noise(i)]
            })
            .collect()
    }

    #[test]
    fn eigen_finds_the_axes_of_a_spread() {
        let (values, vectors) = eigen([[4.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 9.0]]);
        assert_eq!(values, [1.0, 4.0, 9.0]);
        assert_eq!(vectors[0].map(f64::abs), [0.0, 1.0, 0.0]);
        // Turned 45° about z: the same values.
        let (values, vectors) = eigen([[2.5, 1.5, 0.0], [1.5, 2.5, 0.0], [0.0, 0.0, 9.0]]);
        assert!((values[0] - 1.0).abs() < 1e-9 && (values[1] - 4.0).abs() < 1e-9 && (values[2] - 9.0).abs() < 1e-9, "{values:?}");
        assert!((vectors[0][0].abs() - 0.5_f64.sqrt()).abs() < 1e-9 && (vectors[0][0] + vectors[0][1]).abs() < 1e-9, "{vectors:?}");
    }

    #[test]
    fn a_plane_is_fitted_through_noisy_points_its_normal_up() {
        let level = fit_plane(&sloped(50, 40.0, 0.0)).unwrap();
        assert!(level.normal[2] > 0.999_99 && (level.at[2] - 1010.0).abs() < 0.1 && level.rms < 1.0, "{level:?}");
        // A ramp of 1 in 10: its normal leans back from east.
        let ramp = fit_plane(&sloped(50, 40.0, 0.1)).unwrap();
        let want = [-0.1, 0.0, 1.0].map(|v: f64| v / 1.01_f64.sqrt());
        assert!((0..3).all(|k| (ramp.normal[k] - want[k]).abs() < 1e-3), "{ramp:?}");
        assert!(ramp.distance([0.0, 0.0, 2000.0]) > 900.0);
        // A wall stands: its normal lies flat.
        let wall: Vec<[f32; 3]> = sloped(50, 40.0, 0.0).iter().map(|p| [p[2], p[0], p[1]]).collect();
        let wall = fit_plane(&wall).unwrap();
        assert!(wall.normal[0] > 0.999_99, "{wall:?}");
        // Too few, or on a line: no plane.
        assert_eq!(fit_plane(&[[0.0; 3], [1.0, 0.0, 0.0]]), None);
        assert_eq!(fit_plane(&[[0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0], [3.0, 0.0, 0.0]]), None);
    }

    #[test]
    fn a_line_is_fitted_with_its_ends_and_how_far_its_points_stray() {
        let pts: Vec<[f64; 2]> = (0..=100).map(|i| [1000.0 + i as f64 * 30.0, 500.0 + if i % 2 == 0 { 2.0 } else { -2.0 }]).collect();
        let l = fit_line(&pts).unwrap();
        assert!(l.dir[0] > 0.999_99 && (l.at[1] - 500.0).abs() < 0.1, "{l:?}");
        assert!((l.to - l.from - 3000.0).abs() < 0.1 && (l.rms - 2.0).abs() < 0.01, "{l:?}");
        assert!((l.offset([2000.0, 600.0]) - 100.0).abs() < 0.1);
        // Running north it points north; either way round the same.
        let north: Vec<[f64; 2]> = (0..10).map(|i| [0.0, -(i as f64) * 100.0]).collect();
        let dir = fit_line(&north).unwrap().dir;
        assert!(dir[0].abs() < 1e-9 && (dir[1] - 1.0).abs() < 1e-9, "{dir:?}");
        assert_eq!(fit_line(&[[5.0, 5.0], [5.0, 5.0]]), None);
    }

    #[test]
    fn thinning_keeps_one_point_a_cube_and_the_grid_finds_neighbours_within_reach() {
        let pts = sloped(100, 10.0, 0.0);
        let thin = thin(&pts, 50.0);
        assert_eq!(thin.len(), 400, "five points of a hundred a side to each 50 mm square");
        assert_eq!(super::thin(&pts, 0.0).len(), pts.len());
        let grid = Grid::new(&pts, 25.0);
        let near: Vec<[f32; 3]> = grid.near([500.0, 500.0, 1010.0], 25.0).collect();
        // Within 25 mm of a point of a 10 mm lattice: the points of a disc of radius 2.5 steps, noise aside.
        assert!((17..=25).contains(&near.len()), "{}", near.len());
    }

    #[test]
    fn normals_are_flat_on_a_plane_and_round_where_points_scatter() {
        let pts = sloped(60, 10.0, 0.0);
        let n = normals(&pts, 40.0);
        let mid = n[30 * 60 + 30].unwrap();
        assert!(mid.normal[2] > 0.99 && mid.curvature < 0.01, "{mid:?}");
        // A corner: two planes meeting, its normal no longer either's, the points far from flat.
        let mut corner = pts.clone();
        corner.extend(sloped(60, 10.0, 0.0).iter().map(|p| [300.0, p[0] - 300.0, p[1] + 710.0]));
        let n = normals(&corner, 40.0);
        let edge = corner.iter().position(|p| (p[0] - 300.0).abs() < 1.0 && (p[1] - 100.0).abs() < 1.0).unwrap();
        assert!(n[edge].unwrap().curvature > 0.05, "{:?}", n[edge]);
        // A point alone has none.
        assert_eq!(normals(&[[0.0; 3]], 10.0), vec![None]);
    }
}
