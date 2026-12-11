//! The ground a scan shows, as survey points a toposolid takes ([scan to model](../../../../docs/areas/scan-to-model.md#terrain)):
//! each cell's lowest point, those standing over the ground around them (a car, a tree's crown, a roof nothing is seen under)
//! left out, thinned to what a toposolid's shape holds.

use std::collections::{HashMap, HashSet};

use super::roofs::{self, ROOF_CELL};
use crate::geom::{self, P2};
use crate::model::{MAX_SHAPE_POINTS, Model, PointCloud};
use crate::progress::Progress;

/// The ground is read in cells this wide, mm: each one's lowest point.
pub const GROUND_CELL: f64 = 500.0;
/// How steeply the ground may rise between two of its points (rise over run): what stands over the lowest ground around it by
/// more than this, and [`STEP`], is no ground.
const SLOPE: f64 = 0.3;
/// What may stand over the ground the slope allows and still be ground (a kerb, a step, the scan's noise), mm.
const STEP: f64 = 300.0;
/// A roof nothing is seen under: its cell's lowest point within this of its top, mm.
const SEEN_UNDER: f64 = 1000.0;
/// The most survey points made, under what a toposolid's shape holds ([`MAX_SHAPE_POINTS`]).
const MOST_POINTS: usize = 1500;
/// The survey points' cells: this wide at least, wider until they are few enough, mm.
const POINT_CELL: f64 = 1000.0;
/// The most ground cells looked at, the grid round them included.
const MOST_GRID: usize = 25_000_000;

type Cell = (i64, i64);

/// The ground found.
#[derive(Clone, Debug, Default)]
pub struct Terrain {
    /// Survey points, project coordinates, mm: one for each cell `cell` mm wide that has ground, at its ground's median.
    pub points: Vec<[f64; 3]>,
    /// Round them in plan, counter-clockwise: the hull of their cells.
    pub boundary: Vec<[f64; 2]>,
    /// How wide the survey points' cells are, mm.
    pub cell: f64,
    /// The ground cells ([`GROUND_CELL`]) read, and kept as ground.
    pub cells: usize,
    pub kept: usize,
    /// Left out: under a roof nothing is seen under, and standing over the ground around.
    pub under_roofs: usize,
    pub above: usize,
}

/// The ground of the scan `pc` places, read `spacing` mm apart.
pub fn terrain(model: &Model, pc: &PointCloud, spacing: f64, progress: Option<&Progress>) -> Result<Terrain, String> {
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    if let Some(p) = progress {
        p.stage("Reading the scan's ground", 0);
    }
    let (lo, hi) = cloud.bounds();
    let read = cloud.points_in(lo, hi, spacing, super::READ_MOST, progress)?;
    let place = model.cloud_place(pc);
    let mut lows: HashMap<Cell, [f64; 3]> = HashMap::new();
    let mut tops: HashMap<Cell, [f64; 3]> = HashMap::new();
    for p in &read {
        let q = place(*p);
        if !q.iter().all(|v| v.is_finite()) {
            continue;
        }
        let g = cell(q, GROUND_CELL);
        if lows.len() < MOST_GRID || lows.contains_key(&g) {
            let e = lows.entry(g).or_insert([q[0], q[1], f64::INFINITY]);
            if q[2] < e[2] {
                *e = q;
            }
        }
        let t = cell(q, ROOF_CELL);
        if tops.len() < MOST_GRID || tops.contains_key(&t) {
            let e = tops.entry(t).or_insert([q[0], q[1], f64::NEG_INFINITY]);
            if q[2] > e[2] {
                *e = q;
            }
        }
    }
    drop(read);
    if let Some(p) = progress {
        p.stage("Finding the roofs over it", 0);
    }
    // The roofs' cells, each with its top: where nothing is seen under one, its lowest point is the roof.
    let found = roofs::from_tops(&tops, 2.0, None);
    let mut roofed: HashMap<Cell, f64> = HashMap::new();
    for r in &found.roofs {
        for (c, _) in &r.cells {
            if let Some(t) = tops.get(&(c[0], c[1])) {
                let g = cell(*t, GROUND_CELL);
                let e = roofed.entry(g).or_insert(f64::INFINITY);
                *e = e.min(t[2]);
            }
        }
    }
    drop(tops);
    if let Some(p) = progress {
        p.stage("Finding the ground", 0);
    }
    Ok(from_lows(&lows, &roofed))
}

/// The ground among `lows` (each [`GROUND_CELL`] cell's lowest point), with `roofed` (the cells under a roof, with its top
/// there) left out where the lowest point is the roof's.
pub(crate) fn from_lows(lows: &HashMap<Cell, [f64; 3]>, roofed: &HashMap<Cell, f64>) -> Terrain {
    let cells = lows.len();
    let mut under_roofs = 0;
    let candidates: HashMap<Cell, [f64; 3]> = lows
        .iter()
        .filter(|(c, p)| {
            let hidden = roofed.get(c).is_some_and(|top| p[2] > top - SEEN_UNDER);
            under_roofs += usize::from(hidden);
            !hidden
        })
        .map(|(c, p)| (*c, *p))
        .collect();
    let ground = on_ground(&candidates);
    let kept = ground.len();
    let above = candidates.len() - kept;
    let (points, boundary, cell) = survey(&ground);
    Terrain { points, boundary, cell, cells, kept, under_roofs, above }
}

/// The cell of `p` among cells `size` wide.
fn cell(p: [f64; 3], size: f64) -> Cell {
    ((p[0] / size).floor() as i64, (p[1] / size).floor() as i64)
}

/// Those of `lows` within [`STEP`] of the ground the others allow: the lowest each one's height less [`SLOPE`] times the
/// distance from it would put there (the lower envelope of upturned cones, swept over the grid twice, as a chamfer distance
/// is).
fn on_ground(lows: &HashMap<Cell, [f64; 3]>) -> HashMap<Cell, [f64; 3]> {
    let (Some(x0), Some(x1), Some(y0), Some(y1)) =
        (lows.keys().map(|c| c.0).min(), lows.keys().map(|c| c.0).max(), lows.keys().map(|c| c.1).min(), lows.keys().map(|c| c.1).max())
    else {
        return HashMap::new();
    };
    let (w, h) = ((x1 - x0 + 1) as usize, (y1 - y0 + 1) as usize);
    if w.saturating_mul(h) > MOST_GRID {
        return HashMap::new();
    }
    let mut g = vec![f64::INFINITY; w * h];
    for (c, p) in lows {
        if let Some(v) = g.get_mut((c.1 - y0) as usize * w + (c.0 - x0) as usize) {
            *v = p[2];
        }
    }
    let (straight, diagonal) = (SLOPE * GROUND_CELL, SLOPE * GROUND_CELL * std::f64::consts::SQRT_2);
    let at = |g: &[f64], x: i64, y: i64| -> f64 {
        if x < 0 || y < 0 || x >= w as i64 || y >= h as i64 {
            return f64::INFINITY;
        }
        g.get(y as usize * w + x as usize).copied().unwrap_or(f64::INFINITY)
    };
    for pass in [false, true] {
        let ys: Vec<i64> = if pass { (0..h as i64).rev().collect() } else { (0..h as i64).collect() };
        let xs: Vec<i64> = if pass { (0..w as i64).rev().collect() } else { (0..w as i64).collect() };
        let d: i64 = if pass { 1 } else { -1 };
        for &y in &ys {
            for &x in &xs {
                let best = at(&g, x, y)
                    .min(at(&g, x + d, y) + straight)
                    .min(at(&g, x, y + d) + straight)
                    .min(at(&g, x + d, y + d) + diagonal)
                    .min(at(&g, x - d, y + d) + diagonal);
                if let Some(v) = g.get_mut(y as usize * w + x as usize) {
                    *v = best;
                }
            }
        }
    }
    lows.iter().filter(|(c, p)| p[2] <= at(&g, c.0 - x0, c.1 - y0) + STEP).map(|(c, p)| (*c, *p)).collect()
}

/// Survey points of `ground`: for each cell (at least [`POINT_CELL`] wide, wider until there are at most [`MOST_POINTS`]),
/// the ground point at its median height; the hull of their cells round them; and the cells' width.
fn survey(ground: &HashMap<Cell, [f64; 3]>) -> (Vec<[f64; 3]>, Vec<[f64; 2]>, f64) {
    let most = MOST_POINTS.min(MAX_SHAPE_POINTS);
    let mut size = POINT_CELL;
    loop {
        let mut by: HashMap<Cell, Vec<[f64; 3]>> = HashMap::new();
        for p in ground.values() {
            by.entry(cell(*p, size)).or_default().push(*p);
        }
        if by.len() <= most || size > 1e6 {
            let mut keys: Vec<Cell> = by.keys().copied().collect();
            keys.sort_unstable();
            let mut points = Vec::with_capacity(keys.len());
            let mut corners: HashSet<(i64, i64)> = HashSet::new();
            for k in keys {
                let Some(v) = by.get_mut(&k) else { continue };
                v.sort_by(|a, b| a[2].total_cmp(&b[2]));
                if let Some(p) = v.get(v.len() / 2) {
                    points.push(*p);
                }
                for (a, b) in [(0, 0), (1, 0), (1, 1), (0, 1)] {
                    corners.insert((k.0 + a, k.1 + b));
                }
            }
            let hull = geom::hull(corners.into_iter().map(|(x, y)| P2(x as f64 * size, y as f64 * size)).collect());
            let boundary = if hull.len() >= 3 { hull.into_iter().map(|q| [q.0, q.1]).collect() } else { Vec::new() };
            return (points, boundary, size);
        }
        size *= 1.25;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Lows over `rect` (mm) at each cell's middle, `z` high.
    fn lows(rect: [f64; 4], z: impl Fn(f64, f64) -> f64) -> HashMap<Cell, [f64; 3]> {
        let mut t = HashMap::new();
        let (c0, c1) = (cell([rect[0], rect[1], 0.0], GROUND_CELL), cell([rect[2] - 1.0, rect[3] - 1.0, 0.0], GROUND_CELL));
        for i in c0.0..=c1.0 {
            for j in c0.1..=c1.1 {
                let m = [(i as f64 + 0.5) * GROUND_CELL, (j as f64 + 0.5) * GROUND_CELL];
                t.insert((i, j), [m[0], m[1], z(m[0], m[1])]);
            }
        }
        t
    }

    #[test]
    fn sloping_ground_is_kept_and_a_car_on_it_left_out() {
        // A 40 m by 30 m yard rising 1 in 10 to the north, a car's roof 1.5 m over it.
        let mut g = lows([0.0, 0.0, 40_000.0, 30_000.0], |_, y| 100.0 + y * 0.1);
        let car = lows([10_000.0, 10_000.0, 14_500.0, 12_000.0], |_, y| 1600.0 + y * 0.1);
        let in_car = car.len();
        g.extend(car);
        let t = from_lows(&g, &HashMap::new());
        assert_eq!(t.above, in_car, "{t:?}");
        assert_eq!(t.kept, g.len() - in_car);
        assert!(!t.points.is_empty() && t.points.len() <= MOST_POINTS, "{}", t.points.len());
        // Each point on the ground, none on the car.
        for p in &t.points {
            assert!((p[2] - (100.0 + p[1] * 0.1)).abs() < 1.0, "{p:?}");
        }
        // Round them, the yard.
        let area = geom::area(&t.boundary.iter().map(|q| P2(q[0], q[1])).collect::<Vec<_>>());
        assert!((area / 1e6 - 1200.0).abs() < 120.0, "{area}");
    }

    #[test]
    fn a_roof_nothing_is_seen_under_is_no_ground_however_wide_and_a_floor_seen_under_one_is() {
        // A 30 m square building in a 60 m square of flat ground at 0, its flat roof 3 m up: the middle of it 15 m from the
        // ground, so far the slope alone would let it be ground.
        let mut g = lows([0.0, 0.0, 60_000.0, 60_000.0], |_, _| 0.0);
        let roof = lows([15_000.0, 15_000.0, 45_000.0, 45_000.0], |_, _| 3000.0);
        let roofed: HashMap<Cell, f64> = roof.iter().map(|(c, p)| (*c, p[2])).collect();
        g.extend(roof.clone());
        let t = from_lows(&g, &roofed);
        assert_eq!(t.under_roofs, roof.len(), "{t:?}");
        assert!(t.points.iter().all(|p| p[2].abs() < 1.0), "no point on the roof");
        // Scanned inside: its floor seen under the roof is ground, the roof's top over it.
        let floor = lows([15_000.0, 15_000.0, 45_000.0, 45_000.0], |_, _| 150.0);
        g.extend(floor);
        let t = from_lows(&g, &roofed);
        assert_eq!((t.under_roofs, t.above), (0, 0), "{t:?}");
    }

    #[test]
    fn a_big_site_is_thinned_to_what_a_toposolid_holds() {
        let g = lows([0.0, 0.0, 200_000.0, 150_000.0], |x, y| (x * 0.001).sin() * 500.0 + y * 0.02);
        let t = from_lows(&g, &HashMap::new());
        assert!(t.points.len() <= MOST_POINTS && t.points.len() > MOST_POINTS / 2, "{} at {}", t.points.len(), t.cell);
        assert!(t.cell > POINT_CELL);
        // Every point inside the boundary.
        let ring: Vec<P2> = t.boundary.iter().map(|q| P2(q[0], q[1])).collect();
        assert!(t.points.iter().all(|p| geom::contains(&ring, P2(p[0], p[1]))));
    }
}
