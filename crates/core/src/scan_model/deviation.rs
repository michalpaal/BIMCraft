//! How far the model stands from the scan it was made from ([scan to model](../../../../docs/areas/scan-to-model.md#deviation)):
//! each point's distance to the nearest face of the model, summed up as a whole, for each element, and as the places the
//! model has nothing near.

use std::collections::{HashMap, HashSet};

use rayon::prelude::*;

use crate::ids::Id;
use crate::model::{Model, PointCloud};
use crate::progress::Progress;
use crate::view3d::{P3, Scene};

/// The bands a report counts points within, mm.
pub const BANDS: [f64; 4] = [10.0, 20.0, 50.0, 100.0];
/// An element whose points stand this far from it in the middle (mm), with at least [`SEEN`] of them, is said to be off.
pub const OFF: f64 = 30.0;
/// The points an element needs for what is said of it to count.
pub const SEEN: usize = 100;
/// The cubes the places with nothing near are gathered in, mm.
const MISSING_CELL: f64 = 500.0;
/// A missing cell holds this many points at least, so a stray point makes none.
const MISSING_POINTS: usize = 5;
/// A cube whose points rise no more than this is flat (mm), and joins only flat ones: a floor the model lacks is not one
/// place with the walls it lacks over it.
const FLAT_CELL: f64 = 100.0;
/// The most places with nothing near listed, largest first.
const MOST_MISSING: usize = 100;
/// A place with nothing near no taller than this is flat (mm): lying this close over the scan's ground, the ground; else a
/// floor, a ceiling or a slab the model lacks.
const FLAT: f64 = 300.0;
/// The most cells of the grid the triangles are found by.
const MOST_GRID: usize = 20_000_000;

/// What a measure found.
#[derive(Clone, Debug, Default)]
pub struct Deviation {
    /// The points measured, and those with a face of the model within the reach.
    pub points: usize,
    pub near: usize,
    /// Of those near, the share within each of [`BANDS`].
    pub bands: Vec<(f64, f64)>,
    /// Of those near, the distance in the middle and the root mean square, mm.
    pub median: f64,
    pub rms: f64,
    /// Each element points are nearest to, most points first.
    pub elements: Vec<ElementDeviation>,
    /// Where the model has nothing within the reach of the scan, largest first.
    pub missing: Vec<Missing>,
    /// Some of the points (at most what was asked for), each with its distance, signed (in front of its face is more than 0),
    /// or none where nothing is near.
    pub sample: Vec<([f64; 3], Option<f64>)>,
}

/// The points nearest one element.
#[derive(Clone, Debug)]
pub struct ElementDeviation {
    pub id: Id,
    pub points: usize,
    /// Their distance in the middle, unsigned, and on average signed: more than 0 where the scan stands in front of the
    /// element's faces (the element lies behind it).
    pub median: f64,
    pub mean: f64,
    pub rms: f64,
    /// Its middle distance over [`OFF`], with [`SEEN`] points or more.
    pub off: bool,
    /// The box round its points.
    pub min: [f64; 3],
    pub max: [f64; 3],
}

/// A place the scan shows and the model has nothing near.
#[derive(Clone, Debug)]
pub struct Missing {
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub points: usize,
    /// What it seems to be: `ground` (flat on the scan's ground, what a toposolid would take), `flat` (a floor, a ceiling, a
    /// slab), or `other`.
    pub kind: &'static str,
}

/// How far the scan `pc` places, read `spacing` mm apart, stands from the model's faces, up to `reach` mm; `sample` points
/// kept for drawing.
pub fn deviation(
    model: &Model,
    pc: &PointCloud,
    spacing: f64,
    reach: f64,
    sample: usize,
    progress: Option<&Progress>,
) -> Result<Deviation, String> {
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    if let Some(p) = progress {
        p.stage("Reading the scan", 0);
    }
    let (lo, hi) = cloud.bounds();
    let read = cloud.points_in(lo, hi, spacing, super::READ_MOST, progress)?;
    let place = model.cloud_place(pc);
    let points: Vec<[f64; 3]> =
        crate::cloud::fit::thin(&read, spacing).into_iter().map(place).filter(|q| q.iter().all(|v| v.is_finite())).collect();
    drop(read);
    if let Some(p) = progress {
        p.stage("Making the model's faces", 0);
    }
    let scene = Scene::new(model);
    let tris: Vec<(Id, [P3; 3])> = scene.triangles().collect();
    drop(scene);
    if let Some(p) = progress {
        p.stage("Measuring", 0);
    }
    Ok(measure(&points, &tris, reach, sample))
}

/// How far each of `points` stands from the nearest of `tris`, up to `reach`.
pub(crate) fn measure(points: &[[f64; 3]], tris: &[(Id, [P3; 3])], reach: f64, sample: usize) -> Deviation {
    let grid = Grid::new(tris, reach);
    // Each point's nearest face within reach: its element and its signed distance.
    let nearest: Vec<Option<(Id, f64)>> = points.par_iter().map(|p| grid.nearest(p, tris, reach)).collect();
    let near: Vec<f64> = nearest.iter().flatten().map(|(_, d)| d.abs()).collect();
    let mut sorted = near.clone();
    sorted.sort_by(f64::total_cmp);
    let share = |within: f64| if sorted.is_empty() { 0.0 } else { sorted.partition_point(|d| *d <= within) as f64 / sorted.len() as f64 };
    let median = sorted.get(sorted.len() / 2).copied().unwrap_or(0.0);
    let rms = if near.is_empty() { 0.0 } else { (near.iter().map(|d| d * d).sum::<f64>() / near.len() as f64).sqrt() };
    // By element.
    let mut by: HashMap<Id, Vec<f64>> = HashMap::new();
    let mut boxes: HashMap<Id, ([f64; 3], [f64; 3])> = HashMap::new();
    for (p, n) in points.iter().zip(&nearest) {
        let Some((id, d)) = n else { continue };
        by.entry(*id).or_default().push(*d);
        let b = boxes.entry(*id).or_insert(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]));
        for i in 0..3 {
            b.0[i] = b.0[i].min(p[i]);
            b.1[i] = b.1[i].max(p[i]);
        }
    }
    let mut elements: Vec<ElementDeviation> = by
        .into_iter()
        .map(|(id, ds)| {
            let n = ds.len();
            let mut abs: Vec<f64> = ds.iter().map(|d| d.abs()).collect();
            abs.sort_by(f64::total_cmp);
            let median = abs.get(n / 2).copied().unwrap_or(0.0);
            let mean = ds.iter().sum::<f64>() / n as f64;
            let rms = (ds.iter().map(|d| d * d).sum::<f64>() / n as f64).sqrt();
            let (min, max) = boxes.get(&id).copied().unwrap_or(([0.0; 3], [0.0; 3]));
            ElementDeviation { id, points: n, median, mean, rms, off: n >= SEEN && median > OFF, min, max }
        })
        .collect();
    elements.sort_by(|a, b| b.points.cmp(&a.points).then(a.id.cmp(&b.id)));
    // Where nothing is near, by plan cell.
    let mut ground: Vec<f64> = points.iter().map(|p| p[2]).collect();
    ground.sort_by(f64::total_cmp);
    let ground = ground.get(ground.len() / 50).copied().unwrap_or(0.0);
    let far: Vec<&[f64; 3]> = points.iter().zip(&nearest).filter(|(_, n)| n.is_none()).map(|(p, _)| p).collect();
    let missing = places(&far, ground);
    // Every k-th point, for drawing.
    let step = if sample == 0 { usize::MAX } else { points.len().div_ceil(sample).max(1) };
    let sample = points.iter().zip(&nearest).step_by(step).map(|(p, n)| (*p, n.map(|n| n.1))).collect();
    Deviation {
        points: points.len(),
        near: near.len(),
        bands: BANDS.iter().map(|b| (*b, share(*b))).collect(),
        median,
        rms,
        elements,
        missing,
        sample,
    }
}

/// The places `far` (points nothing is near) gather in: cubes of [`MISSING_CELL`] holding [`MISSING_POINTS`] or more, joined
/// where they touch and are both flat or both not ([`FLAT_CELL`]), each with its box and how many points; the largest
/// [`MOST_MISSING`].
fn places(far: &[&[f64; 3]], ground: f64) -> Vec<Missing> {
    type Cell = (i64, i64, i64);
    let mut cells: HashMap<Cell, ([f64; 3], [f64; 3], usize)> = HashMap::new();
    for p in far {
        let c = ((p[0] / MISSING_CELL).floor() as i64, (p[1] / MISSING_CELL).floor() as i64, (p[2] / MISSING_CELL).floor() as i64);
        let e = cells.entry(c).or_insert(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3], 0));
        for i in 0..3 {
            e.0[i] = e.0[i].min(p[i]);
            e.1[i] = e.1[i].max(p[i]);
        }
        e.2 += 1;
    }
    cells.retain(|_, c| c.2 >= MISSING_POINTS);
    let flat = |b: &([f64; 3], [f64; 3], usize)| b.1[2] - b.0[2] <= FLAT_CELL;
    let mut seen: HashSet<Cell> = HashSet::new();
    let mut keys: Vec<Cell> = cells.keys().copied().collect();
    keys.sort_unstable();
    let mut out = Vec::new();
    for k in keys {
        if !seen.insert(k) {
            continue;
        }
        let Some(this) = cells.get(&k).map(flat) else { continue };
        let mut stack = vec![k];
        let (mut min, mut max, mut n) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3], 0);
        while let Some(c) = stack.pop() {
            let Some(b) = cells.get(&c) else { continue };
            for i in 0..3 {
                min[i] = min[i].min(b.0[i]);
                max[i] = max[i].max(b.1[i]);
            }
            n += b.2;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let q = (c.0 + dx, c.1 + dy, c.2 + dz);
                        if cells.get(&q).is_some_and(|b| flat(b) == this) && seen.insert(q) {
                            stack.push(q);
                        }
                    }
                }
            }
        }
        let kind = match (max[2] - min[2] <= FLAT, max[2] - ground <= FLAT) {
            (true, true) => "ground",
            (true, false) => "flat",
            _ => "other",
        };
        out.push(Missing { min, max, points: n, kind });
    }
    out.sort_by_key(|m| std::cmp::Reverse(m.points));
    out.truncate(MOST_MISSING);
    out
}

/// The triangles by the cells of a grid their boxes, grown by the reach, touch.
struct Grid {
    size: f64,
    cells: HashMap<(i64, i64, i64), Vec<u32>>,
}

impl Grid {
    fn new(tris: &[(Id, [P3; 3])], reach: f64) -> Grid {
        // Cells as wide as the reach (a metre at least), larger while the triangles would fill too many.
        let mut size = (2.0 * reach).max(1000.0);
        loop {
            let mut cells: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
            let mut count = 0usize;
            let mut over = false;
            for (i, (_, t)) in tris.iter().enumerate() {
                let lo: [i64; 3] = std::array::from_fn(|k| ((t[0][k].min(t[1][k]).min(t[2][k]) - reach) / size).floor() as i64);
                let hi: [i64; 3] = std::array::from_fn(|k| ((t[0][k].max(t[1][k]).max(t[2][k]) + reach) / size).floor() as i64);
                let span = (hi[0] - lo[0] + 1).saturating_mul(hi[1] - lo[1] + 1).saturating_mul(hi[2] - lo[2] + 1);
                count = count.saturating_add(usize::try_from(span).unwrap_or(usize::MAX));
                if count > MOST_GRID || !t.iter().flatten().all(|v| v.is_finite()) {
                    over = count > MOST_GRID;
                    if over {
                        break;
                    }
                    continue;
                }
                for x in lo[0]..=hi[0] {
                    for y in lo[1]..=hi[1] {
                        for z in lo[2]..=hi[2] {
                            cells.entry((x, y, z)).or_default().push(i as u32);
                        }
                    }
                }
            }
            if !over || size > 1e7 {
                return Grid { size, cells };
            }
            size *= 2.0;
        }
    }

    /// The nearest of `tris` to `p` within `reach`: its element, and the distance signed by its side.
    fn nearest(&self, p: &[f64; 3], tris: &[(Id, [P3; 3])], reach: f64) -> Option<(Id, f64)> {
        let c = ((p[0] / self.size).floor() as i64, (p[1] / self.size).floor() as i64, (p[2] / self.size).floor() as i64);
        let mut best: Option<(f64, Id, f64)> = None;
        for &i in self.cells.get(&c)? {
            let Some((id, t)) = tris.get(i as usize) else { continue };
            let Some((d, signed)) = distance(p, t) else { continue };
            if d <= reach && best.is_none_or(|b| d < b.0) {
                best = Some((d, *id, signed));
            }
        }
        best.map(|b| (b.1, b.2))
    }
}

fn sub(a: &[f64; 3], b: &[f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// How far `p` lies from triangle `t`, and that signed by the side of its plane (its corners counter-clockwise from the side
/// that is more than 0); none for a triangle of no area.
fn distance(p: &[f64; 3], t: &[P3; 3]) -> Option<(f64, f64)> {
    let (a, b, c) = (&t[0], &t[1], &t[2]);
    let (ab, ac) = (sub(b, a), sub(c, a));
    let n = [ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]];
    let len = dot(&n, &n).sqrt();
    if len.is_nan() || len <= 1e-9 {
        return None;
    }
    let q = closest(p, a, b, c, &ab, &ac);
    let d = sub(p, &q);
    let dist = dot(&d, &d).sqrt();
    let side = dot(&sub(p, a), &n) / len;
    Some((dist, if side < 0.0 { -dist } else { dist }))
}

/// The point of triangle `a b c` nearest `p` (Ericson, Real-Time Collision Detection, 5.1.5).
fn closest(p: &[f64; 3], a: &[f64; 3], b: &[f64; 3], c: &[f64; 3], ab: &[f64; 3], ac: &[f64; 3]) -> [f64; 3] {
    let at = |s: f64, u: &[f64; 3], v: f64, w: &[f64; 3]| -> [f64; 3] { std::array::from_fn(|i| a[i] + s * u[i] + v * w[i]) };
    let ap = sub(p, a);
    let (d1, d2) = (dot(ab, &ap), dot(ac, &ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return *a;
    }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, &bp), dot(ac, &bp));
    if d3 >= 0.0 && d4 <= d3 {
        return *b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return at(v, ab, 0.0, ac);
    }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, &cp), dot(ac, &cp));
    if d6 >= 0.0 && d5 <= d6 {
        return *c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return at(0.0, ab, w, ac);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return std::array::from_fn(|i| b[i] + w * (c[i] - b[i]));
    }
    let denom = 1.0 / (va + vb + vc);
    let (v, w) = (vb * denom, vc * denom);
    at(v, ab, w, ac)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A square face `size` wide at height `z`, facing up, of element `id`.
    fn square(id: Id, x: f64, y: f64, size: f64, z: f64) -> Vec<(Id, [P3; 3])> {
        let (a, b, c, d) = ([x, y, z], [x + size, y, z], [x + size, y + size, z], [x, y + size, z]);
        vec![(id, [a, b, c]), (id, [a, c, d])]
    }

    fn grid_of(x: f64, y: f64, size: f64, z: f64, step: f64) -> Vec<[f64; 3]> {
        let n = (size / step) as i32;
        (0..n).flat_map(|i| (0..n).map(move |j| [x + (f64::from(i) + 0.5) * step, y + (f64::from(j) + 0.5) * step, z])).collect()
    }

    #[test]
    fn a_point_s_distance_to_a_triangle_is_to_its_face_its_edge_or_its_corner_signed_by_its_side() {
        let t = [[0.0, 0.0, 0.0], [1000.0, 0.0, 0.0], [0.0, 1000.0, 0.0]];
        let near = |p: [f64; 3]| distance(&p, &t).unwrap();
        assert_eq!(near([100.0, 100.0, 25.0]), (25.0, 25.0), "over its face");
        assert_eq!(near([100.0, 100.0, -25.0]), (25.0, -25.0), "under it, behind");
        let (d, _) = near([-30.0, -40.0, 0.0]);
        assert!((d - 50.0).abs() < 1e-9, "its corner: {d}");
        let (d, _) = near([500.0, -20.0, 0.0]);
        assert!((d - 20.0).abs() < 1e-9, "its edge: {d}");
        assert!(distance(&[0.0; 3], &[[0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]).is_none(), "no area");
    }

    #[test]
    fn a_scan_15_mm_over_a_floor_and_a_wall_off_by_50_is_said_so_and_what_the_model_lacks_listed() {
        // A floor (1) the scan stands 15 mm over, and a second (2) it stands 50 mm under; and a 3 m patch the model lacks.
        let mut tris = square(1, 0.0, 0.0, 5000.0, 0.0);
        tris.extend(square(2, 6000.0, 0.0, 5000.0, 3000.0));
        let mut points = grid_of(0.0, 0.0, 5000.0, 15.0, 100.0);
        points.extend(grid_of(6000.0, 0.0, 5000.0, 2950.0, 100.0));
        let lacking = grid_of(20_000.0, 0.0, 3000.0, 1000.0, 100.0);
        points.extend(lacking.iter().copied());
        let d = measure(&points, &tris, 300.0, 1000);
        assert_eq!(d.points, points.len());
        assert_eq!(d.near, points.len() - lacking.len());
        let within = |b: f64| d.bands.iter().find(|x| x.0 == b).map(|x| x.1).unwrap();
        assert!((within(20.0) - 0.5).abs() < 0.01 && within(50.0) > 0.99, "{:?}", d.bands);
        let one = d.elements.iter().find(|e| e.id == 1).unwrap();
        let two = d.elements.iter().find(|e| e.id == 2).unwrap();
        assert!(!one.off && (one.mean - 15.0).abs() < 1e-6, "{one:?}");
        assert!(two.off && (two.mean + 50.0).abs() < 1e-6, "the scan under it: {two:?}");
        assert_eq!(d.missing.len(), 1, "{:?}", d.missing);
        let m = &d.missing[0];
        assert_eq!(m.points, lacking.len());
        assert!(m.min[0] >= 20_000.0 && m.max[0] <= 23_000.0 && m.kind == "flat", "a floor the model lacks: {m:?}");
        assert!(d.sample.len() <= 1000 && d.sample.len() > 500, "{}", d.sample.len());
        assert!(d.sample.iter().any(|s| s.1.is_none()) && d.sample.iter().any(|s| s.1.is_some()));
    }
}
