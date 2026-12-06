//! Scan to Model: what a scan of a building says of it, proposed for the user to check
//! ([scan to model](../../../docs/areas/scan-to-model.md)). Each finding comes with how sure it is and why; the commands
//! (`scan_levels`) build only what the user applies.

use std::collections::{HashMap, HashSet};

use crate::cloud::fit;
use crate::model::{Model, PointCloud};
use crate::progress::Progress;

/// How far apart the points read are by default, mm: fine enough for a floor, coarse enough for a whole building.
pub const SPACING: f64 = 50.0;
/// The points read of a scan at most, before thinning.
pub const READ_MOST: usize = 30_000_000;
/// A histogram's step of height, mm.
const BIN: f64 = 10.0;
/// A point lies level when its normal is this near straight up (cosine), and flat when its neighbours' curvature is under
/// [`FLAT`].
const LEVEL: f32 = 0.95;
const FLAT: f32 = 0.02;
/// Level surfaces nearer than this over each other are one, mm; apart in plan, nearer ones are two (a floor over the ground
/// round it). Peaks of heights nearer than [`PEAK`] are one.
const APART: f64 = 200.0;
const PEAK: f64 = 80.0;
/// Points within this of a level surface's height lie on it, mm.
const BAND: f64 = 40.0;
/// Over a floor and under a ceiling, this far from it, a room's walls and things are scanned; on the other side, the slab
/// is solid (mm).
const SIDE: (f64, f64) = (50.0, 250.0);
/// The squares of plan a surface's footprint is counted in, mm.
const CELL: f64 = 500.0;
/// A storey's ceiling stands this high over its floor, mm.
const STOREY: (f64, f64) = (1800.0, 8000.0);
/// Two surfaces are over each other when this much of one's squares of plan lies under the other.
const OVERLAP: f64 = 0.3;
/// A level this near a floor is that floor's, mm.
const SAME: f64 = 50.0;

/// What a level surface is: a floor (a room over it, a ceiling over that), a ceiling (a room under it), a roof (open to
/// the sky over a ceiling), the ground (open to the sky, nothing under it), a level inside a storey (a landing, a stage), or
/// none of those clearly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Floor,
    Ceiling,
    Roof,
    Ground,
    Inner,
    Unclear,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Floor => "floor",
            Kind::Ceiling => "ceiling",
            Kind::Roof => "roof",
            Kind::Ground => "ground",
            Kind::Inner => "inner",
            Kind::Unclear => "unclear",
        }
    }
}

/// A level surface found: its height in the model (mm), its area (m²) and what it is.
#[derive(Clone, Debug, PartialEq)]
pub struct Surface {
    pub z: f64,
    pub area: f64,
    pub kind: Kind,
}

/// A storey found: its floor's height, its ceiling's, the slab from its ceiling to the floor over it (mm), its floor's area
/// (m²), how sure it is (0 to 1) and why not more.
#[derive(Clone, Debug, PartialEq)]
pub struct Storey {
    pub elevation: f64,
    pub ceiling: Option<f64>,
    pub slab: Option<f64>,
    pub area: f64,
    pub confidence: f64,
    pub reasons: Vec<&'static str>,
}

/// What `scan_levels` finds: the storeys, every level surface big enough, and the points it read.
#[derive(Clone, Debug, PartialEq)]
pub struct Levels {
    pub storeys: Vec<Storey>,
    pub surfaces: Vec<Surface>,
    pub points: usize,
}

/// The scan `pc` places, read `spacing` mm apart and thinned to it: its points from its middle, mm.
pub fn read(model: &Model, pc: &PointCloud, spacing: f64, progress: Option<&Progress>) -> Result<Vec<[f32; 3]>, String> {
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    let (lo, hi) = cloud.bounds();
    let points = cloud.points_in(lo, hi, spacing, READ_MOST, progress)?;
    Ok(fit::thin(&points, spacing))
}

/// The median of `v`, which it sorts; none of none.
fn median(v: &mut [f64]) -> Option<f64> {
    v.sort_by(f64::total_cmp);
    v.get(v.len() / 2).copied()
}

/// The squares of plan a point is in.
type Cells = HashSet<(i64, i64)>;

fn cell(p: &[f32; 3]) -> (i64, i64) {
    ((f64::from(p[0]) / CELL).floor() as i64, (f64::from(p[1]) / CELL).floor() as i64)
}

/// How much of `b`'s squares `a` has too, 0 to 1.
fn covers(a: &Cells, b: &Cells) -> f64 {
    if b.is_empty() { 0.0 } else { b.iter().filter(|c| a.contains(c)).count() as f64 / b.len() as f64 }
}

/// Two surfaces over each other: a third of one's squares under the other.
fn over(a: &Cells, b: &Cells) -> bool {
    covers(a, b).max(covers(b, a)) >= OVERLAP
}

/// A level surface as it's found: its height from the scan's middle, and the squares of plan it fills.
struct Found {
    surface: Surface,
    cells: Cells,
}

/// The storeys of the scan `pc` places: the level surfaces of `min_area` m² or more among its points read `spacing` mm apart,
/// each one by which side of it the room is and what lies over and under it, and each floor with the ceiling over it.
/// Heights are the model's.
pub fn levels(model: &Model, pc: &PointCloud, spacing: f64, min_area: f64, progress: Option<&Progress>) -> Result<Levels, String> {
    let points = read(model, pc, spacing, progress)?;
    if let Some(p) = progress {
        p.stage("Finding level surfaces", 0);
        p.check()?;
    }
    let normals = fit::normals(&points, spacing * 3.0);
    let lift = model.elevation(pc.level) + pc.offset;
    let level: Vec<[f32; 3]> = points
        .iter()
        .zip(&normals)
        .filter(|(_, n)| n.is_some_and(|n| n.normal[2] >= LEVEL && n.curvature <= FLAT))
        .map(|(p, _)| *p)
        .collect();
    let mut found = surfaces(&points, &level, spacing, min_area);
    by_gaps(&mut found);
    roles(&mut found);
    let storeys =
        storeys(&found).into_iter().map(|s| Storey { elevation: s.elevation + lift, ceiling: s.ceiling.map(|z| z + lift), ..s }).collect();
    let surfaces = found.into_iter().map(|f| Surface { z: f.surface.z + lift, ..f.surface }).collect();
    Ok(Levels { storeys, surfaces, points: points.len() })
}

/// The level surfaces among `points` (those lying level, `level`): the peaks of a histogram of their heights, each of `min_area`
/// m² or more, with what side of it the room is.
fn surfaces(points: &[[f32; 3]], level: &[[f32; 3]], spacing: f64, min_area: f64) -> Vec<Found> {
    let z = |p: &[f32; 3]| f64::from(p[2]);
    let (Some(lo), Some(hi)) = (level.iter().map(z).reduce(f64::min), level.iter().map(z).reduce(f64::max)) else {
        return Vec::new();
    };
    let bins = ((hi - lo) / BIN).floor() as usize + 1;
    let mut count = vec![0_u32; bins];
    for p in level {
        if let Some(c) = count.get_mut(((z(p) - lo) / BIN) as usize) {
            *c += 1;
        }
    }
    let smooth: Vec<u32> = (0..bins).map(|i| count[i.saturating_sub(2)..(i + 3).min(bins)].iter().sum()).collect();
    let reach = (PEAK / BIN) as usize;
    let full = (CELL / spacing).powi(2);
    let mut out = Vec::new();
    for i in 0..bins {
        let first = i.saturating_sub(reach);
        let near = &smooth[first..(i + reach + 1).min(bins)];
        let peak = smooth[i] > 0 && near.iter().enumerate().all(|(k, &v)| v < smooth[i] || (v == smooth[i] && first + k >= i));
        if !peak {
            continue;
        }
        let at = lo + (i as f64 + 0.5) * BIN;
        let on: Vec<&[f32; 3]> = level.iter().filter(|p| (z(p) - at).abs() <= BAND).collect();
        let area = on.len() as f64 * spacing * spacing / 1e6;
        let Some(height) = median(&mut on.iter().map(|p| z(p)).collect::<Vec<f64>>()) else { continue };
        if area < min_area {
            continue;
        }
        // The squares it fills a quarter of at least: not those it only grazes, where a wall outside it may stand.
        let mut filled: HashMap<(i64, i64), usize> = HashMap::new();
        for p in &on {
            *filled.entry(cell(p)).or_default() += 1;
        }
        let cells: Cells = filled.into_iter().filter(|(_, n)| *n as f64 >= full / 4.0).map(|(c, _)| c).collect();
        let kind = side(points, height, &cells);
        out.push(Found { surface: Surface { z: height, area, kind }, cells });
    }
    // Of two near each other over the same squares, the larger: one surface, uneven.
    out.sort_by(|a, b| b.surface.area.total_cmp(&a.surface.area));
    let mut kept: Vec<Found> = Vec::new();
    for f in out {
        if !kept.iter().any(|k| (k.surface.z - f.surface.z).abs() < APART && over(&k.cells, &f.cells)) {
            kept.push(f);
        }
    }
    kept.sort_by(|a, b| a.surface.z.total_cmp(&b.surface.z));
    kept
}

/// Which side of the level surface at `z` the room is, in the squares `cells` it fills: over a floor (things stand on it,
/// walls rise from it), under a ceiling. It counts the points just over and just under it.
fn side(points: &[[f32; 3]], z: f64, cells: &Cells) -> Kind {
    let (mut over, mut under) = (0_usize, 0_usize);
    for p in points {
        let dz = f64::from(p[2]) - z;
        if dz.abs() > SIDE.0 && dz.abs() < SIDE.1 && cells.contains(&cell(p)) {
            if dz > 0.0 {
                over += 1;
            } else {
                under += 1;
            }
        }
    }
    if over >= 3 * under.max(1) {
        Kind::Floor
    } else if under >= 3 * over.max(1) {
        Kind::Ceiling
    } else {
        Kind::Unclear
    }
}

/// What the side a room is on leaves unclear, the surfaces over and under it tell: a slab's two faces lie close (a ceiling
/// under a floor), a room's a storey apart (a floor under a ceiling).
fn by_gaps(found: &mut [Found]) {
    let slab = |d: f64| d > 0.0 && d < STOREY.0 / 2.0;
    let room = |d: f64| (STOREY.0..=STOREY.1).contains(&d);
    for i in 0..found.len() {
        if found[i].surface.kind != Kind::Unclear {
            continue;
        }
        let (z, cells) = (found[i].surface.z, &found[i].cells);
        let has = |test: &dyn Fn(f64) -> bool, kind: Option<Kind>| {
            found
                .iter()
                .enumerate()
                .any(|(j, o)| j != i && test(o.surface.z - z) && kind.is_none_or(|k| o.surface.kind == k) && over(&o.cells, cells))
        };
        let kind = if has(&|d| slab(-d), None) || has(&room, Some(Kind::Ceiling)) {
            Kind::Floor
        } else if has(&slab, None) || has(&|d| room(-d), Some(Kind::Floor)) {
            Kind::Ceiling
        } else {
            Kind::Unclear
        };
        found[i].surface.kind = kind;
    }
}

/// The ceiling over the floor `f`, a storey's height over it: of those over a third of it at least, the one over most of it
/// (the lowest of equals).
fn ceiling_over(found: &[Found], f: &Found) -> Option<usize> {
    let mut best: Option<(f64, usize)> = None;
    for (j, c) in found.iter().enumerate() {
        let d = c.surface.z - f.surface.z;
        let share = covers(&c.cells, &f.cells);
        if c.surface.kind == Kind::Ceiling && (STOREY.0..=STOREY.1).contains(&d) && share >= OVERLAP && best.is_none_or(|(b, _)| share > b)
        {
            best = Some((share, j));
        }
    }
    best.map(|(_, j)| j)
}

/// A floor with no ceiling over it is a roof where a ceiling lies under it, and the ground where none does; one inside a
/// larger floor's storey (over that floor and under its ceiling) is a landing or a stage, no storey of its own.
fn roles(found: &mut [Found]) {
    // A ceiling a slab's thickness over another is that slab's top: a floor, or a roof.
    for i in 0..found.len() {
        let c = &found[i];
        let top = c.surface.kind == Kind::Ceiling
            && found.iter().any(|d| {
                let gap = c.surface.z - d.surface.z;
                d.surface.kind == Kind::Ceiling && gap > 0.0 && gap < STOREY.0 / 2.0 && covers(&d.cells, &c.cells) >= OVERLAP
            });
        if top {
            found[i].surface.kind = Kind::Floor;
        }
    }
    for i in 0..found.len() {
        if found[i].surface.kind != Kind::Floor {
            continue;
        }
        let f = &found[i];
        let kind = if ceiling_over(found, f).is_none() {
            let roofed =
                found.iter().any(|c| c.surface.kind == Kind::Ceiling && c.surface.z < f.surface.z && covers(&c.cells, &f.cells) >= OVERLAP);
            if roofed { Kind::Roof } else { Kind::Ground }
        } else {
            let inside = found.iter().any(|g| {
                g.surface.kind == Kind::Floor
                    && g.surface.area > f.surface.area
                    && g.surface.z < f.surface.z
                    && covers(&g.cells, &f.cells) >= OVERLAP
                    && ceiling_over(found, g).is_some_and(|c| found[c].surface.z > f.surface.z)
            });
            if inside { Kind::Inner } else { Kind::Floor }
        };
        found[i].surface.kind = kind;
    }
}

/// The storeys of `found`: each floor, with the ceiling over it and the slab from that ceiling to the next floor over it.
/// Heights are from the scan's middle.
fn storeys(found: &[Found]) -> Vec<Storey> {
    let floors: Vec<&Found> = found.iter().filter(|f| f.surface.kind == Kind::Floor).collect();
    let largest = floors.iter().map(|f| f.surface.area).fold(0.0, f64::max);
    floors
        .iter()
        .map(|f| {
            let ceiling = ceiling_over(found, f).map(|c| &found[c]);
            let slab = ceiling.and_then(|c| {
                found
                    .iter()
                    .filter(|g| matches!(g.surface.kind, Kind::Floor | Kind::Roof | Kind::Inner) && over(&g.cells, &c.cells))
                    .map(|g| g.surface.z - c.surface.z)
                    .filter(|d| *d > 0.0 && *d < STOREY.0 / 2.0)
                    .reduce(f64::min)
            });
            let (mut confidence, mut reasons) = (1.0, Vec::new());
            if f.surface.area < largest / 4.0 {
                confidence *= 0.6;
                reasons.push("small beside the largest floor");
            }
            Storey { elevation: f.surface.z, ceiling: ceiling.map(|c| c.surface.z), slab, area: f.surface.area, confidence, reasons }
        })
        .collect()
}

/// The level of `model` at a storey's floor, if one stands there.
pub fn level_at(model: &Model, elevation: f64) -> Option<crate::ids::Id> {
    model.levels().into_iter().find(|(_, l)| (l.elevation - elevation).abs() <= SAME).map(|(id, _)| id)
}
