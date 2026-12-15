//! Scan to Model: what a scan of a building says of it, proposed for the user to check
//! ([scan to model](../../../docs/areas/scan-to-model.md)). Each finding comes with how sure it is and why; the commands
//! (`scan_levels`) build only what the user applies.

use std::collections::{HashMap, HashSet};

use crate::cloud::fit;
use crate::model::{Model, PointCloud};
use crate::progress::Progress;

pub mod ceilings;
pub mod deviation;
pub mod existing;
pub mod fitted;
pub mod floors;
pub mod look;
pub mod openings;
pub mod roofs;
pub mod slanted;
pub mod snap;
pub mod stairs;
pub mod terrain;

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
/// A floor with no level ceiling is a storey's where this much of it has points over it from this high, mm: an attic's
/// sloping roof, down to its knee walls.
const COVERED: f64 = 0.6;
const COVERED_FROM: f64 = 700.0;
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
    pub reasons: Vec<String>,
    /// The squares of plan its floor fills ([`CELL`] wide, the scan's own coordinates).
    pub cells: Vec<(i64, i64)>,
    /// The squares its ceiling fills, as `cells`: the storey's inside where its floor lies lower or wasn't scanned.
    pub covered: Vec<(i64, i64)>,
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

/// The box in the scan's own coordinates round the model's box `lo`–`hi`.
pub(crate) fn local_box(model: &Model, pc: &PointCloud, lo: [f64; 3], hi: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let (sin, cos) = (-pc.angle).to_radians().sin_cos();
    let lift = model.elevation(pc.level) + pc.offset;
    let (mut min, mut max) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for corner in 0..4 {
        let x = if corner & 1 == 0 { lo[0] } else { hi[0] } - pc.at.0;
        let y = if corner & 2 == 0 { lo[1] } else { hi[1] } - pc.at.1;
        let q = [x * cos - y * sin, x * sin + y * cos];
        for k in 0..2 {
            min[k] = min[k].min(q[k]);
            max[k] = max[k].max(q[k]);
        }
    }
    (min[2], max[2]) = (lo[2] - lift, hi[2] - lift);
    (min, max)
}

/// The median of `v`, which it sorts; none of none.
pub(crate) fn median_of(v: &mut [f64]) -> Option<f64> {
    median(v)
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
    roles(&mut found, &points);
    let storeys = wings(storeys(&found))
        .into_iter()
        .map(|s| Storey { elevation: s.elevation + lift, ceiling: s.ceiling.map(|z| z + lift), ..s })
        .collect();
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

/// A floor with no level ceiling over it is a storey still where the scan shows something over most of it (an attic under
/// its sloping roof: [`COVERED`] of its squares with points from [`COVERED_FROM`] to a storey's height over it); else a roof
/// where a ceiling lies under it, and the ground where none does. One inside a larger floor's storey (over that floor and
/// under its ceiling) is a landing or a stage, no storey of its own.
fn roles(found: &mut [Found], points: &[[f32; 3]]) {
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
        let kind = if ceiling_over(found, f).is_none() && !covered(points, f) {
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

/// Whether the scan shows something over most of the floor `f` (a roof, from inside): [`COVERED`] of its squares at least
/// with a point from [`COVERED_FROM`] to the highest a storey stands over it.
fn covered(points: &[[f32; 3]], f: &Found) -> bool {
    if f.cells.is_empty() {
        return false;
    }
    let (lo, hi) = (f.surface.z + COVERED_FROM, f.surface.z + STOREY.1);
    let mut over: Cells = HashSet::new();
    for p in points {
        let z = f64::from(p[2]);
        if z >= lo && z <= hi {
            let c = cell(p);
            if f.cells.contains(&c) {
                over.insert(c);
            }
        }
    }
    over.len() as f64 >= COVERED * f.cells.len() as f64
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
                reasons.push("small beside the largest floor".to_string());
            }
            let mut cells: Vec<(i64, i64)> = f.cells.iter().copied().collect();
            cells.sort_unstable();
            let mut covered: Vec<(i64, i64)> = ceiling.map(|c| c.cells.iter().copied().collect()).unwrap_or_default();
            covered.sort_unstable();
            Storey {
                elevation: f.surface.z,
                ceiling: ceiling.map(|c| c.surface.z),
                slab,
                area: f.surface.area,
                confidence,
                reasons,
                cells,
                covered,
            }
        })
        .collect()
}

/// Storeys side by side in plan (none over a third of the other) whose floors lie less than a storey's height apart are
/// one storey's wings, their floors a step apart: one storey, at the larger's floor, saying where the others lie. The
/// floors are then found room by room at their own heights.
fn wings(mut found: Vec<Storey>) -> Vec<Storey> {
    found.sort_by(|a, b| b.area.total_cmp(&a.area));
    let mut kept: Vec<Storey> = Vec::new();
    for st in found {
        let cells: Cells = st.cells.iter().copied().collect();
        let wing = kept.iter_mut().find(|k| {
            let other: Cells = k.cells.iter().copied().collect();
            (k.elevation - st.elevation).abs() < STOREY.0 && !over(&other, &cells)
        });
        match wing {
            Some(k) => {
                let step = st.elevation - k.elevation;
                k.reasons.push(format!(
                    "a wing of it, {:.0} m², has its floor {:.0} mm {}",
                    st.area,
                    step.abs(),
                    if step > 0.0 { "higher" } else { "lower" }
                ));
                k.area += st.area;
                k.cells.extend(st.cells);
                k.cells.sort_unstable();
                k.cells.dedup();
            }
            None => kept.push(st),
        }
    }
    kept.sort_by(|a, b| a.elevation.total_cmp(&b.elevation));
    kept
}

/// The level of `model` at a storey's floor, if one stands there.
pub fn level_at(model: &Model, elevation: f64) -> Option<crate::ids::Id> {
    model.levels().into_iter().find(|(_, l)| (l.elevation - elevation).abs() <= SAME).map(|(id, _)| id)
}

/// How far apart the points `scan_walls` reads are by default, mm: fine enough for a wall's thickness.
pub const WALL_SPACING: f64 = 20.0;
/// A storey's walls are looked for from over its doors' heads to just under its ceiling, where they run unbroken over doors
/// and windows and over the furniture, mm over its level and under its ceiling.
const OVER_DOORS: f64 = 2150.0;
const UNDER_CEILING: f64 = 100.0;
/// A storey's height where its ceiling isn't found, mm.
const HEIGHT: f64 = 2700.0;
/// Low on a wall, mm over its level: where a window's sill bridges the gap its window leaves higher up.
const LOW: (f64, f64) = (300.0, 700.0);
/// A point stands when its normal lies this near level (its upright part under it), on a flat face (curvature under it).
const STANDS: f32 = 0.25;
const FACE_FLAT: f32 = 0.03;
/// Degrees a point's normal may lie off a wall's direction.
const TURN: f64 = 8.0;
/// How many directions a storey's walls run in at most: an old house's wings, each its own pair, may be turned a dozen degrees
/// to each other (the next is looked for past [`TURN`]).
const DIRECTIONS: usize = 6;
/// The share of a storey's upright points a direction holds at least: a wing's walls hold a twelfth of them or so, the slant of
/// a stair's string or a cupboard's side a few hundredths of one.
const DIRECTION_SHARE: f64 = 0.05;
/// Steps of a histogram of where faces are, mm; points this near a face's line lie on it.
const FACE_BIN: f64 = 5.0;
const FACE_BAND: f64 = 20.0;
/// A face broken for longer than this is two faces, unless its sill bridges the break and the break is no wider than
/// [`BRIDGE`] (mm).
const GAP: f64 = 300.0;
const BRIDGE: f64 = 3000.0;
/// Under a wall's band, from [`FOOT`] (mm over the level, over planters, benches and parapets) to the band's foot: a wall stands
/// there but for its windows and doors. One open there for more than [`OPEN_SHARE`] of its length is a beam or a lintel on
/// pillars or posts, cut where it is open for longer than [`OPEN`] (mm), or open almost all along ([`HANGS`]) nothing at all;
/// [`STEP`] mm is how finely that is looked at.
const FOOT: f64 = 1200.0;
const OPEN: f64 = 1500.0;
const OPEN_SHARE: f64 = 0.5;
const STEP: f64 = 100.0;
/// A step of a wall's inside with this many points scanned in it is filled; a wall's inside is filled over no more than
/// [`FILLED_SHARE`] of its length (its windows' recesses).
const FILLED: u32 = 3;
const FILLED_SHARE: f64 = 0.3;
/// Two faces this near (mm) and running together this long (mm) are a wall even with something between them.
const FULL_THICK: f64 = 450.0;
const FULL_LENGTH: f64 = 1500.0;
/// The steps of height a face's points are counted in, mm.
const TALL_STEP: f64 = 50.0;
/// A wall's tallest face stands through this much of the band's height at least, mm (two thirds of a band lower than
/// that): a face only a step high (a riser 150–200) is a stair's riser or a shelf's edge.
const TALL: f64 = 300.0;
/// A wall open under its band for more than this share of its length stands on nothing at all: a downstand beam's side or a
/// lowered ceiling's edge, seen in the band as a face.
const HANGS: f64 = 0.85;
/// A piece cut so, shorter than this (mm), is a pillar or a post, not a wall.
const PILLAR: f64 = 1000.0;
/// Under the floor (mm, how far down) where an outer wall's face runs on to the ground.
const BELOW: (f64, f64) = (400.0, 60.0);
/// The share of a face that must run on down past the floor for it to be an outer wall's outside.
const OUTER: f64 = 0.3;
/// How finely (mm) a wall's length is checked for standing over its storey's floor.
const TRIM: f64 = 250.0;
/// The cells (mm) a column is looked for in.
const COLUMN_CELL: f64 = 50.0;
/// The most cells a column's points fill: past it, a wall's run, not looked at further.
const COLUMN_CELLS: usize = 4000;
/// The share of a column's cells also seen near the floor, from [`LOW`]: it stands on the floor, not hanging.
const COLUMN_FOOT: f64 = 0.5;
/// The fewest points under the band a column has.
const COLUMN_POINTS: usize = 30;
/// How wide and deep a column is (mm).
const COLUMN: (f64, f64) = (150.0, 1500.0);
/// How many times longer than wide a column is at most: longer, a piece of wall.
const SLENDER: f64 = 3.0;
/// How much closer a circle must fit a column's points than its rectangle's sides for it to be round.
const ROUND: f64 = 0.5;
/// The share of a face's length under which it runs on down under its band at most to hang: a ceiling's step or a
/// beam's side.
const HANGING: f64 = 0.2;
/// A face seen from one side whose points' middle intensity is under this share of the scan's walls' is faint: glass, or what
/// a pane of glass mirrors, and no wall.
pub(crate) const FAINT: f64 = 0.33;
/// How far a face must run beside another for it to be taken for its wall's other face, when they don't pair.
const BESIDE: f64 = 300.0;
/// How thick a wall may be, its two faces this far apart, mm.
const THICK: (f64, f64) = (40.0, 700.0);
/// How thick an old wall's masonry may be (mm), its faces paired only with nothing scanned between them: a palace's walls are a
/// metre and a half. Past [`THICK`], no floor may be seen between the faces either, which a corridor's is.
const MASONRY: f64 = 1800.0;
/// How far two faces thicker apart than [`THICK`] run together at least to be masonry's, mm: an old wall's faces are broken by
/// its doors and its vaults' springs.
const MASONRY_RUN: f64 = 800.0;
/// Round a storey's floor (mm under and over it) where what is scanned is its floor: inside a wall there is none. An old
/// house's floors step, a room's half a metre over the storey's.
const FLOOR_SEEN: (f64, f64) = (300.0, 650.0);
/// How far inside a wall's faces its floor is looked for, mm: next to a face a room's floor runs up to it, and the cells the
/// floor is kept in are [`STEP`] wide.
const FLOOR_INSET: f64 = 250.0;
/// How far an old wall's face may stray from its line, mm: plastered by hand, out of plumb. What lies nearer its faces is theirs
/// when masonry's inside is looked at.
const MASONRY_FACE: f64 = 100.0;
/// How far a wall's end may be from the wall it meets to be joined to it, beyond half their thicknesses, mm.
const JOIN: f64 = 400.0;
/// How far, at a corner (the other wall ending where they meet too), mm.
const CORNER: f64 = 1000.0;
/// A wall seen from one side, meeting no wall to take its thickness from.
const THICKNESS: f64 = 200.0;
/// A wall's faces a scan sees on one side, behind which nothing was scanned this far, mm.
const BEHIND: f64 = 600.0;

/// A wall found: its axis from `from` to `to` (mm, the model's plan), its thickness, how many of its faces were scanned, the
/// points on them, how far they stray from their faces (mm), how sure it is (0 to 1) and why not more.
#[derive(Clone, Debug, PartialEq)]
pub struct WallFound {
    pub from: [f64; 2],
    pub to: [f64; 2],
    pub thickness: f64,
    pub faces: u8,
    pub points: usize,
    pub rms: f64,
    pub confidence: f64,
    pub reasons: Vec<&'static str>,
    /// Why it was left out, if it was.
    pub dropped: Option<&'static str>,
    /// The share of its length it stands on nothing under its band (0 to 1): high over pillars and posts.
    pub open: f64,
    /// How far its face leans from upright, degrees, toward its exterior (its left) positive: 0 for an upright wall; an attic's
    /// lining leans in, toward the room on its right. Its `from` and `to` are then its inner face's line at its foot.
    pub slant: f64,
    /// A slanted wall's foot and top, the model's elevations, mm; an upright one stands the storey's height.
    pub rise: Option<(f64, f64)>,
    /// Where a slanted wall bends from upright to slanted, the model's elevation, mm: it stands upright from its foot to here
    /// (an attic's knee wall) and leans on up from here. None where it leans from its foot.
    pub bend: Option<f64>,
}

/// A column found standing free: its middle (mm, the model's plan), its width along `angle` (degrees from east) and its depth
/// square to it, or round, `width` across; the points on it, how sure it is (0 to 1) and why not more.
#[derive(Clone, Debug, PartialEq)]
pub struct ColumnFound {
    pub at: [f64; 2],
    pub width: f64,
    pub depth: f64,
    pub angle: f64,
    pub round: bool,
    pub points: usize,
    pub confidence: f64,
    pub reasons: Vec<&'static str>,
}

/// What `scan_walls` finds on a storey: its walls, the storey's base and the top of its walls (its ceiling, or a guess), the
/// band of heights they were looked for in (the model's), their directions (degrees from east) and the points read.
#[derive(Clone, Debug, PartialEq)]
pub struct Walls {
    pub walls: Vec<WallFound>,
    /// The columns standing free, round or square, from under the band over the doors up into it.
    pub columns: Vec<ColumnFound>,
    /// The walls left out, each with why: for a reviewer to bring back.
    pub dropped: Vec<WallFound>,
    pub base: f64,
    pub top: f64,
    pub ceiling: bool,
    pub band: (f64, f64),
    pub directions: Vec<f64>,
    pub points: usize,
    /// The places whose upright faces in the band no wall or column proposed explains: each a box (the model's plan, mm) and
    /// the points in it, most first. Where the finder fell short, for a closer look (the assistant's).
    pub unexplained: Vec<([f64; 2], [f64; 2], usize)>,
}

/// A point of a wall's face seen from above: where it is in the model's plan and its normal's direction, degrees from 0 to 180.
#[derive(Clone, Copy)]
struct Upright {
    at: [f64; 2],
    /// Its height, the model's, mm.
    z: f64,
    angle: f64,
    /// Its intensity, 0 to 255 over the scan's range, if the scan has them.
    lit: Option<u8>,
}

/// The points of the scan `pc` places between the model's heights `z0` and `z1`, read `spacing` mm apart, that stand upright on
/// flat faces; and all but those lying level, in the model's plan.
fn uprights(
    model: &Model,
    pc: &PointCloud,
    z: (f64, f64),
    spacing: f64,
    progress: Option<&Progress>,
) -> Result<(Vec<Upright>, Vec<[f64; 2]>), String> {
    uprights_in(model, pc, z, spacing, None, progress)
}

/// As [`uprights`], only within the model's plan box `within` when given.
fn uprights_in(
    model: &Model,
    pc: &PointCloud,
    z: (f64, f64),
    spacing: f64,
    within: Option<([f64; 2], [f64; 2])>,
    progress: Option<&Progress>,
) -> Result<(Vec<Upright>, Vec<[f64; 2]>), String> {
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    let lift = model.elevation(pc.level) + pc.offset;
    let (mut lo, mut hi) = cloud.bounds();
    if let Some((a, b)) = within {
        let (l, h) = local_box(model, pc, [a[0], a[1], z.0], [b[0], b[1], z.1]);
        for k in 0..2 {
            (lo[k], hi[k]) = (lo[k].max(l[k]), hi[k].min(h[k]));
        }
        if lo[0] > hi[0] || lo[1] > hi[1] {
            return Ok((Vec::new(), Vec::new()));
        }
    }
    let (z0, z1) = ((z.0 - lift).max(lo[2]), (z.1 - lift).min(hi[2]));
    if z0 >= z1 {
        return Ok((Vec::new(), Vec::new()));
    }
    let (read, lit) = cloud.points_lit_in([lo[0], lo[1], z0], [hi[0], hi[1], z1], spacing, READ_MOST, progress)?;
    let kept = fit::thin_kept(&read, spacing);
    let points: Vec<[f32; 3]> = kept.iter().filter_map(|&i| read.get(i).copied()).collect();
    let lit: Vec<Option<u8>> = kept.iter().map(|&i| lit.as_ref().and_then(|l| l.get(i).copied())).collect();
    let normals = fit::normals(&points, spacing * 3.0);
    let place = model.cloud_place(pc);
    let turn = pc.angle;
    let placed: Vec<[f64; 3]> = points.iter().map(|p| place(*p)).collect();
    let at: Vec<[f64; 2]> = placed.iter().map(|p| [p[0], p[1]]).collect();
    // What isn't a floor or a ceiling: what a wall's inside must be clear of.
    let all: Vec<[f64; 2]> =
        at.iter().zip(&normals).filter(|(_, n)| n.is_none_or(|n| n.normal[2].abs() < LEVEL)).map(|(p, _)| *p).collect();
    let up = placed
        .iter()
        .zip(&normals)
        .zip(&lit)
        .filter_map(|((p, n), lit)| {
            let n = n.as_ref().filter(|n| n.normal[2].abs() <= STANDS && n.curvature <= FACE_FLAT)?;
            let angle = (f64::from(n.normal[1]).atan2(f64::from(n.normal[0])).to_degrees() + turn).rem_euclid(180.0);
            Some(Upright { at: [p[0], p[1]], z: p[2], angle, lit: *lit })
        })
        .collect();
    Ok((up, all))
}

/// The directions walls run in, as their faces' normals (degrees, 0 to 180): the peaks of a histogram of `up`'s, each of a
/// tenth of them at least, four at most, refined to their points' mean.
fn directions(up: &[Upright]) -> Vec<f64> {
    let mut count = [0_usize; 180];
    for u in up {
        count[(u.angle as usize).min(179)] += 1;
    }
    let smooth: Vec<usize> = (0..180).map(|i| (0..5).map(|k| count[(i + 178 + k) % 180]).sum()).collect();
    let mut taken: Vec<f64> = Vec::new();
    let mut left = smooth.clone();
    while taken.len() < DIRECTIONS {
        let Some((i, &n)) = left.iter().enumerate().max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(&a.0))) else { break };
        if n == 0 || (n as f64) < up.len() as f64 * DIRECTION_SHARE {
            break;
        }
        // The mean of those near it, on doubled angles (a direction and its opposite are one).
        let (mut c, mut s) = (0.0, 0.0);
        for u in up.iter().filter(|u| apart(u.angle, i as f64 + 0.5) <= TURN) {
            c += (2.0 * u.angle.to_radians()).cos();
            s += (2.0 * u.angle.to_radians()).sin();
        }
        taken.push((s.atan2(c).to_degrees() / 2.0).rem_euclid(180.0));
        for (k, v) in left.iter_mut().enumerate() {
            if apart(k as f64 + 0.5, i as f64 + 0.5) <= TURN + 2.0 {
                *v = 0;
            }
        }
    }
    taken.sort_by(f64::total_cmp);
    taken
}

/// How far apart two directions are, degrees, 0 to 90.
fn apart(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(180.0);
    d.min(180.0 - d)
}

/// A wall's face found: its direction (the normal's, degrees), its line's offset along the normal and where it runs along the
/// line (mm), the points on it and how far they stray.
#[derive(Clone, Debug)]
struct Face {
    angle: f64,
    offset: f64,
    from: f64,
    to: f64,
    points: usize,
    rms: f64,
    /// Its points' middle intensity, if the scan has them.
    lit: Option<f64>,
    /// How much of the band's height its points cover, mm, in steps of [`TALL_STEP`]: a wall's face stands through the band,
    /// a stair's riser or a shelf's edge only a step high in it.
    tall: f64,
}

/// The unit normal and the unit direction along a face whose normal lies `angle` degrees from east.
fn axes(angle: f64) -> ([f64; 2], [f64; 2]) {
    let (s, c) = angle.to_radians().sin_cos();
    ([c, s], [-s, c])
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// The faces of the direction `angle` among `up`: peaks of where its points lie across it, each split where its points
/// break off for longer than [`GAP`], unless `low`'s points (the sill under a window) bridge the break.
fn faces(up: &[Upright], low: &[Upright], angle: f64, spacing: f64, min_length: f64, band: f64) -> Vec<Face> {
    let (n, d) = axes(angle);
    let mine: Vec<(f64, f64, Option<u8>, f64)> =
        up.iter().filter(|u| apart(u.angle, angle) <= TURN).map(|u| (dot(u.at, n), dot(u.at, d), u.lit, u.z)).collect();
    let sills: Vec<(f64, f64)> = low.iter().filter(|u| apart(u.angle, angle) <= TURN).map(|u| (dot(u.at, n), dot(u.at, d))).collect();
    let (Some(lo), Some(hi)) = (mine.iter().map(|p| p.0).reduce(f64::min), mine.iter().map(|p| p.0).reduce(f64::max)) else {
        return Vec::new();
    };
    let bins = (((hi - lo) / FACE_BIN) as usize + 1).min(10_000_000);
    let mut count = vec![0_u32; bins];
    for p in &mine {
        if let Some(c) = count.get_mut(((p.0 - lo) / FACE_BIN) as usize) {
            *c += 1;
        }
    }
    let smooth: Vec<u32> = (0..bins).map(|i| count[i.saturating_sub(1)..(i + 2).min(bins)].iter().sum()).collect();
    // A face as short as allowed, as tall as the band, a fifth of it scanned.
    let least = ((min_length / spacing) * (band / spacing).max(1.0) * 0.2).max(10.0) as u32;
    let reach = (2.0 * FACE_BAND / FACE_BIN) as usize;
    let mut out = Vec::new();
    for i in 0..bins {
        let first = i.saturating_sub(reach);
        let near = &smooth[first..(i + reach + 1).min(bins)];
        if smooth[i] < least || !near.iter().enumerate().all(|(k, &v)| v < smooth[i] || (v == smooth[i] && first + k >= i)) {
            continue;
        }
        let at = lo + (i as f64 + 0.5) * FACE_BIN;
        let mut on: Vec<f64> = mine.iter().filter(|p| (p.0 - at).abs() <= FACE_BAND).map(|p| p.0).collect();
        let Some(offset) = median(&mut on) else { continue };
        let mut along: Vec<f64> = mine.iter().filter(|p| (p.0 - offset).abs() <= FACE_BAND).map(|p| p.1).collect();
        along.sort_by(f64::total_cmp);
        let mut sill: Vec<f64> = sills.iter().filter(|p| (p.0 - offset).abs() <= FACE_BAND).map(|p| p.1).collect();
        sill.sort_by(f64::total_cmp);
        for (from, to) in runs(&along, &sill) {
            let here = |p: &&(f64, f64, Option<u8>, f64)| (p.0 - offset).abs() <= FACE_BAND && p.1 >= from && p.1 <= to;
            let on: Vec<f64> = mine.iter().filter(here).map(|p| p.0).collect();
            let lit = median(&mut mine.iter().filter(here).filter_map(|p| p.2.map(f64::from)).collect::<Vec<f64>>());
            let length = to - from;
            // Long enough, and scanned over a fifth of its length at least.
            if length < min_length || (on.len() as f64) < length / spacing * 0.2 {
                continue;
            }
            let rms = (on.iter().map(|o| (o - offset).powi(2)).sum::<f64>() / on.len().max(1) as f64).sqrt();
            let steps: HashSet<i64> = mine.iter().filter(here).map(|p| (p.3 / TALL_STEP).floor() as i64).collect();
            let tall = steps.len() as f64 * TALL_STEP;
            out.push(Face { angle, offset, from, to, points: on.len(), rms, lit, tall });
        }
    }
    out
}

/// Where the sorted positions `along` run unbroken, a break longer than [`GAP`] ending a run unless it's no longer than
/// [`BRIDGE`] and `sill`'s positions (sorted) fill it with no break longer than [`GAP`].
fn runs(along: &[f64], sill: &[f64]) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    let Some(&first) = along.first() else { return out };
    let (mut from, mut to) = (first, first);
    for &t in &along[1..] {
        if t - to > GAP && !bridged(to, t, sill) {
            out.push((from, to));
            from = t;
        }
        to = t;
    }
    out.push((from, to));
    out
}

fn bridged(a: f64, b: f64, sill: &[f64]) -> bool {
    if b - a > BRIDGE {
        return false;
    }
    let mut last = a;
    for &t in sill.iter().filter(|t| **t > a && **t < b) {
        if t - last > GAP {
            return false;
        }
        last = t;
    }
    b - last <= GAP
}

/// A wall being made of its faces: its normal's direction, its axis's offset, where it runs, its thickness, which way its
/// one face looks into the room (one face only), and its faces.
#[derive(Clone, Debug)]
struct Making {
    angle: f64,
    offset: f64,
    from: f64,
    to: f64,
    thickness: Option<f64>,
    room: f64,
    faces: Vec<Face>,
    /// Cut from a wall that stood on nothing for most of its length under its band: a piece over a pillar or a post.
    posts: bool,
    /// The share of its length it stands on nothing under its band, 0 to 1.
    open: f64,
    /// Something was scanned in it, between its faces.
    filled: bool,
    /// Seen from one side, its thickness taken from a face beside it, its own other face seen along only part of it.
    beside: bool,
    /// Its band is a window's glass: read under the window, from its parapet's faces.
    glazed: bool,
}

/// Pairs the faces of one direction into walls: two facing each other a wall's thickness apart, over half the shorter's
/// length, with nothing scanned between them; those running together longest first. Those left are walls seen from one side.
fn pair(faces: &[Face], all: &[[f64; 2]], under: &HashMap<(i64, i64), Vec<[f64; 2]>>, floor: &HashSet<(i64, i64)>) -> Vec<Making> {
    // How much of each face runs on down under the band: a ceiling's step or a beam's side hangs, a wall's face stands.
    let down: Vec<Option<f64>> = faces.iter().map(|f| (!under.is_empty()).then(|| stands(f, under))).collect();
    let mut pairs: Vec<(f64, f64, usize, usize, bool)> = Vec::new();
    for i in 0..faces.len() {
        for j in i + 1..faces.len() {
            let (a, b) = (&faces[i], &faces[j]);
            let gap = (a.offset - b.offset).abs();
            let overlap = a.to.min(b.to) - a.from.max(b.from);
            let shorter = (a.to - a.from).min(b.to - b.from);
            if !(THICK.0..=MASONRY).contains(&gap) || overlap < shorter / 2.0 {
                continue;
            }
            // One standing and one hanging: a wall's face and the edge of a ceiling or a beam beside it, not one wall.
            if let (Some(x), Some(y)) = (down[i], down[j])
                && x.min(y) < HANGING
                && x.max(y) > OPEN_SHARE
            {
                continue;
            }
            // Thicker than a wall of today, masonry only with no floor seen between: a corridor's sides have theirs.
            if gap > THICK.1 && floored(a, b, floor) {
                continue;
            }
            // Something in it: a wall still, as thick as walls are and long, its window heads holding blinds' boxes.
            let clear = empty(a, b, faces, all, if gap > THICK.1 { MASONRY_FACE } else { FACE_BAND });
            if (clear && (gap <= THICK.1 || overlap >= MASONRY_RUN)) || (gap <= FULL_THICK && overlap >= FULL_LENGTH) {
                pairs.push((overlap, gap, i, j, clear));
            }
        }
    }
    // Then the longest together: a wall's two faces run its whole length, a cupboard's front only its own.
    // Those with nothing between first: a facade's outer face pairs with the rooms' inner one, not its windows' frames.
    pairs.sort_by(|x, y| y.4.cmp(&x.4).then(y.0.total_cmp(&x.0)).then(x.1.total_cmp(&y.1)).then(x.2.cmp(&y.2)).then(x.3.cmp(&y.3)));
    let mut used = vec![false; faces.len()];
    let mut out = Vec::new();
    for (_, gap, i, j, clear) in pairs {
        if used[i] || used[j] {
            continue;
        }
        used[i] = true;
        used[j] = true;
        let (a, b) = (&faces[i], &faces[j]);
        out.push(Making {
            angle: a.angle,
            offset: (a.offset + b.offset) / 2.0,
            from: a.from.min(b.from),
            to: a.to.max(b.to),
            thickness: Some(gap),
            room: 0.0,
            faces: vec![a.clone(), b.clone()],
            posts: false,
            open: 0.0,
            filled: !clear,
            beside: false,
            glazed: false,
        });
    }
    for (i, f) in faces.iter().enumerate().filter(|(i, _)| !used[*i]) {
        // A face parallel to it, as far as walls are thick, with nothing between where they run side by side: its wall's
        // other face, seen along only part of it, so the wall lies between them and the room on the other side.
        let behind = faces
            .iter()
            .enumerate()
            .filter(|(j, g)| {
                let gap = (g.offset - f.offset).abs();
                *j != i
                    && (THICK.0..=THICK.1).contains(&gap)
                    && f.to.min(g.to) - f.from.max(g.from) >= BESIDE
                    && empty(f, g, faces, all, FACE_BAND)
            })
            .min_by(|(_, x), (_, y)| (x.offset - f.offset).abs().total_cmp(&(y.offset - f.offset).abs()))
            .map(|(_, g)| g.offset - f.offset)
            .or_else(|| other_face(f, all));
        let (room, offset, thickness) = match behind {
            Some(gap) => (-gap.signum(), f.offset + gap / 2.0, Some(gap.abs())),
            None => (room_side(f, all), f.offset, None),
        };
        out.push(Making {
            angle: f.angle,
            offset,
            from: f.from,
            to: f.to,
            thickness,
            room,
            faces: vec![f.clone()],
            posts: false,
            open: 0.0,
            filled: false,
            beside: behind.is_some(),
            glazed: false,
        });
    }
    out
}

/// The wall a faint face seen from one side (`w`, a window's glass) stands in, read under the window: of the lines of `low`'s
/// faces (the band of its sill, [`LOW`]; a line's pieces, broken by a radiator or a cupboard, together) running along half of
/// it at least, two facing each other a wall's thickness apart with the glass between them, those running along it longest.
fn under_window(w: &Making, low: &[Face]) -> Option<Making> {
    let glass = w.faces.first()?;
    let length = w.to - w.from;
    let along = |f: &Face| (f.to.min(w.to) - f.from.max(w.from)).max(0.0);
    // The lines near the glass, each its pieces' offset (one peak's, so alike) and how much of the glass they run along.
    let mut lines: Vec<(f64, f64, Vec<&Face>)> = Vec::new();
    for f in low.iter().filter(|f| apart(f.angle, w.angle) <= TURN && (f.offset - glass.offset).abs() <= THICK.1 && along(f) > 0.0) {
        match lines.iter_mut().find(|l| (l.0 - f.offset).abs() < 1.0) {
            Some(l) => {
                l.1 += along(f);
                l.2.push(f);
            }
            None => lines.push((f.offset, along(f), vec![f])),
        }
    }
    lines.retain(|l| l.1 >= length / 2.0);
    let mut best: Option<(f64, usize, usize)> = None;
    for i in 0..lines.len() {
        for j in 0..lines.len() {
            let (a, b) = (&lines[i], &lines[j]);
            let gap = b.0 - a.0;
            let between = glass.offset >= a.0 - FACE_BAND && glass.offset <= b.0 + FACE_BAND;
            let run = a.1.min(b.1);
            if (THICK.0..=THICK.1).contains(&gap) && between && best.is_none_or(|(r, _, _)| run > r) {
                best = Some((run, i, j));
            }
        }
    }
    let (_, i, j) = best?;
    // Each piece as far as the glass runs, with its points along it.
    let clip = |f: &Face| {
        let (from, to) = (f.from.max(w.from), f.to.min(w.to));
        let share = if f.to > f.from { ((to - from) / (f.to - f.from)).clamp(0.0, 1.0) } else { 0.0 };
        Face { from, to, points: (f.points as f64 * share) as usize, ..f.clone() }
    };
    // A line's pieces as one face: where they run along the glass, their points together.
    let merged = |pieces: &[&Face]| {
        let parts: Vec<Face> = pieces.iter().map(|f| clip(f)).collect();
        let first = parts.first().cloned()?;
        Some(Face {
            from: parts.iter().map(|f| f.from).fold(f64::INFINITY, f64::min),
            to: parts.iter().map(|f| f.to).fold(f64::NEG_INFINITY, f64::max),
            points: parts.iter().map(|f| f.points).sum(),
            rms: parts.iter().map(|f| f.rms).fold(0.0, f64::max),
            ..first
        })
    };
    let (a, b) = (lines[i].0, lines[j].0);
    Some(Making {
        offset: (a + b) / 2.0,
        thickness: Some(b - a),
        faces: vec![merged(&lines[i].2)?, merged(&lines[j].2)?],
        posts: false,
        filled: false,
        beside: false,
        glazed: true,
        ..w.clone()
    })
}

/// The share of the face `f`'s length that runs on down under its band: steps of [`STEP`] with points of `under` (in a
/// grid of [`STEP`] cells) on its line.
fn stands(f: &Face, under: &HashMap<(i64, i64), Vec<[f64; 2]>>) -> f64 {
    let (n, d) = axes(f.angle);
    let steps = ((f.to - f.from) / STEP).ceil().max(1.0) as usize;
    let on = (0..steps)
        .filter(|&k| {
            let (a, b) = (f.from + k as f64 * STEP, (f.from + (k + 1) as f64 * STEP).min(f.to));
            let mid = (a + b) / 2.0;
            let c = [n[0] * f.offset + d[0] * mid, n[1] * f.offset + d[1] * mid];
            let (cx, cy) = ((c[0] / STEP).floor() as i64, (c[1] / STEP).floor() as i64);
            (-1..=1).any(|i| {
                (-1..=1).any(|j| {
                    under.get(&(cx + i, cy + j)).is_some_and(|ps| {
                        ps.iter().any(|p| (dot(*p, n) - f.offset).abs() <= 2.0 * FACE_BAND && (a..=b).contains(&dot(*p, d)))
                    })
                })
            })
        })
        .count();
    on as f64 / steps as f64
}

/// Of `w`, where it stands on something under its band, `under` (the points there, in a grid of
/// [`STEP`] cells): itself when it stands for most of its length; else the stretches over what holds it up, cut where it is
/// open for longer than [`OPEN`], each marked as standing on posts.
fn standing(w: &Making, under: &HashMap<(i64, i64), Vec<[f64; 2]>>) -> Vec<Making> {
    let Some(t) = w.thickness.filter(|_| !under.is_empty()) else { return vec![w.clone()] };
    let (n, d) = axes(w.angle);
    let length = w.to - w.from;
    let steps = (length / STEP).ceil().max(1.0) as usize;
    // Seen from both sides, anything in it; from one, only its face, as its thickness behind is a guess.
    let (middle, half) = if w.faces.len() >= 2 { (w.offset, t / 2.0 + FACE_BAND) } else { (w.offset + w.room * t / 2.0, 2.0 * FACE_BAND) };
    let solid: Vec<bool> = (0..steps)
        .map(|k| {
            let (a, b) = (w.from + k as f64 * STEP, (w.from + (k + 1) as f64 * STEP).min(w.to));
            let mid = (a + b) / 2.0;
            let c = [n[0] * middle + d[0] * mid, n[1] * middle + d[1] * mid];
            let reach = ((half.max(STEP / 2.0)) / STEP).ceil() as i64 + 1;
            let (cx, cy) = ((c[0] / STEP).floor() as i64, (c[1] / STEP).floor() as i64);
            (-reach..=reach).any(|i| {
                (-reach..=reach).any(|j| {
                    under.get(&(cx + i, cy + j)).is_some_and(|ps| {
                        ps.iter().any(|p| {
                            let (across, along) = (dot(*p, n) - middle, dot(*p, d));
                            across.abs() <= half && along >= a && along <= b
                        })
                    })
                })
            })
        })
        .collect();
    let open = solid.iter().filter(|s| !**s).count() as f64 / steps as f64;
    if open <= OPEN_SHARE || open > HANGS {
        return vec![Making { open, ..w.clone() }];
    }
    // The stretches standing on something, joined over gaps no longer than `OPEN`.
    let gap = (OPEN / STEP).round() as usize;
    let mut out = Vec::new();
    let mut run: Option<(usize, usize)> = None;
    for (k, s) in solid.iter().enumerate() {
        if !s {
            continue;
        }
        run = match run {
            Some((first, last)) if k - last <= gap + 1 => Some((first, k)),
            Some((first, last)) => {
                out.push((first, last));
                Some((k, k))
            }
            None => Some((k, k)),
        };
    }
    out.extend(run);
    out.into_iter()
        .map(|(first, last)| Making {
            from: w.from + first as f64 * STEP,
            to: (w.from + (last + 1) as f64 * STEP).min(w.to),
            posts: true,
            // Its own share: a piece joined over gaps is a beam on posts when it is open for most of it.
            open: solid[first..=last].iter().filter(|s| !**s).count() as f64 / (last + 1 - first) as f64,
            ..w.clone()
        })
        .collect()
}

/// Whether nothing was scanned between the faces `a` and `b`, where they overlap, over most of their length (a window's
/// recess holds a blind's box), but for `faces` between them (a window's frame and glass): a wall's inside.
/// Whether a floor is seen between two faces over more of their length than a wall's doors take ([`FILLED_SHARE`]): `floor`
/// the [`STEP`] cells scanned round the storey's floor, looked for in the middle third between them.
fn floored(a: &Face, b: &Face, floor: &HashSet<(i64, i64)>) -> bool {
    let (n, d) = axes(a.angle);
    // Its middle third, at least [`FLOOR_INSET`] in: an old wall's plinth stands out at its foot, a corridor's floor runs across.
    let (a0, b0) = (a.offset.min(b.offset), a.offset.max(b.offset));
    let third = ((b0 - a0) / 3.0).max(FLOOR_INSET);
    let (lo, hi) = (a0 + third, b0 - third);
    let (from, to) = (a.from.max(b.from), a.to.min(b.to));
    if hi <= lo || to <= from || floor.is_empty() {
        return false;
    }
    let steps = ((to - from) / STEP).ceil().max(1.0) as usize;
    let across = ((hi - lo) / STEP).ceil().max(1.0) as usize;
    let seen = (0..steps)
        .filter(|&k| {
            let t = from + (k as f64 + 0.5) * STEP;
            (0..=across).any(|j| {
                let o = (lo + j as f64 * STEP).min(hi);
                let c = [n[0] * o + d[0] * t, n[1] * o + d[1] * t];
                floor.contains(&((c[0] / STEP).floor() as i64, (c[1] / STEP).floor() as i64))
            })
        })
        .count();
    seen as f64 > FILLED_SHARE * steps as f64
}

/// The [`STEP`] cells in which anything is scanned between `z.0` and `z.1` (mm): round a floor, the floor.
fn cells_seen(
    model: &Model,
    pc: &PointCloud,
    z: (f64, f64),
    spacing: f64,
    progress: Option<&Progress>,
) -> Result<HashSet<(i64, i64)>, String> {
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    let lift = model.elevation(pc.level) + pc.offset;
    let (lo, hi) = cloud.bounds();
    let (z0, z1) = ((z.0 - lift).max(lo[2]), (z.1 - lift).min(hi[2]));
    if z0 >= z1 {
        return Ok(HashSet::new());
    }
    let points = cloud.points_in([lo[0], lo[1], z0], [hi[0], hi[1], z1], spacing, READ_MOST, progress)?;
    let place = model.cloud_place(pc);
    Ok(points
        .iter()
        .map(|p| {
            let q = place(*p);
            ((q[0] / STEP).floor() as i64, (q[1] / STEP).floor() as i64)
        })
        .collect())
}

fn empty(a: &Face, b: &Face, faces: &[Face], all: &[[f64; 2]], margin: f64) -> bool {
    let (n, d) = axes(a.angle);
    let (lo, hi) = (a.offset.min(b.offset) + margin, a.offset.max(b.offset) - margin);
    let (from, to) = (a.from.max(b.from), a.to.min(b.to));
    if hi <= lo || to <= from {
        return true;
    }
    // Faces between them, as they run: a window's frame and glass in the wall's thickness.
    let within: Vec<&Face> = faces.iter().filter(|f| f.offset > lo && f.offset < hi && f.to > from && f.from < to).collect();
    // In steps along it: a window's recess in it holds a blind's box or a curtain, the rest of it nothing.
    let steps = ((to - from) / STEP).ceil().max(1.0) as usize;
    let mut count = vec![0_u32; steps];
    for p in all {
        let (o, t) = (dot(*p, n), dot(*p, d));
        if (lo..=hi).contains(&o)
            && (from..=to).contains(&t)
            && !within.iter().any(|f| (o - f.offset).abs() <= FACE_BAND && t >= f.from && t <= f.to)
        {
            let k = (((t - from) / STEP) as usize).min(steps - 1);
            count[k] += 1;
        }
    }
    let filled = count.iter().filter(|c| **c >= FILLED).count();
    filled as f64 <= FILLED_SHARE * steps as f64
}

/// How far from the face `f`, along its normal (signed), its wall's other face is in the scan, when on one side only the
/// points line up into a face as far as walls are thick (along a share [`OUTER`] of it at least), with nothing between: a
/// wall's inside, which no scanner sees into. A room's side has things in it at any distance; a wall's, nothing, then a face.
fn other_face(f: &Face, all: &[[f64; 2]]) -> Option<f64> {
    let (n, d) = axes(f.angle);
    let steps = ((f.to - f.from) / STEP).ceil().max(1.0) as usize;
    // The points beside it, as (how far out, which step along).
    let near: Vec<(f64, usize)> = all
        .iter()
        .filter_map(|p| {
            let (o, t) = (dot(*p, n) - f.offset, dot(*p, d));
            let k = ((t - f.from) / STEP).floor();
            (k >= 0.0 && t <= f.to && o.abs() > FACE_BAND && o.abs() <= THICK.1 + FACE_BAND).then(|| (o, (k as usize).min(steps - 1)))
        })
        .collect();
    let found = |side: f64| -> Option<f64> {
        // Each step's nearest point on this side: a face lines them up; a room's things lie anywhere.
        let mut first = vec![f64::INFINITY; steps];
        for &(o, k) in near.iter().filter(|(o, _)| o.signum() == side) {
            first[k] = first[k].min(o.abs());
        }
        let mut seen: Vec<f64> = first.iter().copied().filter(|o| o.is_finite()).collect();
        if (seen.len() as f64) < OUTER * steps as f64 {
            return None;
        }
        seen.sort_by(f64::total_cmp);
        let gap = seen[seen.len() / 2];
        // Most steps' nearest point at that distance: a face, and nothing before it.
        let on = seen.iter().filter(|o| (**o - gap).abs() <= 2.0 * FACE_BAND).count();
        let before = seen.iter().filter(|o| **o < gap - 2.0 * FACE_BAND).count();
        ((THICK.0..=THICK.1).contains(&gap) && on as f64 >= OUTER * steps as f64 && before as f64 <= FILLED_SHARE * on as f64)
            .then_some(side * gap)
    };
    match (found(1.0), found(-1.0)) {
        (Some(g), None) | (None, Some(g)) => Some(g),
        _ => None,
    }
}

/// Which side of the face `f` the room is, +1 along its normal or -1: the side more was scanned on, near it.
fn room_side(f: &Face, all: &[[f64; 2]]) -> f64 {
    let (n, d) = axes(f.angle);
    let (mut plus, mut minus) = (0_usize, 0_usize);
    for p in all {
        let (o, t) = (dot(*p, n) - f.offset, dot(*p, d));
        if t < f.from || t > f.to {
            continue;
        }
        if o > FACE_BAND && o < BEHIND {
            plus += 1;
        } else if o < -FACE_BAND && o > -BEHIND {
            minus += 1;
        }
    }
    if plus >= minus { 1.0 } else { -1.0 }
}

/// Which side of the face of `w`, seen from one side, the outdoors is, when the face runs on down past the floor (`below`,
/// what stands under it, in cells of [`STEP`]) along a share [`OUTER`] of it at least: the side the storey's floor (`cells`,
/// of [`CELL`], as `unplace` puts a point among them) is clearly not under.
fn outdoors(w: &Making, below: &HashSet<(i64, i64)>, cells: &HashSet<(i64, i64)>, unplace: &impl Fn([f64; 2]) -> [f64; 2]) -> Option<f64> {
    let (n, d) = axes(w.angle);
    let at = |o: f64, t: f64| [n[0] * (w.offset + o) + d[0] * t, n[1] * (w.offset + o) + d[1] * t];
    let steps = ((w.to - w.from) / STEP).ceil().max(1.0) as usize;
    let along = |k: usize| w.from + (k as f64 + 0.5) * STEP;
    let down = (0..steps)
        .filter(|&k| {
            let p = at(0.0, along(k));
            let (x, y) = ((p[0] / STEP).floor() as i64, (p[1] / STEP).floor() as i64);
            (-1..=1).any(|i| (-1..=1).any(|j| below.contains(&(x + i, y + j))))
        })
        .count();
    if (down as f64) < OUTER * steps as f64 {
        return None;
    }
    let over = |side: f64| {
        (0..steps)
            .filter(|&k| {
                let p = unplace(at(side * 1.5 * CELL, along(k)));
                cells.contains(&((p[0] / CELL).floor() as i64, (p[1] / CELL).floor() as i64))
            })
            .count()
    };
    let (plus, minus) = (over(1.0), over(-1.0));
    if plus >= 2 * minus.max(1) {
        Some(-1.0)
    } else if minus >= 2 * plus.max(1) {
        Some(1.0)
    } else {
        None
    }
}

/// The columns among the points `lower` (under the band over the doors, from [`FOOT`]) and `upper` (in it): the cells of
/// [`COLUMN_CELL`] both hold, standing on the floor too (`foot`, the faces seen in [`LOW`]), gathered where they lie together, each a column when it is as small as columns are
/// ([`COLUMN`]), not much longer than wide ([`SLENDER`]), seen on two sides at least, over the floor (`over_floor`) and in
/// none of `walls`. Measured square to the walls' first direction `angle`; round when a circle fits its points better than
/// a rectangle does.
fn standing_free(
    lower: &[[f64; 2]],
    upper: &[[f64; 2]],
    foot: &[[f64; 2]],
    angle: f64,
    walls: &[WallFound],
    over_floor: &dyn Fn([f64; 2]) -> bool,
) -> Vec<ColumnFound> {
    let cell = |p: &[f64; 2]| ((p[0] / COLUMN_CELL).floor() as i64, (p[1] / COLUMN_CELL).floor() as i64);
    let mut low: HashMap<(i64, i64), Vec<[f64; 2]>> = HashMap::new();
    for p in lower {
        low.entry(cell(p)).or_default().push(*p);
    }
    let high: HashSet<(i64, i64)> = upper.iter().map(cell).collect();
    let both: HashSet<(i64, i64)> = low.keys().filter(|c| high.contains(c)).copied().collect();
    // Near the floor too: what hangs from the ceiling (a lamp, a sign) reaches the band but not down there.
    let feet: HashSet<(i64, i64)> = foot.iter().map(cell).collect();
    // Gathered where they lie within two cells of each other: a column's faces, seen round it.
    let mut seen: HashSet<(i64, i64)> = HashSet::new();
    let mut groups: Vec<Vec<(i64, i64)>> = Vec::new();
    let mut start: Vec<&(i64, i64)> = both.iter().collect();
    start.sort();
    for &c in start {
        if !seen.insert(c) {
            continue;
        }
        let (mut group, mut todo) = (Vec::new(), vec![c]);
        while let Some(c) = todo.pop() {
            group.push(c);
            if group.len() > COLUMN_CELLS {
                break;
            }
            for i in -2..=2 {
                for j in -2..=2 {
                    let n = (c.0 + i, c.1 + j);
                    if both.contains(&n) && seen.insert(n) {
                        todo.push(n);
                    }
                }
            }
        }
        if group.len() <= COLUMN_CELLS {
            groups.push(group);
        }
    }
    let (n, d) = axes(angle);
    let mut out = Vec::new();
    for group in groups {
        let pts: Vec<[f64; 2]> = group.iter().filter_map(|c| low.get(c)).flatten().copied().collect();
        if pts.len() < COLUMN_POINTS {
            continue;
        }
        let standing = group.iter().filter(|c| (-1..=1).any(|i| (-1..=1).any(|j| feet.contains(&(c.0 + i, c.1 + j))))).count();
        if (standing as f64) < COLUMN_FOOT * group.len() as f64 {
            continue;
        }
        let (mut t0, mut t1, mut o0, mut o1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for p in &pts {
            let (o, t) = (dot(*p, n), dot(*p, d));
            (t0, t1, o0, o1) = (t0.min(t), t1.max(t), o0.min(o), o1.max(o));
        }
        let (width, depth) = (t1 - t0, o1 - o0);
        if !(COLUMN.0..=COLUMN.1).contains(&width)
            || !(COLUMN.0..=COLUMN.1).contains(&depth)
            || width.max(depth) > SLENDER * width.min(depth)
        {
            continue;
        }
        let (tm, om) = ((t0 + t1) / 2.0, (o0 + o1) / 2.0);
        let at = [n[0] * om + d[0] * tm, n[1] * om + d[1] * tm];
        if !over_floor(at) {
            continue;
        }
        // In a wall or by it: a pier, a wall's end, or what stands against a wall (shelves, a curtain), not a column. But a
        // wall that ends in it ran on along its face, the pillar's face in line with the wall's: the pillar is a column.
        let reach = width.max(depth) / 2.0 + COLUMN_CELL;
        let ends_in = |w: &WallFound| {
            let box_holds = |p: [f64; 2]| {
                let (o, t) = (dot(p, n), dot(p, d));
                t >= t0 - COLUMN_CELL && t <= t1 + COLUMN_CELL && o >= o0 - COLUMN_CELL && o <= o1 + COLUMN_CELL
            };
            body(w, w.from).into_iter().chain(body(w, w.to)).any(box_holds)
        };
        let in_wall = walls.iter().any(|w| {
            let l = (w.to[0] - w.from[0]).hypot(w.to[1] - w.from[1]);
            if l <= 0.0 || ends_in(w) {
                return false;
            }
            let u = [(w.to[0] - w.from[0]) / l, (w.to[1] - w.from[1]) / l];
            let v = [at[0] - w.from[0], at[1] - w.from[1]];
            let (along, across) = (dot(v, u), (v[0] * u[1] - v[1] * u[0]).abs());
            along >= -reach && along <= l + reach && across <= w.thickness / 2.0 + reach
        });
        if in_wall {
            continue;
        }
        // Round or square: which fits its points closer, a circle round its middle or the rectangle's sides.
        let radii: Vec<f64> = pts.iter().map(|p| (p[0] - at[0]).hypot(p[1] - at[1])).collect();
        let r = radii.iter().sum::<f64>() / radii.len() as f64;
        let off_circle = (radii.iter().map(|q| (q - r).powi(2)).sum::<f64>() / radii.len() as f64).sqrt();
        let off_sides = (pts
            .iter()
            .map(|p| {
                let (o, t) = (dot(*p, n), dot(*p, d));
                (o - o0).abs().min((o - o1).abs()).min((t - t0).abs()).min((t - t1).abs()).powi(2)
            })
            .sum::<f64>()
            / pts.len() as f64)
            .sqrt();
        let round = off_circle < ROUND * off_sides;
        // The sides seen: a rectangle's four, by a third of each at least; a round one's eighths.
        let seen = if round {
            let mut eighths = [false; 8];
            for p in &pts {
                let a = (p[1] - at[1]).atan2(p[0] - at[0]).to_degrees().rem_euclid(360.0);
                eighths[((a / 45.0) as usize).min(7)] = true;
            }
            eighths.iter().filter(|e| **e).count() as f64 / 2.0
        } else {
            let side = |near: &dyn Fn(f64, f64) -> Option<f64>, from: f64, to: f64| {
                let steps = ((to - from) / COLUMN_CELL).ceil().max(1.0) as usize;
                let mut hit = vec![false; steps];
                for p in &pts {
                    let (o, t) = (dot(*p, n), dot(*p, d));
                    if let Some(x) = near(o, t) {
                        hit[(((x - from) / COLUMN_CELL) as usize).min(steps - 1)] = true;
                    }
                }
                hit.iter().filter(|h| **h).count() * 3 >= steps
            };
            let band = 2.0 * FACE_BAND;
            [
                side(&|o, t| ((o - o0).abs() <= band).then_some(t), t0, t1),
                side(&|o, t| ((o - o1).abs() <= band).then_some(t), t0, t1),
                side(&|o, t| ((t - t0).abs() <= band).then_some(o), o0, o1),
                side(&|o, t| ((t - t1).abs() <= band).then_some(o), o0, o1),
            ]
            .iter()
            .filter(|s| **s)
            .count() as f64
        };
        if seen < 2.0 {
            continue;
        }
        let (mut confidence, mut reasons) = (1.0, Vec::new());
        if seen < 4.0 {
            confidence *= 0.7;
            reasons.push("seen from some sides only: its size is what was seen");
        }
        out.push(ColumnFound {
            at,
            width: if round { 2.0 * r } else { width },
            depth: if round { 2.0 * r } else { depth },
            angle: d[1].atan2(d[0]).to_degrees(),
            round,
            points: pts.len(),
            confidence,
            reasons,
        });
    }
    out.sort_by(|a, b| a.at[0].total_cmp(&b.at[0]).then(a.at[1].total_cmp(&b.at[1])));
    out
}

/// The wall `w` across its thickness at `p` on its axis: its axis and just inside its faces.
fn body(w: &WallFound, p: [f64; 2]) -> [[f64; 2]; 3] {
    let l = (w.to[0] - w.from[0]).hypot(w.to[1] - w.from[1]).max(1e-9);
    let across = [-(w.to[1] - w.from[1]) / l, (w.to[0] - w.from[0]) / l];
    let h = (w.thickness / 2.0 - 10.0).max(0.0);
    [p, [p[0] + across[0] * h, p[1] + across[1] * h], [p[0] - across[0] * h, p[1] - across[1] * h]]
}

/// Pulls each end of `w` whose thickness runs into the column `c` back along `w` to the column's face, keeping a wall 100 mm
/// long at least.
fn stop_at(w: &mut WallFound, c: &ColumnFound) {
    let holds = |p: [f64; 2]| {
        let v = [p[0] - c.at[0], p[1] - c.at[1]];
        if c.round {
            return v[0].hypot(v[1]) < c.width / 2.0;
        }
        let (s, k) = c.angle.to_radians().sin_cos();
        let (t, o) = (v[0] * k + v[1] * s, -v[0] * s + v[1] * k);
        t.abs() < c.width / 2.0 && o.abs() < c.depth / 2.0
    };
    let l = (w.to[0] - w.from[0]).hypot(w.to[1] - w.from[1]);
    if l <= 0.0 {
        return;
    }
    let u = [(w.to[0] - w.from[0]) / l, (w.to[1] - w.from[1]) / l];
    let at = |from: [f64; 2], t: f64| [from[0] + u[0] * t, from[1] + u[1] * t];
    let inside = |w: &WallFound, p: [f64; 2]| body(w, p).into_iter().any(holds);
    // How far along from `from` (towards `to`, or back) the wall runs out of the column, in steps of 10 mm.
    let out_of = |w: &WallFound, from: [f64; 2], sign: f64| {
        (0..=((l - 100.0) / 10.0).max(0.0) as usize).map(|k| k as f64 * 10.0).find(|t| !inside(w, at(from, sign * t)))
    };
    if inside(w, w.to)
        && let Some(t) = out_of(w, w.to, -1.0).filter(|t| *t > 0.0)
    {
        w.to = at(w.to, -t);
    }
    let l = (w.to[0] - w.from[0]).hypot(w.to[1] - w.from[1]);
    if inside(w, w.from)
        && l > 100.0
        && let Some(t) = out_of(w, w.from, 1.0).filter(|t| *t > 0.0)
    {
        w.from = at(w.from, t);
    }
}

/// Where the axes of `a` and `b` cross, as how far along each: none for walls near parallel.
fn crossing(a: &Making, b: &Making) -> Option<(f64, f64)> {
    let ((na, da), (nb, db)) = (axes(a.angle), axes(b.angle));
    // A point p = na*oa + da*t meets b's line where p·nb = ob.
    let k = dot(da, nb);
    if k.abs() < 0.5 {
        return None;
    }
    let t = (b.offset - a.offset * dot(na, nb)) / k;
    let p = [na[0] * a.offset + da[0] * t, na[1] * a.offset + da[1] * t];
    Some((t, dot(p, db)))
}

/// The thickness of a wall seen from one side: that of the walls of two faces meeting its ends, the median; or a guess.
fn guess_thickness(w: &Making, all: &[Making]) -> (f64, bool) {
    let mut met: Vec<f64> = all
        .iter()
        .filter_map(|o| {
            let t = o.thickness?;
            let (along, on_other) = crossing(w, o)?;
            let near_end = (along - w.from).abs().min((along - w.to).abs()) <= t + JOIN;
            let on = on_other >= o.from - JOIN && on_other <= o.to + JOIN;
            (near_end && on).then_some(t)
        })
        .collect();
    match median(&mut met) {
        Some(t) => (t, true),
        None => (THICKNESS, false),
    }
}

/// Why each of `walls` goes, or none for those that stay: what `fits` says against it, and of two whose bodies overlap (or lie within 30 mm of each other) along half the
/// shorter's length, the one seen from both sides, then the one with more points on its faces. Walls don't pass through
/// each other.
fn kept(walls: &[Making], fits: impl Fn(&Making) -> Option<&'static str>) -> Vec<Option<&'static str>> {
    let mut keep: Vec<Option<&'static str>> = walls.iter().map(&fits).collect();
    let points = |w: &Making| w.faces.iter().map(|f| f.points).sum::<usize>();
    let mut order: Vec<usize> = (0..walls.len()).collect();
    order.sort_by(|&a, &b| {
        let (x, y) = (&walls[a], &walls[b]);
        // One read under a window's glass comes after those read in the band, the parapet's faces only a guess at it.
        x.glazed.cmp(&y.glazed).then(y.faces.len().cmp(&x.faces.len())).then(points(y).cmp(&points(x))).then(a.cmp(&b))
    });
    for (k, &i) in order.iter().enumerate() {
        if keep[i].is_some() {
            continue;
        }
        for &j in &order[k + 1..] {
            let (a, b) = (&walls[i], &walls[j]);
            if keep[j].is_some() || apart(a.angle, b.angle) > 3.0 {
                continue;
            }
            let (ta, tb) = (a.thickness.unwrap_or(THICKNESS), b.thickness.unwrap_or(THICKNESS));
            // The same direction, or the opposite: offsets along the same normal either way.
            let same = (a.angle - b.angle).abs() < 90.0 || (a.angle - b.angle).abs() > 270.0;
            let ob = if same { b.offset } else { -b.offset };
            let (fb, tob) = if same { (b.from, b.to) } else { (-b.to, -b.from) };
            let gap = (a.offset - ob).abs() - ta / 2.0 - tb / 2.0;
            let overlap = a.to.min(tob) - a.from.max(fb);
            if gap < 30.0 && overlap >= (b.to - b.from).min(a.to - a.from) / 2.0 {
                keep[j] = Some("overlaps a wall seen from more sides or with more points");
            }
        }
    }
    keep
}

/// A wall read under a window's glass cut where a wall read in the band runs on along its line: left out if less than
/// `min_length` is left.
fn beside_band(walls: &mut [Making], keep: &mut [Option<&'static str>], min_length: f64) {
    for i in 0..walls.len() {
        if !walls[i].glazed || keep[i].is_some() {
            continue;
        }
        for j in 0..walls.len() {
            let (a, b) = (&walls[i], &walls[j]);
            if j == i || b.glazed || keep[j].is_some() || apart(a.angle, b.angle) > 3.0 {
                continue;
            }
            let same = (a.angle - b.angle).abs() < 90.0 || (a.angle - b.angle).abs() > 270.0;
            let ob = if same { b.offset } else { -b.offset };
            let (fb, tb) = if same { (b.from, b.to) } else { (-b.to, -b.from) };
            let gap = (a.offset - ob).abs() - a.thickness.unwrap_or(THICKNESS) / 2.0 - b.thickness.unwrap_or(THICKNESS) / 2.0;
            if gap >= 30.0 || tb <= a.from || fb >= a.to {
                continue;
            }
            let w = &mut walls[i];
            if fb <= w.from {
                w.from = w.from.max(tb);
            }
            if tb >= w.to {
                w.to = w.to.min(fb);
            }
        }
        if walls[i].to - walls[i].from < min_length {
            keep[i] = Some("overlaps a wall seen from more sides or with more points");
        }
    }
}

/// How far a wall of two faces runs on past the line of a face seen from one side, on each side of it, for that face to be
/// furniture's (a tall cupboard's front, a boxing's) rather than a wall's, mm: a wall's face would stop it there.
const RUNS_ON: f64 = 300.0;

/// A wall seen from one side that a wall of two faces runs on through, past its line on both sides by [`RUNS_ON`] and
/// crossing it away from its ends: left out, as the front of what stands against a wall.
fn run_through(walls: &[Making], keep: &mut [Option<&'static str>]) {
    for (i, a) in walls.iter().enumerate() {
        if a.faces.len() >= 2 || a.glazed || keep[i].is_some() {
            continue;
        }
        let ta = a.thickness.unwrap_or(THICKNESS);
        let through = walls.iter().enumerate().any(|(j, b)| {
            if j == i || b.faces.len() < 2 || keep[j].is_some() {
                return false;
            }
            let Some((along, on_other)) = crossing(a, b) else { return false };
            let tb = b.thickness.unwrap_or(THICKNESS);
            along - a.from > tb / 2.0 + RUNS_ON
                && a.to - along > tb / 2.0 + RUNS_ON
                && on_other - b.from > ta / 2.0 + RUNS_ON
                && b.to - on_other > ta / 2.0 + RUNS_ON
        });
        if through {
            keep[i] = Some("a wall runs on through it: the front of what stands against a wall");
        }
    }
}

/// How near a wall a face seen from one side stands, mm between them, for there to be no passage between them: what hangs or
/// stands before the wall (a curtain, a blind, a screen, a cupboard), not a wall of its own.
const PASSAGE: f64 = 600.0;

/// A wall seen from one side whose face stands before a wall of two faces, parallel and nearer it than [`PASSAGE`], along it
/// all its length: left out.
fn before_wall(walls: &[Making], keep: &mut [Option<&'static str>]) {
    for (i, a) in walls.iter().enumerate() {
        let [face] = a.faces.as_slice() else { continue };
        if a.glazed || keep[i].is_some() {
            continue;
        }
        let near = walls.iter().enumerate().any(|(j, b)| {
            if j == i || b.faces.len() < 2 || keep[j].is_some() || apart(a.angle, b.angle) > 3.0 {
                return false;
            }
            let same = (a.angle - b.angle).abs() < 90.0 || (a.angle - b.angle).abs() > 270.0;
            let ob = if same { b.offset } else { -b.offset };
            let (fb, tb) = if same { (b.from, b.to) } else { (-b.to, -b.from) };
            let gap = (face.offset - ob).abs() - b.thickness.unwrap_or(THICKNESS) / 2.0;
            gap < PASSAGE && a.from >= fb - JOIN && a.to <= tb + JOIN
        });
        if near {
            keep[i] = Some("it hangs or stands close before a wall: a curtain, a blind, a screen or a cupboard");
        }
    }
}

/// Each end of each wall moved to where its axis meets the axis of a wall it runs into, within half their thicknesses and
/// [`JOIN`] ([`CORNER`] where the other wall ends there too): corners and junctions closed.
fn join(walls: &mut [Making]) {
    for i in 0..walls.len() {
        for end in [false, true] {
            let here = if end { walls[i].to } else { walls[i].from };
            let mut best: Option<(f64, f64)> = None;
            for j in 0..walls.len() {
                if i == j {
                    continue;
                }
                let (a, b) = (&walls[i], &walls[j]);
                let Some((along, on_other)) = crossing(a, b) else { continue };
                let (ta, tb) = (a.thickness.unwrap_or(THICKNESS), b.thickness.unwrap_or(THICKNESS));
                let reach_a = tb / 2.0 + JOIN;
                let reach_b = ta / 2.0 + JOIN;
                // A corner: the other wall ends where they'd meet too, so the end may be farther from it, where its face
                // was in shadow or hidden by what stood in the corner. Not one read under a window, which ends at its jamb.
                // It only lengthens a wall, never cuts one back.
                let beyond = if end { along >= here } else { along <= here };
                let corner = beyond && !a.glazed && (on_other - b.from).abs().min((on_other - b.to).abs()) <= reach_b;
                let reach_a = if corner { tb / 2.0 + CORNER } else { reach_a };
                if (along - here).abs() <= reach_a
                    && on_other >= b.from - reach_b
                    && on_other <= b.to + reach_b
                    && best.is_none_or(|(d, _)| (along - here).abs() < d)
                {
                    best = Some(((along - here).abs(), along));
                }
            }
            if let Some((_, along)) = best {
                if end {
                    walls[i].to = along;
                } else {
                    walls[i].from = along;
                }
            }
        }
    }
}

/// The walls of the storey on the level at `base` (the model's height) in the scan `pc` places: the faces standing in `band`
/// (mm over the level; by default from over the doors to under the ceiling the scan shows), read `spacing` mm apart, paired
/// into walls `min_length` long at least, their ends joined.
/// The top of the storey whose floor is at `base` (an elevation): its ceiling as `scan_levels` sees it, or a storey's height
/// over its floor where none was seen.
pub fn storey_top(model: &Model, pc: &PointCloud, base: f64, progress: Option<&Progress>) -> Result<f64, String> {
    let storeys = levels(model, pc, SPACING, 10.0, progress)?.storeys;
    Ok(storeys.iter().find(|s| (s.elevation - base).abs() <= 300.0).and_then(|s| s.ceiling).unwrap_or(base + HEIGHT))
}

pub fn walls(
    model: &Model,
    pc: &PointCloud,
    base: f64,
    band: Option<(f64, f64)>,
    spacing: f64,
    min_length: f64,
    progress: Option<&Progress>,
) -> Result<Walls, String> {
    // The storey's ceiling, from a coarse look at the scan.
    let storeys = levels(model, pc, SPACING, 10.0, progress)?.storeys;
    let storey = storeys.iter().find(|s| (s.elevation - base).abs() <= 300.0);
    let ceiling = storey.and_then(|s| s.ceiling);
    // Where its floor was scanned; and the storey's inside, where its floor or its ceiling was (a strip whose floor lies
    // lower, or hidden, is under its ceiling still), and a cell further round: a wall stands on its edge at most.
    let scanned: Option<HashSet<(i64, i64)>> = storey.map(|s| s.cells.iter().copied().collect());
    let floor: Option<HashSet<(i64, i64)>> = storey.map(|s| {
        s.cells.iter().chain(&s.covered).flat_map(|&(x, y)| (-1..=1).flat_map(move |i| (-1..=1).map(move |j| (x + i, y + j)))).collect()
    });
    let unplace = {
        let (sin, cos) = pc.angle.to_radians().sin_cos();
        let at = pc.at;
        move |p: [f64; 2]| {
            let (x, y) = (p[0] - at.0, p[1] - at.1);
            [x * cos + y * sin, -x * sin + y * cos]
        }
    };
    let top = ceiling.unwrap_or(base + HEIGHT);
    let band = band.unwrap_or_else(|| {
        let hi = top - base - UNDER_CEILING;
        let lo = if hi - OVER_DOORS >= 150.0 { OVER_DOORS } else { (hi - 300.0).max(0.0) };
        (lo, hi)
    });
    if let Some(p) = progress {
        p.stage("Finding wall faces", 0);
    }
    let (up, all) = uprights(model, pc, (base + band.0, base + band.1), spacing, progress)?;
    let low_band = (LOW.0, LOW.1.min(band.0));
    let (low, _) = if low_band.0 < low_band.1 {
        uprights(model, pc, (base + low_band.0, base + low_band.1), spacing, progress)?
    } else {
        (Vec::new(), Vec::new())
    };
    // What stands under the band, more coarsely: whether a wall stands on anything there.
    let under: HashMap<(i64, i64), Vec<[f64; 2]>> = if FOOT < band.0 {
        let (_, all) = uprights(model, pc, (base + FOOT, base + band.0), spacing.max(SPACING), progress)?;
        let mut grid: HashMap<(i64, i64), Vec<[f64; 2]>> = HashMap::new();
        for p in all {
            grid.entry(((p[0] / STEP).floor() as i64, (p[1] / STEP).floor() as i64)).or_default().push(p);
        }
        grid
    } else {
        HashMap::new()
    };
    // What stands just under the floor: an outer wall's face, which runs on down to the ground.
    let below: HashSet<(i64, i64)> = uprights(model, pc, (base - BELOW.0, base - BELOW.1), spacing.max(SPACING), progress)?
        .1
        .iter()
        .map(|p| ((p[0] / STEP).floor() as i64, (p[1] / STEP).floor() as i64))
        .collect();
    // What is scanned round the floor: a corridor's floor between two faces, where a wall has none.
    let floor_cells = cells_seen(model, pc, (base - FLOOR_SEEN.0, base + FLOOR_SEEN.1), spacing.max(SPACING), progress)?;
    if let Some(p) = progress {
        p.check()?;
    }
    let dirs = directions(&up);
    let mut making: Vec<Making> = Vec::new();
    for &angle in &dirs {
        let found = faces(&up, &low, angle, spacing, min_length, band.1 - band.0);
        making.extend(pair(&found, &all, &under, &floor_cells));
    }
    // How bright the scan's wall faces are, in the middle: a face seen from one side whose points are faint against them
    // is glass, or what a pane of glass mirrors.
    let bright = median(&mut up.iter().filter_map(|u| u.lit.map(f64::from)).collect::<Vec<f64>>());
    let faint = |w: &Making| {
        let (sum, n) =
            w.faces.iter().filter_map(|f| f.lit.map(|l| (l * f.points as f64, f.points))).fold((0.0, 0), |a, b| (a.0 + b.0, a.1 + b.1));
        w.faces.len() < 2 && bright.is_some_and(|b| n > 0 && sum / (n as f64) < b * FAINT)
    };
    // A window's glass: the wall it stands in read under it, from its parapet's two faces.
    if !low.is_empty() && making.iter().any(faint) {
        let sills: Vec<Face> = dirs.iter().flat_map(|&a| faces(&low, &[], a, spacing, min_length, low_band.1 - low_band.0)).collect();
        for w in &mut making {
            if faint(w)
                && let Some(m) = under_window(w, &sills)
            {
                *w = m;
            }
        }
    }
    // A face seen from one side that runs on down past the floor is an outer wall's outside: the room it was scanned from
    // is outdoors, the side off the floor, and the wall lies behind it, over the floor.
    if let Some(cells) = &scanned {
        for w in making.iter_mut().filter(|w| w.thickness.is_none()) {
            if let Some(room) = outdoors(w, &below, cells, &unplace) {
                w.room = room;
            }
        }
    }
    // A wall seen from one side takes the thickness of those it meets, its axis behind its face, away from the room.
    let guessed: Vec<(f64, bool)> =
        making.iter().map(|w| if w.thickness.is_some() { (0.0, true) } else { guess_thickness(w, &making) }).collect();
    let mut sure_thickness = Vec::with_capacity(making.len());
    for (w, (t, met)) in making.iter_mut().zip(guessed) {
        if w.thickness.is_none() {
            w.offset -= w.room * t / 2.0;
            w.thickness = Some(t);
            sure_thickness.push(met);
        } else {
            sure_thickness.push(true);
        }
    }
    let (making, sure_thickness): (Vec<Making>, Vec<bool>) =
        making.iter().zip(sure_thickness).flat_map(|(w, sure)| standing(w, &under).into_iter().map(move |w| (w, sure))).unzip();
    let mut making = making;
    // Whether `w` at `t` along it stands over the storey's floor: on its axis, or on either side just past its faces, as an
    // outer wall stands beside the floor, not over it.
    let over = |w: &Making, t: f64| {
        floor.as_ref().is_none_or(|cells| {
            let (n, d) = axes(w.angle);
            let beside = w.thickness.unwrap_or(THICKNESS) / 2.0 + CELL / 2.0;
            [0.0, beside, -beside].iter().any(|o| {
                let p = unplace([n[0] * (w.offset + o) + d[0] * t, n[1] * (w.offset + o) + d[1] * t]);
                cells.contains(&((p[0] / CELL).floor() as i64, (p[1] / CELL).floor() as i64))
            })
        })
    };
    // Its ends off the floor cut off: a face run on over a gap to something outdoors, a post or a fence.
    for w in &mut making {
        let steps = ((w.to - w.from) / TRIM).ceil().max(1.0) as usize;
        let at = |k: usize| w.from + (w.to - w.from) * k as f64 / steps as f64;
        let inside: Vec<usize> = (0..=steps).filter(|&k| over(w, at(k))).collect();
        if let (Some(&first), Some(&last)) = (inside.first(), inside.last()) {
            let (from, to) = (at(first.saturating_sub(1)), at((last + 1).min(steps)));
            (w.from, w.to) = (from, to);
        }
    }
    join(&mut making);
    let keep = kept(&making, |w| {
        // Over its storey's floor, half of it at least; seen from one side, a metre long at least.
        let length = w.to - w.from;
        let on_floor = {
            let steps = (length / TRIM).ceil().max(1.0) as usize;
            let inside = (0..=steps).filter(|k| over(w, w.from + length * *k as f64 / steps as f64)).count();
            inside * 2 > steps
        };
        if w.open > HANGS {
            Some("nothing stands under it: a beam's side or a lowered ceiling's edge")
        } else if w.posts && w.open > OPEN_SHARE {
            Some("a beam on posts: it stands on nothing for most of its length")
        } else if w.posts && length < min_length.max(PILLAR) {
            Some("a pillar or a post: what stands on it stands on nothing between pillars")
        } else if faint(w) {
            Some("its points are faint: glass, or what a pane of glass mirrors")
        } else if length < min_length {
            Some("shorter than asked")
        } else if !on_floor {
            Some("not over the storey's floor")
        } else if !w.glazed && w.faces.iter().map(|f| f.tall).fold(0.0, f64::max) < TALL.min((band.1 - band.0) * 2.0 / 3.0) {
            Some("it stands only a step high in the band: a stair's riser or a shelf's edge")
        } else if w.faces.len() < 2 && length < 1000.0 {
            Some("seen from one side and under a metre long")
        } else {
            None
        }
    });
    let mut keep = keep;
    beside_band(&mut making, &mut keep, min_length);
    run_through(&making, &mut keep);
    before_wall(&making, &mut keep);
    let (mut out, mut dropped): (Vec<WallFound>, Vec<WallFound>) = (Vec::new(), Vec::new());
    for ((w, met), why) in making.iter().zip(sure_thickness).zip(keep) {
        let length = w.to - w.from;
        let (n, d) = axes(w.angle);
        let at = |t: f64| [n[0] * w.offset + d[0] * t, n[1] * w.offset + d[1] * t];
        let points = w.faces.iter().map(|f| f.points).sum();
        let rms = w.faces.iter().map(|f| f.rms).fold(0.0, f64::max);
        let (mut confidence, mut reasons) = (1.0, Vec::new());
        if w.faces.len() < 2 {
            confidence *= 0.6;
            reasons.push(if w.beside {
                "seen from one side: as thick as a face beside it, seen along part of it"
            } else if met {
                "seen from one side: as thick as the walls it meets"
            } else {
                "seen from one side: its thickness is a guess"
            });
        }
        if length < 1000.0 {
            confidence *= 0.7;
            reasons.push("short");
        }
        if rms > 6.0 {
            confidence *= 0.8;
            reasons.push("its face is uneven");
        }
        if w.filled {
            confidence *= 0.8;
            reasons.push("something was scanned in it: a window's recess, or a shelf before a wall");
        }
        if w.glazed {
            confidence *= 0.8;
            reasons.push("its band is a window's glass: read under the window, from its parapet");
        }
        if w.posts {
            confidence *= 0.5;
            reasons.push("cut where it stands on nothing: over pillars or posts, or a wide opening");
        }
        let found = WallFound {
            from: at(w.from),
            to: at(w.to),
            thickness: w.thickness.unwrap_or(THICKNESS),
            faces: w.faces.len() as u8,
            points,
            rms,
            confidence,
            reasons,
            dropped: why,
            open: w.open,
            slant: 0.0,
            rise: None,
            bend: None,
        };
        if why.is_some() { dropped.push(found) } else { out.push(found) }
    }
    // Columns: what stands both under the band and in it, small and on its own, over the floor and in no wall.
    let lower: Vec<[f64; 2]> = under.values().flatten().copied().collect();
    let columns = match dirs.first() {
        Some(&angle) => standing_free(&lower, &all, &low.iter().map(|u| u.at).collect::<Vec<_>>(), angle, &out, &|p| {
            floor.as_ref().is_none_or(|cells| {
                let p = unplace(p);
                cells.contains(&((p[0] / CELL).floor() as i64, (p[1] / CELL).floor() as i64))
            })
        }),
        None => Vec::new(),
    };
    // A wall's end in a column is pulled back to the column's face: its face ran on along the column's.
    for w in &mut out {
        for c in &columns {
            stop_at(w, c);
        }
    }
    let unexplained = unexplained(&up, &out, &columns);
    // The slanted walls: an attic's lining, which the band, looking for upright faces, passes by.
    out.extend(slanted::slanted(model, pc, base, top, min_length, progress)?);
    Ok(Walls {
        walls: out,
        columns,
        dropped,
        base,
        top,
        ceiling: ceiling.is_some(),
        band: (base + band.0, base + band.1),
        directions: dirs,
        points: all.len(),
        unexplained,
    })
}

/// How near a wall's face, or a column, an upright point is explained by it, mm (past its face, and its ends).
const EXPLAINED: f64 = 150.0;
/// The cells unexplained points are joined in, mm; a place's least extent, mm, and its least points; the most places listed;
/// how far past its points a place's box reaches, mm.
const PLACE_CELL: f64 = 250.0;
const PLACE_LEAST: f64 = 600.0;
const PLACE_POINTS: usize = 40;
const PLACES: usize = 12;
const PLACE_PAD: f64 = 500.0;
/// A place wider than this, mm, is split in tiles this wide.
const PLACE_MOST: f64 = 6000.0;
const PLACE_TILE: f64 = 5000.0;

/// The places whose upright points no wall in `walls` nor column in `columns` explains ([`Walls::unexplained`]).
fn unexplained(up: &[Upright], walls: &[WallFound], columns: &[ColumnFound]) -> Vec<([f64; 2], [f64; 2], usize)> {
    let near_wall = |p: [f64; 2], w: &WallFound| {
        let (dx, dy) = (w.to[0] - w.from[0], w.to[1] - w.from[1]);
        let l = dx.hypot(dy);
        if l <= 0.0 {
            return false;
        }
        let (u, n) = ([dx / l, dy / l], [-dy / l, dx / l]);
        let r = [p[0] - w.from[0], p[1] - w.from[1]];
        let (t, o) = (dot(r, u), dot(r, n).abs());
        t >= -EXPLAINED && t <= l + EXPLAINED && o <= w.thickness / 2.0 + EXPLAINED
    };
    let near_column = |p: [f64; 2], k: &ColumnFound| (p[0] - k.at[0]).hypot(p[1] - k.at[1]) <= k.width.max(k.depth) + EXPLAINED;
    let mut cells: HashMap<(i64, i64), Vec<[f64; 2]>> = HashMap::new();
    for u in up {
        if walls.iter().any(|w| near_wall(u.at, w)) || columns.iter().any(|k| near_column(u.at, k)) {
            continue;
        }
        cells.entry(((u.at[0] / PLACE_CELL).floor() as i64, (u.at[1] / PLACE_CELL).floor() as i64)).or_default().push(u.at);
    }
    let mut keys: Vec<(i64, i64)> = cells.keys().copied().collect();
    keys.sort_unstable();
    let mut seen: HashSet<(i64, i64)> = HashSet::new();
    let mut places = Vec::new();
    for start in keys {
        if !seen.insert(start) {
            continue;
        }
        let (mut stack, mut members) = (vec![start], Vec::new());
        while let Some(k) = stack.pop() {
            members.extend(cells.get(&k).into_iter().flatten().copied());
            for dx in -1..=1 {
                for dy in -1..=1 {
                    let m = (k.0 + dx, k.1 + dy);
                    if cells.contains_key(&m) && seen.insert(m) {
                        stack.push(m);
                    }
                }
            }
        }
        // A large one, a loft's clutter run together, in tiles a picture can show closely.
        let bounds = |ps: &[[f64; 2]]| {
            ps.iter().fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), p| {
                ([lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])])
            })
        };
        let (lo, hi) = bounds(&members);
        let parts: Vec<Vec<[f64; 2]>> = if (hi[0] - lo[0]).max(hi[1] - lo[1]) <= PLACE_MOST {
            vec![members]
        } else {
            let mut tiles: HashMap<(i64, i64), Vec<[f64; 2]>> = HashMap::new();
            for p in members {
                tiles.entry(((p[0] / PLACE_TILE).floor() as i64, (p[1] / PLACE_TILE).floor() as i64)).or_default().push(p);
            }
            let mut keys: Vec<(i64, i64)> = tiles.keys().copied().collect();
            keys.sort_unstable();
            keys.into_iter().filter_map(|k| tiles.remove(&k)).collect()
        };
        for part in parts {
            let (lo, hi) = bounds(&part);
            if part.len() >= PLACE_POINTS && (hi[0] - lo[0]).max(hi[1] - lo[1]) >= PLACE_LEAST {
                places.push(([lo[0] - PLACE_PAD, lo[1] - PLACE_PAD], [hi[0] + PLACE_PAD, hi[1] + PLACE_PAD], part.len()));
            }
        }
    }
    places.sort_by_key(|p| std::cmp::Reverse(p.2));
    places.truncate(PLACES);
    places
}
