//! Roofs read from a scan ([scan to model](../../../../docs/areas/scan-to-model.md#roofs)): the scan's top seen from above in
//! cells, those high over the ground and facing up split into planes, the planes meeting without a step joined into roofs, and
//! each roof described as the `roof` command builds one: its eaves' outline, their height, and a slope for each edge, or a
//! gable where its plane runs along it. Flat, lean-to, gable and hip roofs, and roofs of them together, are one description.

use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};

use rayon::prelude::*;

use crate::cloud::fit;
use crate::model::{Model, PointCloud};
use crate::progress::Progress;

/// The cells the scan's top is read in, mm square.
pub const ROOF_CELL: f64 = 100.0;
/// A roof's lining, seen from inside, lies this deep under its top at least and at most, vertically, mm.
const LINING_NEAREST: f64 = 80.0;
const LINING_DEEPEST: f64 = 1000.0;
/// A roof cell slopes 10° at least (the cosine of its slope at most this) for its lining to be read there.
const LINING_LEVEL: f64 = 0.985;
/// The share of a roof's sloping cells that must show its lining.
const LINING_SEEN: f64 = 0.25;
/// A roof stands this far over the ground at least, mm: lower, a car's or a bin's top, a step or a terrace.
const ABOVE: f64 = 2200.0;
/// A roof's cell faces up at least this much (its normal's upright part, the cosine of 70°): steeper is a wall.
const UP: f64 = 0.34;
/// A cell lies on a plane when its neighbours' tops stray from the plane through them by less than this, mm.
const PLANAR: f64 = 15.0;
/// A cell joins a plane when its normal turns from the plane's by less than this, degrees,
const TURN: f64 = 10.0;
/// and its top lies this near it, mm.
const NEAR: f64 = 60.0;
/// Two planes are one roof where they meet within this of each other's height, mm: a ridge, a hip or a valley; more, a step
/// (a lean-to against a wall, a lower roof).
const STEP: f64 = 150.0;
/// How many cells apart two planes' cells may lie and meet: the cells along a ridge, a hip or a valley are too bent for
/// either plane.
const REACH: i64 = 3;
/// How many cells a plane's cell lies inside it all round to be its inside: a plane with too few of them is a strip.
const THIN: i64 = 2;
/// How far an eave's edge may turn from its plane's level line, degrees, and lie from it, mm, to be laid on it.
const ALONG: f64 = 25.0;
const SHIFT: f64 = 300.0;
/// How far an edge between two planes may lie from the line they meet along to be laid on it, mm.
const TO_MEETING: f64 = 1500.0;
/// A step in a ragged eave shorter than this is left out of its outline, mm.
const STEP_OUT: f64 = 1500.0;
/// How far a stretch where two planes lie side by side may lie from the line they meet along to fold along it, mm: farther,
/// they step, one over the other.
const FOLD_OFF: f64 = 400.0;
/// Ends of folds nearer than this are one point, mm: where three planes meet, or a fold meets the outline's corner.
const JUNCTION: f64 = 1000.0;
/// How near a fold's height at a corner must be the corner's for its end to be taken there, mm.
const CORNER_AGREES: f64 = 100.0;
/// How far a fold's free end runs on to reach the outline, mm.
const EXTEND: f64 = 2000.0;
/// A plane's outline narrower than this on average (twice its area over its perimeter), mm, is a sliver.
const SLIVER: f64 = 300.0;
/// How near a flat roof's outline must come to a higher roof's to stand against it, mm, and how far under that one's eaves
/// its top lies.
const BESIDE: f64 = 1000.0;
const BELOW: f64 = 1000.0;
/// The most a terrace, a balcony or a canopy covers, m², and at most half the roof beside it: more is a lower building's roof.
const TERRACE: f64 = 60.0;
/// How much more a plane's cells' hull may cover than they do to be its outline.
const HULL: f64 = 1.35;
/// The most edges a plane's laid outline may have before it is simplified more: a roof's plane has a few.
const MOST_EDGES: usize = 12;
/// The fewest cells two planes meet along to be one roof.
const MEET: usize = 3;
/// A plane sloping less than this is flat, degrees.
const FLAT: f64 = 5.0;
/// How sharp an outline's corner may turn back, degrees: sharper is a spike, left out.
const SPIKE: f64 = 20.0;
/// How far a flat roof's top may fall to its drains, mm, and still be one level roof.
const FALLS: f64 = 600.0;
/// The outline is simplified to within this of its cells' edges, mm.
const SIMPLIFY: f64 = 150.0;
/// An edge within this of a roof's direction is laid along it, degrees.
pub(crate) const SNAP: f64 = 12.0;
/// An edge shorter than this is dropped from the outline, mm,
const SHORTEST: f64 = 250.0;
/// and one slanting across the roof's directions shorter than this: a corner cut off where the cells along its hip were too
/// bent for a plane.
const CORNER_CUT: f64 = 600.0;
/// The share of a plane's downhill that runs out across an edge for it to be an eave: less, the plane runs along it (a
/// verge, a gable's edge); rising across it, the high edge of a lean-to.
const EAVE: f64 = 0.35;
/// Eaves this far apart in height are not one level, mm.
const UNEVEN: f64 = 300.0;
/// A roof's top strays this far from the roof its outline and slopes make (root mean square, mm) before it's said.
const MISFIT: f64 = 150.0;
/// How far a shed's corners may stand from the plane it was found in, built as a footprint roof sloping on its eave alone, for
/// it to be built so (its pitch then edited edge by edge) rather than as a flat roof with its corners raised (mm).
const PITCHED: f64 = 30.0;
/// The most cells read.
const MOST_CELLS: usize = 20_000_000;

/// A roof found: its eaves' outline counterclockwise (the model's plan, mm), their height (the model's), and for each edge,
/// edge i running from point i to the next, its slope in degrees or a gable (0 and listed in `gables`).
#[derive(Clone, Debug)]
pub struct RoofFound {
    pub boundary: Vec<[f64; 2]>,
    pub eave: f64,
    pub slopes: Vec<f64>,
    pub gables: Vec<usize>,
    /// "flat", "shed", "gable", "hip" or "complex".
    pub kind: &'static str,
    /// Its planes, and how many of them slope.
    pub planes: usize,
    pub sloped: usize,
    /// Its top's area seen from above, m².
    pub area: f64,
    /// How far its cells' tops stray from its planes, and from the roof its outline and slopes make (root mean square, mm).
    pub rms: f64,
    pub fit: f64,
    pub confidence: f64,
    pub reasons: Vec<&'static str>,
    /// The roof it is a plane of, numbered from 0 among the roofs built plane by plane (their planes don't make one
    /// footprint: wings, eaves at different heights, a rounded end), and what kind that roof is.
    pub group: Option<usize>,
    pub group_kind: Option<&'static str>,
    /// A plane of such a roof: its top's height (the model's) at each corner of `boundary`, which it is built by (a flat roof
    /// whose corners are raised to them), however its outline runs; empty for a roof built by its slopes.
    pub heights: Vec<f64>,
    /// The lines such a roof folds along (its ridges, hips and valleys), each end with its height (the model's).
    pub folds: Vec<[[f64; 3]; 2]>,
    /// Its planes' cells (x and y over [`ROOF_CELL`]), each with the plane's number among its planes: what it was read from,
    /// for drawing a review.
    pub cells: Vec<([i64; 2], usize)>,
    /// How bright its points are, in the middle (0 to 255 over the scan's range), if the scan has intensities.
    pub lit: Option<f64>,
    /// How thick it is, square to its slope, mm, where the scan shows its underside from inside (an attic's lining).
    pub thickness: Option<f64>,
    /// Whether a footprint roof sloping on its eave alone (`slopes`, `gables`) is its plane at every corner, within
    /// [`PITCHED`]: built so first, its pitch then edited edge by edge, and by its `heights` where the model can't slope it so.
    pub pitched: bool,
}

/// The roofs of a scan, and what was read: the ground's height (the model's) and the cells of the scan's top.
#[derive(Clone, Debug)]
pub struct Roofs {
    pub roofs: Vec<RoofFound>,
    /// What was found and left out, each with why: a roof whose points are faint.
    pub dropped: Vec<RoofFound>,
    pub ground: f64,
    pub cells: usize,
}

pub(crate) type Cell = (i64, i64);
/// A plane's eave: the edge it slopes from and the slope, if it has one.
type Eave = Option<(usize, f64)>;
/// An outline and each edge's plane, if an eave.
type Laid = (Vec<[f64; 2]>, Vec<Option<usize>>);
/// An edge as a line: a point on it, its direction, its plane if an eave, its length, and the plane it is a step of a ragged
/// eave down, if it may be left out.
type Step = ([f64; 2], [f64; 2], Option<usize>, f64, Option<usize>);

/// A cell of the scan's top: its highest point (the model's), and where it lies on a plane through its neighbours, that
/// plane's normal (up) and how far they stray from it.
#[derive(Clone, Copy, Debug)]
struct Top {
    at: [f64; 3],
    normal: Option<[f64; 3]>,
}

/// A plane of a roof: its cells and the plane through their tops.
#[derive(Clone, Debug)]
struct Patch {
    cells: Vec<Cell>,
    plane: fit::Plane,
}

impl Patch {
    /// Its slope, degrees from level.
    fn slope(&self) -> f64 {
        self.plane.normal[2].clamp(-1.0, 1.0).acos().to_degrees()
    }

    /// Which way it falls in plan, a unit vector; none for a level one.
    fn down(&self) -> Option<[f64; 2]> {
        let [x, y, _] = self.plane.normal;
        let l = x.hypot(y);
        (l > 1e-6).then(|| [x / l, y / l])
    }

    /// Its height over `p` in plan.
    fn z(&self, p: [f64; 2]) -> f64 {
        let [nx, ny, nz] = self.plane.normal;
        let a = self.plane.at;
        if nz.abs() < 1e-6 { a[2] } else { a[2] - (nx * (p[0] - a[0]) + ny * (p[1] - a[1])) / nz }
    }
}

fn cell_of(p: [f64; 2]) -> Cell {
    ((p[0] / ROOF_CELL).floor() as i64, (p[1] / ROOF_CELL).floor() as i64)
}

fn middle(c: Cell) -> [f64; 2] {
    [(c.0 as f64 + 0.5) * ROOF_CELL, (c.1 as f64 + 0.5) * ROOF_CELL]
}

fn angle_between(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]).clamp(-1.0, 1.0).acos().to_degrees()
}

/// The roofs of the scan `pc` places, read `spacing` mm apart: planes of at least `min_area` m².
pub fn roofs(model: &Model, pc: &PointCloud, spacing: f64, min_area: f64, progress: Option<&Progress>) -> Result<Roofs, String> {
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    if let Some(p) = progress {
        p.stage("Reading the scan's top", 0);
    }
    let (lo, hi) = cloud.bounds();
    let (read, levels) = cloud.points_lit_in(lo, hi, spacing, super::READ_MOST, progress)?;
    let place = model.cloud_place(pc);
    let mut tops: HashMap<Cell, [f64; 3]> = HashMap::new();
    // Each cell's top point's intensity, if the scan has them.
    let mut lit: HashMap<Cell, u8> = HashMap::new();
    for (i, p) in read.iter().enumerate() {
        let q = place(*p);
        if !q.iter().all(|v| v.is_finite()) {
            continue;
        }
        let c = cell_of([q[0], q[1]]);
        if tops.len() >= MOST_CELLS && !tops.contains_key(&c) {
            continue;
        }
        let e = tops.entry(c).or_insert([q[0], q[1], f64::NEG_INFINITY]);
        if q[2] > e[2] {
            *e = q;
            if let Some(l) = levels.as_ref().and_then(|l| l.get(i)) {
                lit.insert(c, *l);
            }
        }
    }
    let mut found = from_tops(&tops, min_area, progress);
    let thick = undersides(read.iter().map(|p| place(*p)), &tops, &found.roofs);
    drop(read);
    for (r, t) in found.roofs.iter_mut().zip(thick) {
        r.thickness = t;
    }
    found.dropped = faint(&mut found, &lit);
    Ok(found)
}

/// How thick each roof of `roofs` is where `points` show its underside from inside: in each of its sloping cells (10° at
/// least: a flat roof's underside is a ceiling's, found as one) the nearest surface under its top, 80 to 1000 mm down
/// under the plane its neighbours' tops make through it ([`LINING_NEAREST`], [`LINING_DEEPEST`]: tiles and their battens lie
/// nearer), three points within 20 mm together at least,
/// its depth square to the slope the cell's neighbours' tops make; the median over the roof where a quarter of its sloping
/// cells show one ([`LINING_SEEN`]) and they agree (half of them within 30 mm of it), else none.
pub(crate) fn undersides(
    points: impl IntoIterator<Item = [f64; 3]>,
    tops: &HashMap<Cell, [f64; 3]>,
    roofs: &[RoofFound],
) -> Vec<Option<f64>> {
    // The sloping cells of each roof, and the slope's cosine there.
    let mut owner: HashMap<Cell, (usize, f64, f64, f64)> = HashMap::new();
    let mut sloping = vec![0usize; roofs.len()];
    for (i, r) in roofs.iter().enumerate() {
        for (c, _) in &r.cells {
            let c = (c[0], c[1]);
            let z = |d: (i64, i64)| tops.get(&(c.0 + d.0, c.1 + d.1)).map(|t| t[2]);
            let (Some(e), Some(w), Some(n), Some(s)) = (z((1, 0)), z((-1, 0)), z((0, 1)), z((0, -1))) else { continue };
            let (gx, gy) = ((e - w) / (2.0 * ROOF_CELL), (n - s) / (2.0 * ROOF_CELL));
            let cos = 1.0 / (1.0 + gx * gx + gy * gy).sqrt();
            if cos.is_finite() && cos <= LINING_LEVEL {
                owner.insert(c, (i, cos, gx, gy));
                sloping[i] += 1;
            }
        }
    }
    let mut depths: HashMap<Cell, Vec<f64>> = HashMap::new();
    for q in points {
        if !q.iter().all(|v| v.is_finite()) {
            continue;
        }
        let c = cell_of([q[0], q[1]]);
        let (Some((_, _, gx, gy)), Some(top)) = (owner.get(&c), tops.get(&c)) else { continue };
        // How far under the top's plane through the cell, there.
        let d = top[2] + gx * (q[0] - top[0]) + gy * (q[1] - top[1]) - q[2];
        if (LINING_NEAREST..=LINING_DEEPEST).contains(&d) {
            let v = depths.entry(c).or_default();
            if v.len() < 256 {
                v.push(d);
            }
        }
    }
    let mut each: Vec<Vec<f64>> = vec![Vec::new(); roofs.len()];
    for (c, mut d) in depths {
        let Some((i, cos, _, _)) = owner.get(&c) else { continue };
        d.sort_by(f64::total_cmp);
        let nearest = (0..d.len()).find_map(|a| {
            let b = d[a..].iter().take_while(|v| **v - d[a] <= 20.0).count();
            (b >= 3).then(|| d[a + b / 2])
        });
        if let Some(n) = nearest {
            each[*i].push(n * cos);
        }
    }
    each.into_iter()
        .zip(sloping)
        .map(|(mut t, n)| {
            if n == 0 || (t.len() as f64) < LINING_SEEN * n as f64 {
                return None;
            }
            let m = super::median(&mut t)?;
            let agree = t.iter().filter(|v| (**v - m).abs() <= 30.0).count();
            (agree * 2 >= t.len()).then_some(m)
        })
        .collect()
}

/// Each roof's brightness, its cells' tops' intensities in the middle; and those faint against the roofs' (under
/// [`super::FAINT`] of theirs, in the middle) taken out and given back: what a pane of glass mirrors, or glass, and no roof.
/// A scan without intensities (`lit` empty) leaves them all.
fn faint(found: &mut Roofs, lit: &HashMap<Cell, u8>) -> Vec<RoofFound> {
    if lit.is_empty() {
        return Vec::new();
    }
    let of = |r: &RoofFound| -> Vec<f64> { r.cells.iter().filter_map(|(c, _)| lit.get(&(c[0], c[1])).map(|l| f64::from(*l))).collect() };
    for r in &mut found.roofs {
        r.lit = super::median_of(&mut of(r));
    }
    let Some(bright) = super::median_of(&mut found.roofs.iter().flat_map(of).collect::<Vec<f64>>()) else { return Vec::new() };
    let (dim, kept): (Vec<RoofFound>, Vec<RoofFound>) =
        std::mem::take(&mut found.roofs).into_iter().partition(|r| r.lit.is_some_and(|l| l < bright * super::FAINT));
    found.roofs = kept;
    dim.into_iter()
        .map(|mut r| {
            r.reasons.push("its points are faint: what a pane of glass mirrors, or glass");
            r
        })
        .collect()
}

/// The roofs in the scan's top, `tops` the highest point of each cell.
pub(crate) fn from_tops(tops: &HashMap<Cell, [f64; 3]>, min_area: f64, progress: Option<&Progress>) -> Roofs {
    let mut heights: Vec<f64> = tops.values().map(|p| p[2]).collect();
    heights.sort_by(f64::total_cmp);
    // The ground: the lowest of the tops, past the lowest few (a pit, a stray point under it).
    let ground = heights.get(heights.len() / 50).copied().unwrap_or(0.0);
    if let Some(p) = progress {
        p.stage("Finding the roofs' planes", 0);
    }
    // Each high cell's plane through its neighbours' tops, those within a cell's rise of it.
    let mut keys: Vec<Cell> = tops.iter().filter(|(_, p)| p[2] >= ground + ABOVE).map(|(c, _)| *c).collect();
    keys.sort_unstable();
    let cells: HashMap<Cell, Top> = keys
        .par_iter()
        .map(|&c| {
            let Some(&at) = tops.get(&c) else { return (c, Top { at: [0.0; 3], normal: None }) };
            let near: Vec<[f64; 3]> = (-1..=1)
                .flat_map(|i| (-1..=1).map(move |j| (c.0 + i, c.1 + j)))
                .filter_map(|k| tops.get(&k).copied())
                .filter(|p| (p[2] - at[2]).abs() <= 3.0 * ROOF_CELL)
                .collect();
            let normal = (near.len() >= 6)
                .then(|| fit::fit_plane_of(&near))
                .flatten()
                .filter(|pl| pl.rms <= PLANAR && pl.normal[2] >= UP)
                .map(|pl| pl.normal);
            (c, Top { at, normal })
        })
        .collect();
    let patches = grow(&cells, min_area);
    let roofs = join(&patches);
    let mut found = Vec::new();
    let mut groups = 0;
    for members in roofs {
        // One footprint, where its planes make one; otherwise each plane a roof of its own, meeting where they meet.
        let whole = (members.len() > 1).then(|| describe(&members, &patches, &cells)).flatten();
        if let Some(w) = whole.filter(|w| w.fit <= MISFIT) {
            found.push(w);
            continue;
        }
        let kind = (members.len() > 1).then(|| kind_of(&members, &patches));
        let region = regions(&members, &patches, &cells);
        // One roof whose top folds where its planes meet; failing that, each plane on its own.
        if let Some(k) = kind
            && let Some(g) = describe_folded(&members, &region, &patches, k)
        {
            found.push(g);
            continue;
        }
        let before = found.len();
        for &i in &members {
            found.extend(describe_plane(i, &region, &patches, &cells));
        }
        if kind.is_some() && found.len() > before {
            for f in found.iter_mut().skip(before) {
                f.group = Some(groups);
                f.group_kind = kind;
            }
            groups += 1;
        }
    }
    terraces(&mut found);
    Roofs { roofs: found, dropped: Vec::new(), ground, cells: tops.len() }
}

/// A flat roof against a higher roof's side (its outline within [`BESIDE`] of the other's, its top [`BELOW`] under the other's
/// eaves) taken as maybe a terrace, a balcony or a canopy, for review to see first.
fn terraces(found: &mut [RoofFound]) {
    let near = |a: &RoofFound, b: &RoofFound| {
        let (na, nb) = (a.boundary.len(), b.boundary.len());
        a.boundary.iter().any(|p| (0..nb).any(|e| segment_distance(*p, b.boundary[e], b.boundary[(e + 1) % nb]) <= BESIDE))
            || b.boundary.iter().any(|p| (0..na).any(|e| segment_distance(*p, a.boundary[e], a.boundary[(e + 1) % na]) <= BESIDE))
    };
    let flagged: Vec<usize> = (0..found.len())
        .filter(|&i| {
            let a = &found[i];
            a.kind == "flat"
                && a.area <= TERRACE
                && found.iter().enumerate().any(|(j, b)| j != i && b.eave - a.eave >= BELOW && a.area * 2.0 <= b.area && near(a, b))
        })
        .collect();
    for i in flagged {
        if let Some(a) = found.get_mut(i) {
            a.reasons.push("flat against the side of a higher roof: a terrace, a balcony or a canopy, or a lower roof");
            a.confidence *= 0.6;
        }
    }
}

/// The planes among `cells`: grown from the flattest cells out to neighbours facing as they do and lying on them, refitted as
/// they grow; those of `min_area` m² at least.
fn grow(cells: &HashMap<Cell, Top>, min_area: f64) -> Vec<Patch> {
    let mut seeds: Vec<(Cell, f64)> = cells
        .iter()
        .filter_map(|(c, t)| {
            let n = t.normal?;
            // Flattest first: how far its neighbours stray is in its plane's fit, so take those facing most alike their
            // neighbours, through the neighbours' normals.
            let spread: f64 = (-1..=1)
                .flat_map(|i| (-1..=1).map(move |j| (c.0 + i, c.1 + j)))
                .filter_map(|k| cells.get(&k).and_then(|t| t.normal))
                .map(|m| angle_between(n, m))
                .sum();
            Some((*c, spread))
        })
        .collect();
    seeds.sort_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
    let mut taken: HashSet<Cell> = HashSet::new();
    let mut out = Vec::new();
    let least = ((min_area * 1e6) / (ROOF_CELL * ROOF_CELL)).max(4.0) as usize;
    for (seed, _) in seeds {
        if taken.contains(&seed) {
            continue;
        }
        let Some(t) = cells.get(&seed) else { continue };
        let Some(n) = t.normal else { continue };
        let mut plane = fit::Plane { at: t.at, normal: n, rms: 0.0 };
        let mut members = vec![seed];
        let mut mine: HashSet<Cell> = HashSet::from([seed]);
        let mut queue = VecDeque::from([seed]);
        let mut refit = 16;
        while let Some(c) = queue.pop_front() {
            for (i, j) in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
                let k = (c.0 + i, c.1 + j);
                if taken.contains(&k) || mine.contains(&k) {
                    continue;
                }
                let Some(u) = cells.get(&k) else { continue };
                let Some(m) = u.normal else { continue };
                if angle_between(m, plane.normal) > TURN || plane.distance(u.at).abs() > NEAR {
                    continue;
                }
                mine.insert(k);
                members.push(k);
                queue.push_back(k);
            }
            if members.len() >= refit {
                let points: Vec<[f64; 3]> = members.iter().filter_map(|k| cells.get(k).map(|t| t.at)).collect();
                if let Some(p) = fit::fit_plane_of(&points).filter(|p| p.normal[2] > 0.0) {
                    plane = p;
                }
                refit = members.len() * 2;
            }
        }
        // A strip (a gutter, a ridge's capping, an eave's edge) or a scatter: too few of its cells inside it, its cells all
        // round them its own. Its cells are taken, so they seed no other.
        let core = members.iter().filter(|c| (-THIN..=THIN).all(|i| (-THIN..=THIN).all(|j| mine.contains(&(c.0 + i, c.1 + j))))).count();
        if members.len() < least || core * 4 < least {
            if members.len() >= least {
                taken.extend(members.iter().copied());
            }
            continue;
        }
        let points: Vec<[f64; 3]> = members.iter().filter_map(|k| cells.get(k).map(|t| t.at)).collect();
        if let Some(p) = fit::fit_plane_of(&points).filter(|p| p.normal[2] >= UP) {
            plane = p;
        }
        taken.extend(members.iter().copied());
        members.sort_unstable();
        out.push(Patch { cells: members, plane });
    }
    out
}

/// The planes grouped into roofs: two meeting (cells within [`REACH`] of each other) at the same height along [`MEET`] cells at
/// least are one roof, but for a flat one at a sloping one's foot. Each roof's planes, by index.
fn join(patches: &[Patch]) -> Vec<Vec<usize>> {
    let owner: HashMap<Cell, usize> = patches.iter().enumerate().flat_map(|(i, p)| p.cells.iter().map(move |c| (*c, i))).collect();
    let mut meets: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for (i, p) in patches.iter().enumerate() {
        for c in &p.cells {
            let mut seen: HashSet<usize> = HashSet::new();
            for di in -REACH..=REACH {
                for dj in -REACH..=REACH {
                    let k = (c.0 + di, c.1 + dj);
                    let Some(&j) = owner.get(&k) else { continue };
                    if j <= i || seen.contains(&j) {
                        continue;
                    }
                    let Some(q) = patches.get(j) else { continue };
                    // Their heights halfway between the two cells, where a ridge or a valley between them runs.
                    let (a, b) = (middle(*c), middle(k));
                    let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
                    if (p.z(mid) - q.z(mid)).abs() <= STEP {
                        seen.insert(j);
                        *meets.entry((i, j)).or_default() += 1;
                    }
                }
            }
        }
    }
    let mut root: Vec<usize> = (0..patches.len()).collect();
    fn find(root: &mut [usize], i: usize) -> usize {
        let mut i = i;
        while let Some(&r) = root.get(i) {
            if r == i {
                break;
            }
            let up = root.get(r).copied().unwrap_or(r);
            if let Some(x) = root.get_mut(i) {
                *x = up;
            }
            i = up;
        }
        i
    }
    // A flat plane is one roof with a sloping one only at its top (a mansard's, the slope rising over where it lies): at a
    // slope's foot, at its eaves' height, it is a roof of its own, a terrace's or a lower wing's.
    let at_top = |f: &Patch, s: &Patch| {
        let n = f.cells.len().max(1) as f64;
        let m = f.cells.iter().fold([0.0, 0.0], |a, c| {
            let q = middle(*c);
            [a[0] + q[0] / n, a[1] + q[1] / n]
        });
        s.z(m) > f.z(m)
    };
    let together = |i: usize, j: usize| match (patches.get(i), patches.get(j)) {
        (Some(p), Some(q)) => match (p.slope() < FLAT, q.slope() < FLAT) {
            (true, false) => at_top(p, q),
            (false, true) => at_top(q, p),
            _ => true,
        },
        _ => false,
    };
    for ((i, j), n) in meets {
        if n >= MEET && together(i, j) {
            let (a, b) = (find(&mut root, i), find(&mut root, j));
            if a != b
                && let Some(x) = root.get_mut(a.max(b))
            {
                *x = a.min(b);
            }
        }
    }
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..patches.len() {
        let r = find(&mut root, i);
        groups.entry(r).or_default().push(i);
    }
    groups.into_values().collect()
}

/// What kind a roof of `members` is by its planes alone: flat, shed, gable (two sloping), hip (more, all sloping) or
/// complex (sloping and flat).
fn kind_of(members: &[usize], patches: &[Patch]) -> &'static str {
    let sloped = members.iter().filter_map(|&i| patches.get(i)).filter(|p| p.slope() >= FLAT).count();
    match (sloped, members.len()) {
        (0, _) => "flat",
        (1, 1) => "shed",
        (2, 2) => "gable",
        (s, n) if s == n => "hip",
        _ => "complex",
    }
}

/// Which plane of `members` each cell of their roof belongs to: its own cells, and the cells between them (along a ridge, a
/// hip or a valley, too bent for either) and round its edges filled in, each the plane within four cells whose height there
/// lies nearest its top, or the nearest plane where it has none.
fn regions(members: &[usize], patches: &[Patch], cells: &HashMap<Cell, Top>) -> HashMap<Cell, usize> {
    let mut owner: HashMap<Cell, usize> = HashMap::new();
    for &i in members {
        if let Some(p) = patches.get(i) {
            owner.extend(p.cells.iter().map(|c| (*c, i)));
        }
    }
    let mut area: HashSet<Cell> = owner.keys().copied().collect();
    close(&mut area, 2);
    let mut gaps: Vec<Cell> = area.into_iter().filter(|c| !owner.contains_key(c)).collect();
    gaps.sort_unstable();
    let mut filled = Vec::new();
    for g in gaps {
        let top = cells.get(&g).map(|t| t.at[2]);
        let mut best: Option<(f64, usize)> = None;
        for r in 1..=4_i64 {
            for i in -r..=r {
                for j in -r..=r {
                    if i.abs() != r && j.abs() != r {
                        continue;
                    }
                    let Some(&k) = owner.get(&(g.0 + i, g.1 + j)) else { continue };
                    let Some(p) = patches.get(k) else { continue };
                    let score = top.map_or(r as f64, |z| (p.z(middle(g)) - z).abs());
                    if best.is_none_or(|b| score < b.0 || (score == b.0 && k < b.1)) {
                        best = Some((score, k));
                    }
                }
            }
            if top.is_none() && best.is_some() {
                break;
            }
        }
        if let Some((_, k)) = best {
            filled.push((g, k));
        }
    }
    owner.extend(filled);
    owner
}

/// Where planes `p` and `q` meet, in plan: a point on the line and its direction; none where they run alike.
fn meeting(p: &Patch, q: &Patch) -> Option<([f64; 2], [f64; 2])> {
    let coefficients = |x: &Patch| {
        let [nx, ny, nz] = x.plane.normal;
        if nz.abs() < 1e-6 {
            return None;
        }
        let (gx, gy) = (-nx / nz, -ny / nz);
        Some((gx, gy, x.plane.at[2] - gx * x.plane.at[0] - gy * x.plane.at[1]))
    };
    let (a, b) = (coefficients(p)?, coefficients(q)?);
    let (ga, gb, c) = (a.0 - b.0, a.1 - b.1, a.2 - b.2);
    let l2 = ga * ga + gb * gb;
    if l2 < 1e-6 {
        return None;
    }
    let l = l2.sqrt();
    Some(([-c * ga / l2, -c * gb / l2], [-gb / l, ga / l]))
}

/// A roof of `members` as one, built flat and its top raised to its planes: its outline round all its cells (`region`),
/// each corner at the height of the plane nearest it, and folding along the lines its planes meet along where they lie
/// side by side (its ridges, hips and valleys), their ends where three planes meet one point, at a corner of its outline
/// when near one. Its kind `kind`. None where its outline can't be read.
fn describe_folded(members: &[usize], region: &HashMap<Cell, usize>, patches: &[Patch], kind: &'static str) -> Option<RoofFound> {
    use crate::geom::{self, P2};
    let parts: Vec<&Patch> = members.iter().filter_map(|&i| patches.get(i)).collect();
    let area: HashSet<Cell> = region.keys().copied().collect();
    let ring = outer_loop(&area)?;
    let outline = simplify(&ring, SIMPLIFY);
    let dirs = directions(&parts, &outline);
    let boundary = [1.0, 2.0, 4.0]
        .into_iter()
        .map(|k| snapped(&simplify(&ring, SIMPLIFY * k), &dirs))
        .chain([2.0, 1.0].into_iter().map(|k| simplify(&ring, SIMPLIFY * k)))
        .find(|b| simple(b))?;
    // The plane nearest a point: its cell's, or the nearest cell's within three.
    let plane_at = |q: [f64; 2]| -> Option<&Patch> {
        let c = cell_of(q);
        (0..=3_i64)
            .find_map(|r| {
                let mut best: Option<(f64, usize)> = None;
                for i in -r..=r {
                    for j in -r..=r {
                        if let Some(&k) = region.get(&(c.0 + i, c.1 + j)) {
                            let m = middle((c.0 + i, c.1 + j));
                            let d = (m[0] - q[0]).hypot(m[1] - q[1]);
                            if best.is_none_or(|b| d < b.0) {
                                best = Some((d, k));
                            }
                        }
                    }
                }
                best.map(|b| b.1)
            })
            .and_then(|k| patches.get(k))
    };
    let heights: Vec<f64> = boundary.iter().map(|c| plane_at(*c).map(|p| p.z(*c))).collect::<Option<_>>()?;
    // Where each two planes lie side by side, the line they meet along over that stretch.
    let mut sides: BTreeMap<(usize, usize), Vec<[f64; 2]>> = BTreeMap::new();
    let mut keys: Vec<&Cell> = region.keys().collect();
    keys.sort_unstable();
    for c in keys {
        let Some(&p) = region.get(c) else { continue };
        for k in [(c.0 + 1, c.1), (c.0, c.1 + 1)] {
            if let Some(&q) = region.get(&k).filter(|q| **q != p) {
                let (a, b) = (middle(*c), middle(k));
                sides.entry((p.min(q), p.max(q))).or_default().push([(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0]);
            }
        }
    }
    let mut lines: Vec<([f64; 2], [f64; 2], usize, usize)> = Vec::new();
    for ((i, j), at) in &sides {
        let (Some(p), Some(q)) = (patches.get(*i), patches.get(*j)) else { continue };
        if at.len() < 2 * MEET {
            continue;
        }
        let Some((o, d)) = meeting(p, q) else { continue };
        // Where they lie apart from the line (a step, not a fold), it isn't one.
        let mut off: Vec<f64> = at.iter().map(|m| ((m[0] - o[0]) * d[1] - (m[1] - o[1]) * d[0]).abs()).collect();
        if super::median(&mut off).is_none_or(|m| m > FOLD_OFF) {
            continue;
        }
        let t: Vec<f64> = at.iter().map(|m| (m[0] - o[0]) * d[0] + (m[1] - o[1]) * d[1]).collect();
        let (lo, hi) = (t.iter().copied().fold(f64::INFINITY, f64::min), t.iter().copied().fold(f64::NEG_INFINITY, f64::max));
        let (lo, hi) = (lo - ROOF_CELL, hi + ROOF_CELL);
        if hi - lo < SHORTEST {
            continue;
        }
        lines.push(([o[0] + d[0] * lo, o[1] + d[1] * lo], [o[0] + d[0] * hi, o[1] + d[1] * hi], *i, *j));
    }
    // Ends near each other one point, where their lines cross if they do; ends near a corner of the outline that corner.
    let mut ends: Vec<[f64; 2]> = lines.iter().flat_map(|l| [l.0, l.1]).collect();
    let n_ends = ends.len();
    // Whether an end meets another's, or a corner: one that doesn't runs on to the outline if near it.
    let mut joined = vec![false; n_ends];
    let mut cluster: Vec<usize> = (0..n_ends).collect();
    for a in 0..n_ends {
        for b in 0..a {
            if (ends[a][0] - ends[b][0]).hypot(ends[a][1] - ends[b][1]) <= JUNCTION {
                let (ra, rb) = (cluster[a], cluster[b]);
                for c in cluster.iter_mut() {
                    if *c == ra {
                        *c = rb;
                    }
                }
            }
        }
    }
    for r in 0..n_ends {
        let group: Vec<usize> = (0..n_ends).filter(|k| cluster[*k] == r).collect();
        if group.len() < 2 {
            continue;
        }
        let mean = group.iter().fold([0.0, 0.0], |m, k| [m[0] + ends[*k][0] / group.len() as f64, m[1] + ends[*k][1] / group.len() as f64]);
        // Their lines' crossings near it, averaged: where the planes meet in a point.
        let mut crossings = Vec::new();
        for (x, &a) in group.iter().enumerate() {
            for &b in group.iter().skip(x + 1) {
                let (la, lb) = (&lines[a / 2], &lines[b / 2]);
                if let Some(c) =
                    geom::line_intersection(P2(la.0[0], la.0[1]), P2(la.1[0], la.1[1]), P2(lb.0[0], lb.0[1]), P2(lb.1[0], lb.1[1]))
                    && (c.0 - mean[0]).hypot(c.1 - mean[1]) <= JUNCTION
                {
                    crossings.push([c.0, c.1]);
                }
            }
        }
        let point = if crossings.is_empty() {
            mean
        } else {
            crossings.iter().fold([0.0, 0.0], |m, c| [m[0] + c[0] / crossings.len() as f64, m[1] + c[1] / crossings.len() as f64])
        };
        for k in group {
            ends[k] = point;
            joined[k] = true;
        }
    }
    // A corner near an end takes it where its height agrees with the fold's there: a hip ends in the corner it rises from,
    // not in one beside it a step lower.
    for (k, (e, j)) in ends.iter_mut().zip(joined.iter_mut()).enumerate() {
        let Some(l) = lines.get(k / 2) else { continue };
        let (Some(p), Some(q)) = (patches.get(l.2), patches.get(l.3)) else { continue };
        let near = boundary
            .iter()
            .zip(&heights)
            .find(|(c, h)| (c[0] - e[0]).hypot(c[1] - e[1]) <= JUNCTION && ((p.z(**c) + q.z(**c)) / 2.0 - **h).abs() <= CORNER_AGREES);
        if let Some((c, _)) = near {
            *e = *c;
            *j = true;
        }
    }
    // Each line kept to the outline: cut where it crosses it, its pieces inside kept.
    let ring_p: Vec<P2> = boundary.iter().map(|c| P2(c[0], c[1])).collect();
    let mut folds = Vec::new();
    for (k, l) in lines.iter().enumerate() {
        let (Some(&a), Some(&b)) = (ends.get(2 * k), ends.get(2 * k + 1)) else { continue };
        let (Some(p), Some(q)) = (patches.get(l.2), patches.get(l.3)) else { continue };
        // A free end run on as far as the outline, within [`EXTEND`].
        let len = (b[0] - a[0]).hypot(b[1] - a[1]).max(1.0);
        let u = [(b[0] - a[0]) / len, (b[1] - a[1]) / len];
        let run_on = |e: [f64; 2], dir: [f64; 2]| -> [f64; 2] {
            let far = P2(e[0] + dir[0] * EXTEND, e[1] + dir[1] * EXTEND);
            geom::ring_edges(&ring_p)
                .filter_map(|(c, d)| geom::crossing(P2(e[0], e[1]), far, c, d))
                .fold(None, |m: Option<f64>, t| Some(m.map_or(t, |m| m.min(t))))
                .map_or(e, |t| [e[0] + dir[0] * EXTEND * t, e[1] + dir[1] * EXTEND * t])
        };
        let a = if joined.get(2 * k) == Some(&true) { a } else { run_on(a, [-u[0], -u[1]]) };
        let b = if joined.get(2 * k + 1) == Some(&true) { b } else { run_on(b, u) };
        let (pa, pb) = (P2(a[0], a[1]), P2(b[0], b[1]));
        let mut cuts: Vec<f64> = geom::ring_edges(&ring_p).filter_map(|(c, d)| geom::crossing(pa, pb, c, d)).collect();
        cuts.extend([0.0, 1.0]);
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|x, y| (*x - *y).abs() < 1e-9);
        let at = |t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        for w in cuts.windows(2) {
            let (s0, s1) = (at(w[0]), at(w[1]));
            let mid = at((w[0] + w[1]) / 2.0);
            if !geom::contains(&ring_p, P2(mid[0], mid[1])) || (s1[0] - s0[0]).hypot(s1[1] - s0[1]) < SHORTEST {
                continue;
            }
            let z = |e: [f64; 2]| (p.z(e) + q.z(e)) / 2.0;
            folds.push([[s0[0], s0[1], z(s0)], [s1[0], s1[1], z(s1)]]);
        }
    }
    // An end at a corner of the outline at the corner's height, so the two agree.
    for f in &mut folds {
        for e in f.iter_mut() {
            if let Some(k) = boundary.iter().position(|c| c[0] == e[0] && c[1] == e[1])
                && let Some(h) = heights.get(k)
            {
                e[2] = *h;
            }
        }
    }
    let sloped = parts.iter().filter(|p| p.slope() >= FLAT).count();
    let cells_n: usize = parts.iter().map(|p| p.cells.len()).sum();
    let rms = (parts.iter().map(|p| p.plane.rms.powi(2) * p.cells.len() as f64).sum::<f64>() / cells_n.max(1) as f64).sqrt();
    let eave = heights.iter().copied().fold(f64::INFINITY, f64::min);
    let mut sloped_slopes: Vec<f64> = parts.iter().filter(|p| p.slope() >= FLAT).map(|p| p.slope()).collect();
    let slope = super::median(&mut sloped_slopes).unwrap_or(0.0);
    let n = boundary.len();
    Some(RoofFound {
        area: area.len() as f64 * ROOF_CELL * ROOF_CELL / 1e6,
        boundary,
        eave,
        slopes: vec![slope; n],
        gables: Vec::new(),
        kind,
        planes: parts.len(),
        sloped,
        rms,
        fit: rms,
        confidence: 1.0,
        reasons: Vec::new(),
        group: None,
        group_kind: None,
        heights,
        folds,
        cells: parts.iter().enumerate().flat_map(|(i, p)| p.cells.iter().map(move |c| ([c.0, c.1], i))).collect(),
        lit: None,
        thickness: None,
        pitched: false,
    })
}

/// The plane `i` alone as a roof by footprint: its cells of `region` outlined, each edge where another plane of its roof lies
/// beyond it laid on the line where they meet, its lowest edge along its level line its eave, at its height there, the others
/// gables, so the face the `roof` command makes is the plane. Flat, its outline at its height.
fn describe_plane(i: usize, region: &HashMap<Cell, usize>, patches: &[Patch], cells: &HashMap<Cell, Top>) -> Option<RoofFound> {
    let p = patches.get(i)?;
    let mine: HashSet<Cell> = region.iter().filter(|(_, k)| **k == i).map(|(c, _)| *c).collect();
    // A roof's plane is nearly always convex (a rectangle, a trapezoid, a triangle): its cells' hull, where that covers
    // little more than they do, so what bit into its edges (a tree, a chimney, a gutter) doesn't; else its cells' outline.
    let hull = {
        use crate::geom::{self, P2};
        let corners: Vec<P2> = mine
            .iter()
            .flat_map(|c| [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(a, b)| P2((c.0 + a) as f64 * ROOF_CELL, (c.1 + b) as f64 * ROOF_CELL)))
            .collect();
        let h: Vec<[f64; 2]> = geom::hull(corners).into_iter().map(|q| [q.0, q.1]).collect();
        let covered = mine.len() as f64 * ROOF_CELL * ROOF_CELL;
        (h.len() >= 3 && signed_area(&h) <= covered * HULL).then_some(h)
    };
    let ring = match hull {
        Some(h) => h,
        None => outer_loop(&mine)?,
    };
    let outline = simplify(&ring, SIMPLIFY);
    // Its own directions, and those of the lines it meets its neighbours along.
    let mut dirs = directions(&[p], &outline);
    let mut neighbours: Vec<usize> = mine
        .iter()
        .flat_map(|c| [(1, 0), (-1, 0), (0, 1), (0, -1)].map(|(a, b)| (c.0 + a, c.1 + b)))
        .filter_map(|k| region.get(&k).copied())
        .filter(|k| *k != i)
        .collect();
    neighbours.sort_unstable();
    neighbours.dedup();
    for &k in &neighbours {
        if let Some((_, d)) = patches.get(k).and_then(|q| meeting(p, q)) {
            let a = d[1].atan2(d[0]).to_degrees().rem_euclid(90.0);
            if dirs.iter().all(|b| turn90(a, *b) > SNAP) {
                dirs.push(a);
            }
        }
    }
    let snapped_ring = [1.0, 2.0, 4.0, 8.0]
        .into_iter()
        .map(|k| despiked(snapped(&simplify(&ring, SIMPLIFY * k), &dirs)))
        .filter(|b| b.len() <= MOST_EDGES)
        .chain([4.0, 2.0, 1.0].into_iter().map(|k| simplify(&ring, SIMPLIFY * k)))
        .find(|b| simple(b))?;
    let flat = p.slope() < FLAT;
    let tops: Vec<&Top> = p.cells.iter().filter_map(|c| cells.get(c)).collect();
    // Laid where its neighbours meet it; where that crosses itself, as outlined, its eave where it falls out most squarely.
    let (boundary, eave_edge) = if flat {
        (snapped_ring, None)
    } else {
        laid(&snapped_ring, i, region, patches).unwrap_or_else(|| {
            let eave = falls_across(&snapped_ring, p);
            (snapped_ring, eave)
        })
    };
    let n = boundary.len();
    let mid = |e: usize| {
        let (a, b) = (boundary[e], boundary[(e + 1) % n]);
        [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0]
    };
    let (eave, slopes, gables) = match eave_edge {
        Some((e, slope)) => {
            let mut slopes = vec![0.0; n];
            slopes[e] = slope;
            (p.z(mid(e)), slopes, (0..n).filter(|k| *k != e).collect())
        }
        None => {
            let c = boundary.iter().fold([0.0, 0.0], |a, q| [a[0] + q[0] / n as f64, a[1] + q[1] / n as f64]);
            (p.z(c), Vec::new(), Vec::new())
        }
    };
    // A sliver (what was left between its neighbours' lines, a strip along a ridge): none.
    let perimeter: f64 = (0..n).map(|e| (boundary[(e + 1) % n][0] - boundary[e][0]).hypot(boundary[(e + 1) % n][1] - boundary[e][1])).sum();
    if 2.0 * signed_area(&boundary) / perimeter.max(1.0) < SLIVER {
        return None;
    }
    // Built by its corners' heights, it is its plane wherever its outline runs; a footprint roof sloping on its eave alone, rising
    // from it, where that is its plane at every corner.
    let boundary_heights: Vec<f64> = boundary.iter().map(|q| p.z(*q)).collect();
    let pitched = eave_edge.is_some_and(|(e, slope)| {
        let (a, b) = (boundary[e], boundary[(e + 1) % n]);
        let l = (b[0] - a[0]).hypot(b[1] - a[1]);
        let rise = slope.to_radians().tan();
        l > 0.0
            && boundary.iter().zip(&boundary_heights).all(|(q, z)| {
                let off = ((b[0] - a[0]) * (q[1] - a[1]) - (b[1] - a[1]) * (q[0] - a[0])).abs() / l;
                (eave + off * rise - z).abs() <= PITCHED
            })
    });
    let fit = if flat { misfit(&boundary, &slopes, eave, &tops) } else { p.plane.rms };
    let mut reasons = Vec::new();
    let mut confidence = 1.0;
    if fit > MISFIT {
        reasons.push("its top strays from the roof its outline and slopes make: more than one roof, or a shape they don't make");
        confidence *= 0.6;
    }
    Some(RoofFound {
        area: mine.len() as f64 * ROOF_CELL * ROOF_CELL / 1e6,
        boundary,
        eave,
        slopes,
        gables,
        kind: if flat { "flat" } else { "shed" },
        planes: 1,
        sloped: usize::from(!flat),
        rms: p.plane.rms,
        fit,
        confidence,
        reasons,
        group: None,
        group_kind: None,
        heights: if flat { Vec::new() } else { boundary_heights },
        folds: Vec::new(),
        cells: p.cells.iter().map(|c| ([c.0, c.1], 0)).collect(),
        lit: None,
        thickness: None,
        pitched,
    })
}

/// A sloping plane's outline `ring` laid: each edge with another plane of `region` beyond most of it, running within
/// [`ALONG`] of the line they meet along and lying within [`TO_MEETING`] mm of it, moved onto that line; its lowest edge along its
/// level line (within [`ALONG`], its plane falling out across it) turned onto it, its eave; edges left on one line one edge.
/// The outline and its eave's edge with its slope (the plane's, or what it falls across an edge at a slant where none runs
/// along its level line); none where it stops being a simple outline.
fn laid(ring: &[[f64; 2]], i: usize, region: &HashMap<Cell, usize>, patches: &[Patch]) -> Option<(Vec<[f64; 2]>, Eave)> {
    let p = patches.get(i)?;
    let down = p.down()?;
    let slope = p.slope();
    let level = [-down[1], down[0]];
    let cos = ALONG.to_radians().cos();
    let n = ring.len();
    // Each edge's line (a point, a direction), and whether it may be the eave, its height there.
    let mut lines: Vec<([f64; 2], [f64; 2], Option<f64>)> = Vec::with_capacity(n);
    for e in 0..n {
        let (a, b) = (ring[e], ring[(e + 1) % n]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l = dx.hypot(dy);
        if l <= 0.0 {
            continue;
        }
        let d = [dx / l, dy / l];
        let out = [d[1], -d[0]];
        let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
        // The plane beyond it.
        let mut count: BTreeMap<usize, usize> = BTreeMap::new();
        for k in 1..8 {
            let t = k as f64 / 8.0;
            for depth in [1.5, 3.0] {
                let q = [a[0] + dx * t + out[0] * depth * ROOF_CELL, a[1] + dy * t + out[1] * depth * ROOF_CELL];
                if let Some(&j) = region.get(&cell_of(q)).filter(|j| **j != i) {
                    *count.entry(j).or_default() += 1;
                    break;
                }
            }
        }
        let beyond = count.iter().filter(|(_, c)| **c >= 4).max_by_key(|(j, c)| (**c, usize::MAX - **j)).map(|(j, _)| *j);
        let meet = beyond.and_then(|j| patches.get(j)).and_then(|q| meeting(p, q)).filter(|(at, m)| {
            let off = ((mid[0] - at[0]) * m[1] - (mid[1] - at[1]) * m[0]).abs();
            (d[0] * m[0] + d[1] * m[1]).abs() >= cos && off <= TO_MEETING
        });
        if let Some((at, m)) = meet {
            let m = if d[0] * m[0] + d[1] * m[1] >= 0.0 { m } else { [-m[0], -m[1]] };
            lines.push((at, m, None));
        } else if beyond.is_none() && (d[0] * level[0] + d[1] * level[1]).abs() >= cos && out[0] * down[0] + out[1] * down[1] > 0.0 {
            let along = if d[0] * level[0] + d[1] * level[1] >= 0.0 { level } else { [-level[0], -level[1]] };
            lines.push((mid, along, Some(p.z(mid))));
        } else {
            lines.push((mid, d, None));
        }
    }
    // Edges on one line, one; an eave's mark kept.
    let mut merged: Vec<([f64; 2], [f64; 2], Option<f64>)> = Vec::new();
    for l in lines {
        if let Some(last) = merged.last_mut()
            && same_line(&(last.0, last.1, None), &(l.0, l.1, None))
        {
            last.2 = last.2.or(l.2);
            continue;
        }
        merged.push(l);
    }
    while merged.len() > 3 && merged.first().zip(merged.last()).is_some_and(|(a, b)| same_line(&(a.0, a.1, None), &(b.0, b.1, None))) {
        if let Some(l) = merged.pop()
            && let Some(f) = merged.first_mut()
        {
            f.2 = f.2.or(l.2);
        }
    }
    let m = merged.len();
    if m < 3 {
        return None;
    }
    let mut out = Vec::with_capacity(m);
    for k in 0..m {
        let (a, u, _) = merged[(k + m - 1) % m];
        let (b, v, _) = merged[k];
        let det = u[0] * v[1] - u[1] * v[0];
        if det.abs() < 1e-6 {
            return None;
        }
        let t = ((b[0] - a[0]) * v[1] - (b[1] - a[1]) * v[0]) / det;
        out.push([a[0] + u[0] * t, a[1] + u[1] * t]);
    }
    if !simple(&out) {
        return None;
    }
    // The eave: the lowest edge along its level line; else the edge it falls out across most squarely, at the slope it
    // falls across it.
    let eave =
        merged.iter().enumerate().filter_map(|(k, l)| l.2.map(|z| (k, z))).min_by(|a, b| a.1.total_cmp(&b.1)).map(|(k, _)| (k, slope));
    let eave = eave.or_else(|| falls_across(&out, p));
    Some((out, eave))
}

/// The edge of `ring` plane `p` falls out across most squarely, and the slope it falls across it at; none where it falls out
/// across none.
fn falls_across(ring: &[[f64; 2]], p: &Patch) -> Option<(usize, f64)> {
    let down = p.down()?;
    let m = ring.len();
    (0..m)
        .map(|k| {
            let (a, b) = (ring[k], ring[(k + 1) % m]);
            let l = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-9);
            let across = ((b[1] - a[1]) * down[0] - (b[0] - a[0]) * down[1]) / l;
            (k, across * l.min(1000.0))
        })
        .filter(|(_, across)| *across > 0.0)
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(k, _)| {
            let (a, b) = (ring[k], ring[(k + 1) % m]);
            let l = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-9);
            let across = ((b[1] - a[1]) * down[0] - (b[0] - a[0]) * down[1]) / l;
            (k, (p.slope().to_radians().tan() * across).atan().to_degrees())
        })
}

/// A roof of `members` described as the `roof` command builds one; none where its outline can't be read.
fn describe(members: &[usize], patches: &[Patch], cells: &HashMap<Cell, Top>) -> Option<RoofFound> {
    let parts: Vec<&Patch> = members.iter().filter_map(|&i| patches.get(i)).collect();
    let mut area: HashSet<Cell> = parts.iter().flat_map(|p| p.cells.iter().copied()).collect();
    // The cells between its planes (a ridge's, a hip's, a valley's, too bent for a plane's) and along its edges filled in.
    close(&mut area, 2);
    let ring = outer_loop(&area)?;
    // Laid along the roof's directions, simplified more where that crosses itself; failing that, its cells' edges simplified;
    // none simple, none.
    let outline = simplify(&ring, SIMPLIFY);
    let directions = directions(&parts, &outline);
    let boundary = [1.0, 2.0, 4.0]
        .into_iter()
        .map(|k| despiked(snapped(&simplify(&ring, SIMPLIFY * k), &directions)))
        .find(|b| simple(b))
        .or_else(|| simple(&outline).then(|| outline.clone()))?;
    let owner: HashMap<Cell, usize> = parts.iter().enumerate().flat_map(|(i, p)| p.cells.iter().map(move |c| (*c, i))).collect();
    let n = boundary.len();
    let mut slopes = vec![0.0; n];
    let mut gables = Vec::new();
    let mut eaves: Vec<(f64, f64)> = Vec::new();
    let mut unknown = false;
    // The plane each eave drops from.
    let mut eave_of: Vec<Option<usize>> = vec![None; n];
    // The plane just inside each edge.
    let mut inside_of: Vec<Option<usize>> = vec![None; n];
    for e in 0..n {
        let (a, b) = (boundary[e], boundary[(e + 1) % n]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l = dx.hypot(dy);
        if l <= 0.0 {
            gables.push(e);
            continue;
        }
        let out = [dy / l, -dx / l];
        // The plane its cells just inside belong to, most of them along its middle.
        let mut count: BTreeMap<usize, usize> = BTreeMap::new();
        for k in 1..8 {
            let t = k as f64 / 8.0;
            for depth in [1.5, 3.0, 5.0] {
                let p = [a[0] + dx * t - out[0] * depth * ROOF_CELL, a[1] + dy * t - out[1] * depth * ROOF_CELL];
                if let Some(&i) = owner.get(&cell_of(p)) {
                    *count.entry(i).or_default() += 1;
                    break;
                }
            }
        }
        let Some(part) = count.iter().max_by_key(|(i, n)| (**n, usize::MAX - **i)).and_then(|(i, _)| parts.get(*i)) else {
            unknown = true;
            gables.push(e);
            continue;
        };
        inside_of[e] = count.iter().max_by_key(|(i, n)| (**n, usize::MAX - **i)).map(|(i, _)| *i);
        let slope = part.slope();
        let across = part.down().map_or(0.0, |d| d[0] * out[0] + d[1] * out[1]);
        let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
        if slope < FLAT {
            eaves.push((part.z(mid), l));
        } else if across > EAVE {
            // Its slope square to the edge: the plane's, less where it falls across the edge at a slant.
            slopes[e] = (slope.to_radians().tan() * across).atan().to_degrees();
            eaves.push((part.z(mid), l));
            eave_of[e] = count.iter().max_by_key(|(i, n)| (**n, usize::MAX - **i)).map(|(i, _)| *i);
        } else {
            gables.push(e);
        }
    }
    let sloped: Vec<&&Patch> = parts.iter().filter(|p| p.slope() >= FLAT).collect();
    let flat = sloped.is_empty();
    if flat {
        slopes.iter_mut().for_each(|s| *s = 0.0);
        gables.clear();
    }
    // The eaves' height: the edges', by their length; a flat roof's, its planes' middle.
    let eave = if eaves.is_empty() {
        let mut z: Vec<f64> = parts.iter().map(|p| p.plane.at[2]).collect();
        super::median(&mut z)?
    } else {
        weighted_median(&mut eaves)?
    };
    let spread = eaves.iter().map(|e| e.0).fold(f64::NEG_INFINITY, f64::max) - eaves.iter().map(|e| e.0).fold(f64::INFINITY, f64::min);
    let kind = if flat {
        "flat"
    } else if sloped.len() == 1 {
        "shed"
    } else if sloped.len() == 2 && !gables.is_empty() {
        "gable"
    } else if gables.is_empty() && sloped.len() >= 3 {
        "hip"
    } else {
        "complex"
    };
    let cells_in: Vec<&Top> = parts.iter().flat_map(|p| p.cells.iter().filter_map(|c| cells.get(c))).collect();
    let rms = {
        let s: f64 = parts.iter().map(|p| p.plane.rms.powi(2) * p.cells.len() as f64).sum();
        (s / cells_in.len().max(1) as f64).sqrt()
    };
    let mut fit = misfit(&boundary, &slopes, eave, &cells_in);
    // Each eave laid on its plane's level line at the eaves' height, so the faces the roof's outline and slopes make are its
    // planes: kept where its top strays less from that.
    let mut boundary = boundary;
    if !flat && let Some((ring, of)) = on_contours(&boundary, &inside_of, &parts, eave) {
        let s: Vec<f64> = of.iter().map(|o| o.and_then(|i| parts.get(i)).map_or(0.0, |p| p.slope())).collect();
        let f = misfit(&ring, &s, eave, &cells_in);
        if f < fit {
            gables = (0..ring.len()).filter(|e| s.get(*e).is_some_and(|v| *v <= 0.0)).collect();
            (boundary, slopes, fit) = (ring, s, f);
        }
    }
    let mut reasons = Vec::new();
    let mut confidence: f64 = 1.0;
    if spread > if flat { FALLS } else { UNEVEN } {
        reasons.push("its eaves stand at different heights: built level, at their middle");
        confidence *= 0.6;
    }
    if fit > MISFIT {
        reasons.push("its top strays from the roof its outline and slopes make: more than one roof, or a shape they don't make");
        confidence *= 0.6;
    }
    if unknown {
        reasons.push("an edge with no plane by it: taken for a gable");
        confidence *= 0.8;
    }
    if kind == "complex" {
        confidence *= 0.8;
    }
    Some(RoofFound {
        boundary,
        eave,
        slopes: if flat { Vec::new() } else { slopes },
        gables,
        kind,
        planes: parts.len(),
        sloped: sloped.len(),
        area: area.len() as f64 * ROOF_CELL * ROOF_CELL / 1e6,
        rms,
        fit,
        confidence,
        reasons,
        group: None,
        group_kind: None,
        heights: Vec::new(),
        folds: Vec::new(),
        cells: parts.iter().enumerate().flat_map(|(i, p)| p.cells.iter().map(move |c| ([c.0, c.1], i))).collect(),
        lit: None,
        thickness: None,
        pitched: false,
    })
}

/// `boundary` with each edge along the level line of the plane inside it (`inside_of`, within [`ALONG`]) moved onto where that
/// plane crosses `eave`, if within [`SHIFT`] mm of its middle; one running down the plane kept as a gable; a short one
/// slanting across it, or running down it between two laid on its level line, left out (the steps of a ragged eave); and
/// edges left on one line one edge. The new outline and each edge's plane (an eave's) or none; none unless it stays simple.
fn on_contours(boundary: &[[f64; 2]], inside_of: &[Option<usize>], parts: &[&Patch], eave: f64) -> Option<Laid> {
    let n = boundary.len();
    let cos = ALONG.to_radians().cos();
    // Each edge as a line: a point on it, its direction, its plane if an eave, its length, and whether it may be left out.
    let mut lines: Vec<Step> = Vec::with_capacity(n);
    for e in 0..n {
        let (a, b) = (boundary[e], boundary[(e + 1) % n]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l = dx.hypot(dy);
        if l <= 0.0 {
            continue;
        }
        let d = [dx / l, dy / l];
        let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
        let inside = inside_of.get(e).copied().flatten();
        let Some((i, p, down)) =
            inside.and_then(|i| parts.get(i).and_then(|p| Some((i, p, p.down()?)))).filter(|(_, p, _)| p.slope() >= FLAT)
        else {
            lines.push((mid, d, None, l, None));
            continue;
        };
        let tan = p.slope().to_radians().tan();
        let level = (d[0] * -down[1] + d[1] * down[0]).abs();
        if level >= cos {
            let along = if d[0] * -down[1] + d[1] * down[0] >= 0.0 { [-down[1], down[0]] } else { [down[1], -down[0]] };
            let shift = (p.z(mid) - eave) / tan;
            if shift.abs() <= SHIFT {
                lines.push(([mid[0] + down[0] * shift, mid[1] + down[1] * shift], along, Some(i), l, None));
                continue;
            }
        } else if level < (90.0 - ALONG).to_radians().cos() {
            // Down the plane: a gable, unless a short step between two of its eave's pieces.
            lines.push((mid, d, None, l, (l < STEP_OUT).then_some(i)));
            continue;
        } else if l < STEP_OUT {
            continue;
        }
        lines.push((mid, d, None, l, None));
    }
    // A short step down the plane between two pieces of its eave left out.
    let mut k = 0;
    while lines.len() > 3 && k < lines.len() {
        let m = lines.len();
        let (prev, next) = (lines[(k + m - 1) % m].2, lines[(k + 1) % m].2);
        if lines[k].4.is_some() && prev.is_some() && prev == next && prev == lines[k].4 {
            lines.remove(k);
        } else {
            k += 1;
        }
    }
    let lines: Vec<([f64; 2], [f64; 2], Option<usize>)> = lines.into_iter().map(|l| (l.0, l.1, l.2)).collect();
    // Neighbours on one line, one edge.
    let mut merged: Vec<([f64; 2], [f64; 2], Option<usize>)> = Vec::new();
    for l in lines {
        if let Some(last) = merged.last()
            && same_line(last, &l)
        {
            continue;
        }
        merged.push(l);
    }
    while merged.len() > 3 && merged.first().zip(merged.last()).is_some_and(|(a, b)| same_line(a, b)) {
        merged.pop();
    }
    let m = merged.len();
    if m < 3 {
        return None;
    }
    let mut ring = Vec::with_capacity(m);
    for i in 0..m {
        let (p, u, _) = merged[(i + m - 1) % m];
        let (q, v, _) = merged[i];
        let det = u[0] * v[1] - u[1] * v[0];
        if det.abs() < 1e-6 {
            return None;
        }
        let t = ((q[0] - p[0]) * v[1] - (q[1] - p[1]) * v[0]) / det;
        ring.push([p[0] + u[0] * t, p[1] + u[1] * t]);
    }
    // Corner i starts edge i, which lies on line i.
    simple(&ring).then(|| (ring, merged.iter().map(|l| l.2).collect()))
}

/// Whether two lines are one: alike in direction and through each other's point, within 1° and 20 mm.
fn same_line(a: &([f64; 2], [f64; 2], Option<usize>), b: &([f64; 2], [f64; 2], Option<usize>)) -> bool {
    let cross = a.1[0] * b.1[1] - a.1[1] * b.1[0];
    let off = (b.0[0] - a.0[0]) * a.1[1] - (b.0[1] - a.0[1]) * a.1[0];
    cross.abs() < 1_f64.to_radians().sin() && off.abs() < 20.0 && a.2 == b.2
}

/// The middle of weighted values `(value, weight)`, which it sorts; none of none.
fn weighted_median(v: &mut [(f64, f64)]) -> Option<f64> {
    v.sort_by(|a, b| a.0.total_cmp(&b.0));
    let total: f64 = v.iter().map(|x| x.1).sum();
    let mut run = 0.0;
    for x in v.iter() {
        run += x.1;
        if run >= total / 2.0 {
            return Some(x.0);
        }
    }
    v.last().map(|x| x.0)
}

/// How far `cells`' tops stray from the roof `boundary` and `slopes` make with its eaves at `eave`, the edges with no slope
/// gables (root mean square, mm): its faces worked out as the `roof` command works them out, by the straight skeleton, each
/// cell's top against the face over it. A flat roof's against its eaves' height.
fn misfit(boundary: &[[f64; 2]], slopes: &[f64], eave: f64, cells: &[&Top]) -> f64 {
    use crate::geom::{self, P2};
    if cells.is_empty() {
        return 0.0;
    }
    let ring: Vec<P2> = boundary.iter().map(|p| P2(p[0], p[1])).collect();
    let tans: Vec<f64> = slopes.iter().map(|s| s.to_radians().tan()).collect();
    let peak = tans.iter().filter(|t| **t > 0.0).map(|t| 1.0 / t).fold(0.0, f64::max);
    let mut faces: Vec<(Vec<P2>, P2, P2, f64)> = Vec::new();
    if peak > 0.0 && tans.len() == ring.len() {
        let speeds: Vec<f64> = tans.iter().map(|t| if *t > 0.0 { 1.0 / t / peak } else { 0.0 }).collect();
        if let Ok(skeleton) = crate::skeleton::faces(&[ring.as_slice()], &speeds) {
            for ((e, face), tan) in skeleton.into_iter().enumerate().zip(&tans) {
                let (Some(&a), Some(&b)) = (ring.get(e), ring.get((e + 1) % ring.len())) else { continue };
                if let Some(outline) = face.into_iter().next() {
                    let inward = (b - a).unit().perp();
                    faces.push((outline.into_iter().map(|(p, _)| p).collect(), a, inward, *tan));
                }
            }
        }
    }
    let mut sum = 0.0;
    let mut n = 0;
    for t in cells {
        let p = P2(t.at[0], t.at[1]);
        let z = if faces.is_empty() {
            Some(eave)
        } else {
            faces.iter().find(|f| geom::contains(&f.0, p)).map(|(_, a, inward, tan)| eave + tan * (p - *a).dot(*inward))
        };
        if let Some(z) = z {
            sum += (t.at[2] - z).powi(2);
            n += 1;
        }
    }
    if n == 0 { 0.0 } else { (sum / f64::from(n)).sqrt() }
}

fn segment_distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dy * t)
}

/// `area` closed `r` cells: grown out `r` and back, so gaps narrower than twice that are filled and its outline kept.
pub(crate) fn close(area: &mut HashSet<Cell>, r: i64) {
    let grown: HashSet<Cell> = area.iter().flat_map(|c| (-r..=r).flat_map(move |i| (-r..=r).map(move |j| (c.0 + i, c.1 + j)))).collect();
    let shrunk: HashSet<Cell> =
        grown.iter().filter(|c| (-r..=r).all(|i| (-r..=r).all(|j| grown.contains(&(c.0 + i, c.1 + j))))).copied().collect();
    area.extend(shrunk);
}

/// The outer outline of `area`, along its cells' edges counterclockwise, mm; none for none.
pub(crate) fn outer_loop(area: &HashSet<Cell>) -> Option<Vec<[f64; 2]>> {
    // Each edge of a cell with no cell beyond it, from corner to corner with the area on its left.
    let mut next: HashMap<(i64, i64), Vec<(i64, i64)>> = HashMap::new();
    let mut sorted: Vec<&Cell> = area.iter().collect();
    sorted.sort_unstable();
    for &&(x, y) in &sorted {
        if !area.contains(&(x, y - 1)) {
            next.entry((x, y)).or_default().push((x + 1, y));
        }
        if !area.contains(&(x + 1, y)) {
            next.entry((x + 1, y)).or_default().push((x + 1, y + 1));
        }
        if !area.contains(&(x, y + 1)) {
            next.entry((x + 1, y + 1)).or_default().push((x, y + 1));
        }
        if !area.contains(&(x - 1, y)) {
            next.entry((x, y + 1)).or_default().push((x, y));
        }
    }
    let mut starts: Vec<(i64, i64)> = next.keys().copied().collect();
    starts.sort_unstable();
    let mut best: Option<(f64, Vec<[f64; 2]>)> = None;
    for s in starts {
        if next.get(&s).is_none_or(Vec::is_empty) {
            continue;
        }
        let mut ring = vec![s];
        let mut at = s;
        while let Some(to) = next.get_mut(&at).and_then(Vec::pop) {
            at = to;
            if at == s {
                break;
            }
            ring.push(at);
            if ring.len() > 4 * MOST_CELLS {
                return None;
            }
        }
        let points: Vec<[f64; 2]> = ring.iter().map(|c| [c.0 as f64 * ROOF_CELL, c.1 as f64 * ROOF_CELL]).collect();
        let a = signed_area(&points);
        if a > 0.0 && best.as_ref().is_none_or(|b| a > b.0) {
            best = Some((a, points));
        }
    }
    best.map(|b| b.1)
}

/// Whether `ring` is a simple outline counterclockwise: three points or more, none on another's edge, no edge crossing or
/// touching another but its neighbours where they meet, none folding back on the one before it.
pub(crate) fn simple(ring: &[[f64; 2]]) -> bool {
    use crate::geom::P2;
    let n = ring.len();
    if n < 3 || signed_area(ring) <= 0.0 {
        return false;
    }
    let p: Vec<P2> = ring.iter().map(|q| P2(q[0], q[1])).collect();
    let at = |i: usize| p[i % n];
    for i in 0..n {
        let (a, b, c) = (at(i), at(i + 1), at(i + 2));
        if (b - a).length() < 10.0 || ((b - a).cross(c - b).abs() < 1e-9 * (b - a).length() * (c - b).length() && (b - a).dot(c - b) < 0.0)
        {
            return false;
        }
        for j in i + 2..n {
            if (j + 1) % n == i {
                continue;
            }
            let (c, d) = (at(j), at(j + 1));
            if crate::geom::crossing(a, b, c, d).is_some() || segment_distance(ring[j % n], ring[i], ring[(i + 1) % n]) < 1.0 {
                return false;
            }
        }
    }
    true
}

pub(crate) fn signed_area(p: &[[f64; 2]]) -> f64 {
    let n = p.len();
    (0..n).map(|i| p[i][0] * p[(i + 1) % n][1] - p[(i + 1) % n][0] * p[i][1]).sum::<f64>() / 2.0
}

/// A closed outline with its points within `tolerance` of the lines kept dropped (Douglas–Peucker, from its two points
/// farthest apart).
pub(crate) fn simplify(ring: &[[f64; 2]], tolerance: f64) -> Vec<[f64; 2]> {
    let n = ring.len();
    if n < 4 {
        return ring.to_vec();
    }
    let first = 0;
    let far = (0..n)
        .max_by(|&i, &j| {
            let d = |k: usize| (ring[k][0] - ring[first][0]).hypot(ring[k][1] - ring[first][1]);
            d(i).total_cmp(&d(j))
        })
        .unwrap_or(n / 2);
    let mut keep = vec![false; n];
    keep[first] = true;
    keep[far] = true;
    let mut stack = vec![(first, far), (far, n)];
    while let Some((a, b)) = stack.pop() {
        if b <= a + 1 {
            continue;
        }
        let (pa, pb) = (ring[a % n], ring[b % n]);
        let mut worst = (0.0, a);
        for k in a + 1..b {
            let d = segment_distance(ring[k % n], pa, pb);
            if d > worst.0 {
                worst = (d, k);
            }
        }
        if worst.0 > tolerance {
            keep[worst.1 % n] = true;
            stack.push((a, worst.1));
            stack.push((worst.1, b));
        }
    }
    let kept: Vec<[f64; 2]> = ring.iter().zip(&keep).filter(|(_, k)| **k).map(|(p, _)| *p).collect();
    despiked(kept)
}

/// `ring` without its spikes: each corner turning back sharper than [`SPIKE`] degrees (a finger of cells out of the roof or a
/// slit into it, a few cells wide) left out, again until none is.
fn despiked(mut ring: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    let sharp = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| {
        let (u, v) = ([a[0] - b[0], a[1] - b[1]], [c[0] - b[0], c[1] - b[1]]);
        let (lu, lv) = (u[0].hypot(u[1]), v[0].hypot(v[1]));
        lu <= 0.0 || lv <= 0.0 || ((u[0] * v[0] + u[1] * v[1]) / (lu * lv)).clamp(-1.0, 1.0).acos().to_degrees() < SPIKE
    };
    let mut changed = true;
    while changed && ring.len() > 3 {
        changed = false;
        let n = ring.len();
        if let Some(i) = (0..n).find(|&i| sharp(ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n])) {
            ring.remove(i);
            changed = true;
        }
    }
    ring
}

/// The directions a roof's edges run in, degrees (0 to 90, each with its square): its sloping planes' falls, or its longest
/// edge's for a flat roof.
fn directions(parts: &[&Patch], outline: &[[f64; 2]]) -> Vec<f64> {
    let mut out: Vec<f64> = Vec::new();
    for p in parts {
        if p.slope() < FLAT {
            continue;
        }
        if let Some(d) = p.down() {
            let a = d[1].atan2(d[0]).to_degrees().rem_euclid(90.0);
            if out.iter().all(|b| turn90(a, *b) > SNAP) {
                out.push(a);
            }
        }
    }
    if out.is_empty() {
        let n = outline.len();
        let longest = (0..n).max_by(|&i, &j| {
            let l = |k: usize| (outline[(k + 1) % n][0] - outline[k][0]).hypot(outline[(k + 1) % n][1] - outline[k][1]);
            l(i).total_cmp(&l(j))
        });
        if let Some(i) = longest {
            let (a, b) = (outline[i], outline[(i + 1) % n]);
            out.push((b[1] - a[1]).atan2(b[0] - a[0]).to_degrees().rem_euclid(90.0));
        }
    }
    out
}

/// How far apart two directions are taken square to each other, degrees, 0 to 45.
pub(crate) fn turn90(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(90.0);
    d.min(90.0 - d)
}

/// The outline with each edge near one of `directions` (or square to it) laid along it through its middle, edges then
/// running the same way joined, short ones dropped, and the points where the edges' lines meet.
pub(crate) fn snapped(outline: &[[f64; 2]], directions: &[f64]) -> Vec<[f64; 2]> {
    // Each edge as a line: a point on it and its direction.
    let n = outline.len();
    let mut lines: Vec<([f64; 2], [f64; 2], f64)> = Vec::new();
    for i in 0..n {
        let (a, b) = (outline[i], outline[(i + 1) % n]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l = dx.hypot(dy);
        if l <= 0.0 {
            continue;
        }
        let mut angle = dy.atan2(dx).to_degrees();
        if let Some(d) = directions.iter().find(|d| turn90(angle, **d) <= SNAP) {
            // The nearest of d, d + 90, d + 180, d + 270.
            let k = ((angle - d) / 90.0).round();
            angle = d + 90.0 * k;
        }
        let r = angle.to_radians();
        lines.push(([(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0], [r.cos(), r.sin()], l));
    }
    // Lines running the same way one after another as one, through their lengths' weighted middle.
    let mut merged: Vec<([f64; 2], [f64; 2], f64)> = Vec::new();
    for line in lines {
        if let Some(last) = merged.last_mut()
            && (last.1[0] * line.1[0] + last.1[1] * line.1[1]) > (3.0_f64).to_radians().cos()
        {
            let w = last.2 + line.2;
            last.0 = [(last.0[0] * last.2 + line.0[0] * line.2) / w, (last.0[1] * last.2 + line.0[1] * line.2) / w];
            last.2 = w;
            continue;
        }
        merged.push(line);
    }
    if merged.len() >= 2
        && let (Some(first), Some(last)) = (merged.first().copied(), merged.last().copied())
        && (first.1[0] * last.1[0] + first.1[1] * last.1[1]) > (3.0_f64).to_radians().cos()
    {
        let w = first.2 + last.2;
        merged[0].0 = [(first.0[0] * first.2 + last.0[0] * last.2) / w, (first.0[1] * first.2 + last.0[1] * last.2) / w];
        merged[0].2 = w;
        merged.pop();
    }
    let corners = |lines: &[([f64; 2], [f64; 2], f64)]| -> Vec<[f64; 2]> {
        let m = lines.len();
        (0..m)
            .map(|i| {
                let (p, u, _) = lines[(i + m - 1) % m];
                let (q, v, _) = lines[i];
                let det = u[0] * v[1] - u[1] * v[0];
                if det.abs() < 1e-6 {
                    return q;
                }
                let t = ((q[0] - p[0]) * v[1] - (q[1] - p[1]) * v[0]) / det;
                [p[0] + u[0] * t, p[1] + u[1] * t]
            })
            .collect()
    };
    // Edges left shorter than the shortest dropped, their neighbours' lines meeting instead.
    let mut lines = merged;
    loop {
        let points = corners(&lines);
        let m = points.len();
        if m <= 3 {
            return points;
        }
        // Short, or short and slanting across the roof's directions: a corner its hips' cells cut off.
        let short = (0..m).find(|&i| {
            let (a, b) = (points[i], points[(i + 1) % m]);
            let l = (b[0] - a[0]).hypot(b[1] - a[1]);
            let along = (b[1] - a[1]).atan2(b[0] - a[0]).to_degrees();
            l < SHORTEST || (l < CORNER_CUT && directions.iter().all(|d| turn90(along, *d) > SNAP))
        });
        match short {
            Some(i) => {
                lines.remove(i);
            }
            None => return points,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A roof's tops in cells: z of each cell's middle from `z`, over the cells inside `[x0, y0, x1, y1]`.
    fn tops(rect: [f64; 4], z: impl Fn(f64, f64) -> f64) -> HashMap<Cell, [f64; 3]> {
        let mut t = HashMap::new();
        let (c0, c1) = (cell_of([rect[0], rect[1]]), cell_of([rect[2] - 1.0, rect[3] - 1.0]));
        for i in c0.0..=c1.0 {
            for j in c0.1..=c1.1 {
                let m = middle((i, j));
                t.insert((i, j), [m[0], m[1], z(m[0], m[1])]);
            }
        }
        t
    }

    /// Ground round it, 4 m each way, at 0.
    fn with_ground(mut t: HashMap<Cell, [f64; 3]>, rect: [f64; 4]) -> HashMap<Cell, [f64; 3]> {
        let g = tops([rect[0] - 4000.0, rect[1] - 4000.0, rect[2] + 4000.0, rect[3] + 4000.0], |_, _| 0.0);
        for (c, p) in g {
            t.entry(c).or_insert(p);
        }
        t
    }

    fn near(a: [f64; 2], b: [f64; 2], tol: f64) -> bool {
        (a[0] - b[0]).hypot(a[1] - b[1]) <= tol
    }

    fn has_corner(r: &RoofFound, p: [f64; 2]) -> bool {
        r.boundary.iter().any(|q| near(*q, p, 150.0))
    }

    #[test]
    fn a_gable_roof_with_eaves_at_different_heights_is_one_roof_its_corners_at_their_heights_folding_along_its_ridge() {
        // 10 by 8 m at 35°, the south eave at 3000, the north at 3600: the ridge where the two meet, north of the middle.
        let k = 35_f64.to_radians().tan();
        let rect = [0.0, 0.0, 10_000.0, 8000.0];
        let t = with_ground(tops(rect, |_, y| (3000.0 + y * k).min(3600.0 + (8000.0 - y) * k)), rect);
        let ridge = (600.0 / k + 8000.0) / 2.0;
        let ridge_z = 3000.0 + ridge * k;
        let r = from_tops(&t, 2.0, None);
        assert_eq!(r.roofs.len(), 1, "{:#?}", r.roofs);
        let x = &r.roofs[0];
        assert_eq!(x.kind, "gable", "{x:#?}");
        assert_eq!(x.boundary.len(), 4, "{x:#?}");
        for (c, z) in x.boundary.iter().zip(&x.heights) {
            let want = if c[1] < ridge { 3000.0 + c[1] * k } else { 3600.0 + (8000.0 - c[1]) * k };
            assert!((z - want).abs() < 40.0, "{c:?} {z} {want} {x:#?}");
        }
        // It folds along its ridge, the whole length of it, at the ridge's height.
        assert_eq!(x.folds.len(), 1, "{x:#?}");
        let [a, b] = x.folds[0];
        assert!((a[1] - ridge).abs() < 60.0 && (b[1] - ridge).abs() < 60.0, "{ridge} {x:#?}");
        assert!((a[0] - b[0]).abs() > 9500.0, "{x:#?}");
        assert!((a[2] - ridge_z).abs() < 40.0 && (b[2] - ridge_z).abs() < 40.0, "{ridge_z} {x:#?}");
    }

    /// Whether a folded roof's top, as its corners' heights and its folds make it (straight between the points along its outline
    /// and along each fold), lies within `tol` of `z` along its outline and its folds.
    fn folded_follows(r: &RoofFound, z: &dyn Fn(f64, f64) -> f64, tol: f64) -> Result<(), String> {
        let n = r.boundary.len();
        // Every point it is raised at: its corners and its folds' ends.
        let mut points: Vec<[f64; 3]> = r.boundary.iter().zip(&r.heights).map(|(c, h)| [c[0], c[1], *h]).collect();
        points.extend(r.folds.iter().flat_map(|f| f.iter().copied()));
        for e in 0..n {
            let (a, b) = (r.boundary[e], r.boundary[(e + 1) % n]);
            let l = (b[0] - a[0]).hypot(b[1] - a[1]);
            // Its points along this edge, in order.
            let mut on: Vec<(f64, f64)> = points
                .iter()
                .filter(|p| segment_distance([p[0], p[1]], a, b) < 1.0)
                .map(|p| (((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / l, p[2]))
                .collect();
            on.sort_by(|x, y| x.0.total_cmp(&y.0));
            for w in on.windows(2) {
                for k in 1..10 {
                    let t = w[0].0 + (w[1].0 - w[0].0) * k as f64 / 10.0;
                    let h = w[0].1 + (w[1].1 - w[0].1) * k as f64 / 10.0;
                    let (x, y) = (a[0] + (b[0] - a[0]) * t / l, a[1] + (b[1] - a[1]) * t / l);
                    if (h - z(x, y)).abs() > tol {
                        return Err(format!("edge {e} at ({x:.0}, {y:.0}): {h:.0}, the top {:.0}", z(x, y)));
                    }
                }
            }
        }
        for f in &r.folds {
            for k in 0..=10 {
                let t = k as f64 / 10.0;
                let q: Vec<f64> = (0..3).map(|i| f[0][i] + (f[1][i] - f[0][i]) * t).collect();
                if (q[2] - z(q[0], q[1])).abs() > tol {
                    return Err(format!("fold {f:?} at ({:.0}, {:.0}): {:.0}, the top {:.0}", q[0], q[1], q[2], z(q[0], q[1])));
                }
            }
        }
        Ok(())
    }

    #[test]
    fn a_folded_roof_follows_its_planes_along_its_outline_and_its_folds() {
        // A gable with its eaves at 3000 (south) and 3600 (north) at 35°, hipped at its east end at 45° from 3000: the north
        // eave runs level, then down the hip to the east corner.
        let k = 35_f64.to_radians().tan();
        let rect = [0.0, 0.0, 10_000.0, 8000.0];
        let top = |x: f64, y: f64| (3000.0 + y * k).min(3600.0 + (8000.0 - y) * k).min(3000.0 + (10_000.0 - x));
        let t = with_ground(tops(rect, top), rect);
        let r = from_tops(&t, 2.0, None);
        assert_eq!(r.roofs.len(), 1, "{:#?}", r.roofs);
        let x = &r.roofs[0];
        assert!(!x.folds.is_empty(), "{x:#?}");
        // Within a cell's rise at the steepest, 45°.
        if let Err(e) = folded_follows(x, &top, 110.0) {
            panic!("{e}: {x:#?}");
        }
    }

    #[test]
    fn a_roof_whose_points_are_faint_is_what_glass_mirrors_and_left_out_the_others_with_their_brightness() {
        // Two houses' gables, their tiles bright, and a flat face between them as faint as a mirror's picture in glass.
        let k = 35_f64.to_radians().tan();
        let gable = |x0: f64| move |_: f64, y: f64| 3000.0 + y.min(8000.0 - y) * k + 0.0 * x0;
        let mut t = tops([0.0, 0.0, 10_000.0, 8000.0], gable(0.0));
        t.extend(tops([30_000.0, 0.0, 40_000.0, 8000.0], gable(30_000.0)));
        t.extend(tops([15_000.0, 0.0, 25_000.0, 6000.0], |_, _| 5000.0));
        let t = with_ground(t, [0.0, 0.0, 40_000.0, 8000.0]);
        let lit: HashMap<Cell, u8> =
            t.iter().map(|(c, p)| (*c, if (15_000.0..25_000.0).contains(&p[0]) && p[2] > 4000.0 { 30 } else { 180 })).collect();
        let mut r = from_tops(&t, 2.0, None);
        assert_eq!(r.roofs.len(), 3, "{:#?}", r.roofs);
        let dropped = faint(&mut r, &lit);
        assert_eq!(r.roofs.len(), 2, "{:#?}", r.roofs);
        assert!(r.roofs.iter().all(|x| x.kind == "gable" && x.lit.is_some_and(|l| (l - 180.0).abs() < 1.0)), "{:#?}", r.roofs);
        assert_eq!(dropped.len(), 1, "{dropped:#?}");
        assert!(dropped[0].lit.is_some_and(|l| l < 40.0) && dropped[0].reasons.iter().any(|w| w.contains("faint")), "{dropped:#?}");
        // A scan without intensities leaves every roof.
        let mut r = from_tops(&t, 2.0, None);
        assert!(faint(&mut r, &HashMap::new()).is_empty() && r.roofs.len() == 3);
    }

    #[test]
    fn a_flat_roof_at_a_slope_s_foot_is_a_roof_of_its_own_and_the_slope_stays_whole() {
        // A gable 10 by 8 m at 35°, its south eave at 3000; south of it, against that eave and at its height, a flat roof
        // 10 by 5 m (a terrace or a lower wing's).
        let k = 35_f64.to_radians().tan();
        let gable = [0.0, 0.0, 10_000.0, 8000.0];
        let mut t = tops(gable, |_, y| 3000.0 + y.min(8000.0 - y) * k);
        t.extend(tops([0.0, -5000.0, 10_000.0, 0.0], |_, _| 3000.0));
        let t = with_ground(t, [0.0, -5000.0, 10_000.0, 8000.0]);
        let r = from_tops(&t, 2.0, None);
        assert_eq!(r.roofs.len(), 2, "{:#?}", r.roofs);
        let gable = r.roofs.iter().find(|x| x.kind == "gable").expect("the gable, whole");
        assert!(gable.group.is_none() && gable.folds.len() <= 1, "{gable:#?}");
        assert!(r.roofs.iter().any(|x| x.kind == "flat" && x.group.is_none()), "{:#?}", r.roofs);
    }

    #[test]
    fn a_mansard_roof_s_flat_top_is_one_roof_with_its_steep_sides() {
        // 12 by 10 m, its sides rising at 70° from 3000 for 2 m in, its top flat over them.
        let k = 70_f64.to_radians().tan();
        let rect = [0.0, 0.0, 12_000.0, 10_000.0];
        let t = with_ground(tops(rect, |x, y| 3000.0 + x.min(12_000.0 - x).min(y).min(10_000.0 - y).min(2000.0) * k), rect);
        let r = from_tops(&t, 2.0, None);
        assert_eq!(r.roofs.len(), 1, "{:#?}", r.roofs);
    }

    #[test]
    fn a_flat_roof_falling_to_its_drains_is_one_flat_roof_and_sure() {
        // 20 by 16 m at 8000, falling 3% from its edges to a drain in its middle: four planes, under 2° each.
        let rect = [0.0, 0.0, 20_000.0, 16_000.0];
        let t = with_ground(tops(rect, |x, y| 8000.0 + 0.03 * ((x - 10_000.0).abs() + (y - 8000.0).abs())), rect);
        let r = from_tops(&t, 2.0, None);
        assert_eq!(r.roofs.len(), 1, "{:#?}", r.roofs);
        let x = &r.roofs[0];
        assert_eq!(x.kind, "flat", "{x:#?}");
        assert!(x.confidence >= 0.99 && x.reasons.is_empty(), "{x:#?}");
    }

    #[test]
    fn an_outline_s_thin_spike_is_left_out() {
        // A square 10 m across with a spike 3 m long and 100 mm wide out of its east side.
        let ring = [
            [0.0, 0.0],
            [10_000.0, 0.0],
            [10_000.0, 5000.0],
            [13_000.0, 5050.0],
            [10_000.0, 5100.0],
            [10_000.0, 10_000.0],
            [0.0, 10_000.0],
        ];
        let out = simplify(&ring, SIMPLIFY);
        assert!(out.iter().all(|p| p[0] <= 10_000.0 + 1.0), "{out:?}");
        assert!(simple(&out), "{out:?}");
        // Laid along its directions too.
        let out = despiked(snapped(&ring, &[0.0]));
        assert!(out.iter().all(|p| p[0] <= 10_000.0 + 1.0), "{out:?}");
    }

    #[test]
    fn a_lower_building_s_flat_roof_beside_a_higher_one_is_no_terrace() {
        // Two buildings side by side: one 12 by 10 m at 8000, the other 12 by 10 m at 5000.
        let a = [0.0, 0.0, 12_000.0, 10_000.0];
        let b = [0.0, 10_000.0, 12_000.0, 20_000.0];
        let mut t = tops(a, |_, _| 8000.0);
        t.extend(tops(b, |_, _| 5000.0));
        let t = with_ground(t, [0.0, 0.0, 12_000.0, 20_000.0]);
        let r = from_tops(&t, 2.0, None);
        assert_eq!(r.roofs.len(), 2, "{:#?}", r.roofs);
        assert!(r.roofs.iter().all(|x| x.reasons.is_empty()), "{:#?}", r.roofs);
    }

    #[test]
    fn a_roof_s_lining_seen_from_the_attic_under_it_gives_its_thickness_and_one_seen_only_from_outside_none() {
        // A gable roof, 10 by 8 m, 35°, eaves at 3000; its lining 320 mm under its top, square to it, seen from inside
        // between knee walls 1 m in from the eaves, over an attic floor at 2700; its tiles 30 mm deep.
        let k = 35_f64.to_radians().tan();
        let rect = [0.0, 0.0, 10_000.0, 8000.0];
        let top = |y: f64| 3000.0 + (4000.0 - (y - 4000.0).abs()) * k;
        let t = with_ground(tops(rect, |_, y| top(y)), rect);
        let found = from_tops(&t, 2.0, None);
        assert_eq!(found.roofs.len(), 1, "{:#?}", found.roofs);
        let mut points = Vec::new();
        let mut x = 25.0;
        while x < 10_000.0 {
            let mut y = 25.0;
            while y < 8000.0 {
                points.push([x, y, top(y)]);
                points.push([x, y, top(y) - 30.0]);
                if (1000.0..=7000.0).contains(&y) {
                    points.push([x, y, top(y) - 320.0 / 35_f64.to_radians().cos()]);
                }
                points.push([x, y, 2700.0]);
                y += 50.0;
            }
            x += 50.0;
        }
        let under = undersides(points.iter().copied(), &t, &found.roofs);
        let Some(thickness) = under[0] else { panic!("no thickness: {under:?}") };
        assert!((thickness - 320.0).abs() < 15.0, "{thickness}");
        // Seen from outside alone: its top and tiles.
        let outside: Vec<[f64; 3]> = points.iter().copied().filter(|q| q[2] >= top(q[1]) - 40.0).collect();
        assert_eq!(undersides(outside, &t, &found.roofs), vec![None]);
    }

    #[test]
    fn a_gable_roof_is_its_eaves_rectangle_its_long_edges_sloping_and_its_short_ones_gables() {
        // 10 by 8 m, the ridge along x at y 4000, 35°, eaves at 3000.
        let k = 35_f64.to_radians().tan();
        let rect = [0.0, 0.0, 10_000.0, 8000.0];
        let t = with_ground(tops(rect, |_, y| 3000.0 + (4000.0 - (y - 4000.0).abs()) * k), rect);
        let r = from_tops(&t, 2.0, None);
        assert_eq!(r.roofs.len(), 1, "{:#?}", r.roofs);
        let roof = &r.roofs[0];
        assert_eq!(roof.kind, "gable", "{roof:#?}");
        assert_eq!(roof.boundary.len(), 4, "{roof:#?}");
        for p in [[0.0, 0.0], [10_000.0, 0.0], [10_000.0, 8000.0], [0.0, 8000.0]] {
            assert!(has_corner(roof, p), "{p:?} {roof:#?}");
        }
        assert_eq!(roof.gables.len(), 2, "{roof:#?}");
        let sloping: Vec<f64> = roof.slopes.iter().copied().filter(|s| *s > 0.0).collect();
        assert_eq!(sloping.len(), 2, "{roof:#?}");
        assert!(sloping.iter().all(|s| (s - 35.0).abs() < 1.5), "{roof:#?}");
        assert!((roof.eave - 3000.0).abs() < 60.0, "{roof:#?}");
        assert!(roof.fit < 60.0, "{roof:#?}");
    }

    #[test]
    fn a_hip_roof_slopes_on_every_edge_and_a_shed_on_one_its_others_gables() {
        let k = 30_f64.to_radians().tan();
        let rect = [0.0, 0.0, 12_000.0, 8000.0];
        let hip = with_ground(tops(rect, |x, y| 3000.0 + x.min(12_000.0 - x).min(y).min(8000.0 - y) * k), rect);
        let r = from_tops(&hip, 2.0, None);
        assert_eq!(r.roofs.len(), 1, "{:#?}", r.roofs);
        let roof = &r.roofs[0];
        assert_eq!(roof.kind, "hip", "{roof:#?}");
        assert!(roof.gables.is_empty() && roof.slopes.iter().all(|s| (s - 30.0).abs() < 1.5), "{roof:#?}");
        // A lean-to falling south from 5000 to 3000 over 6 m.
        let rect = [0.0, 0.0, 8000.0, 6000.0];
        let shed = with_ground(tops(rect, |_, y| 3000.0 + y / 3.0), rect);
        let r = from_tops(&shed, 2.0, None);
        assert_eq!(r.roofs.len(), 1, "{:#?}", r.roofs);
        let roof = &r.roofs[0];
        assert_eq!(roof.kind, "shed", "{roof:#?}");
        assert_eq!(roof.gables.len(), 3, "{roof:#?}");
        let south = (0..4).find(|&e| roof.slopes[e] > 0.0).map(|e| (roof.boundary[e], roof.boundary[(e + 1) % 4]));
        assert!(south.is_some_and(|(a, b)| a[1].abs() < 150.0 && b[1].abs() < 150.0), "the eave is the south edge: {roof:#?}");
        assert!((roof.slopes.iter().fold(0.0, |a: f64, b| a.max(*b)) - (1.0_f64 / 3.0).atan().to_degrees()).abs() < 1.5);
    }

    #[test]
    fn a_shed_falling_square_to_its_eave_is_a_pitched_roof_and_one_falling_askew_its_corners_at_their_heights() {
        // Square to its south edge: a footprint roof sloping there, whose pitch can be edited, and no corners raised.
        let rect = [0.0, 0.0, 8000.0, 6000.0];
        let shed = with_ground(tops(rect, |_, y| 3000.0 + y / 3.0), rect);
        let r = from_tops(&shed, 2.0, None);
        let roof = &r.roofs[0];
        assert_eq!(roof.kind, "shed", "{roof:#?}");
        assert!(roof.pitched && roof.heights.len() == roof.boundary.len(), "pitched, its corners kept for where it can't be: {roof:#?}");
        // Whichever way it falls, pitched only where that puts each corner on its plane; else its corners at their heights.
        for lean in [0.0, 0.2, 0.4, 0.8] {
            let z = |x: f64, y: f64| 3000.0 + (y + x * lean) / 3.0;
            let r = from_tops(&with_ground(tops(rect, z), rect), 2.0, None);
            let roof = &r.roofs[0];
            assert_eq!(roof.kind, "shed", "{roof:#?}");
            assert_eq!(roof.heights.len(), roof.boundary.len(), "{roof:#?}");
            if !roof.pitched {
                continue;
            }
            let n = roof.boundary.len();
            let e = (0..n).find(|&e| roof.slopes[e] > 0.0).unwrap();
            let (a, b) = (roof.boundary[e], roof.boundary[(e + 1) % n]);
            let rise = roof.slopes[e].to_radians().tan();
            for q in &roof.boundary {
                let off = ((b[0] - a[0]) * (q[1] - a[1]) - (b[1] - a[1]) * (q[0] - a[0])).abs() / (b[0] - a[0]).hypot(b[1] - a[1]);
                assert!((roof.eave + off * rise - z(q[0], q[1])).abs() <= 60.0, "lean {lean}, corner {q:?}: {roof:#?}");
            }
        }
    }

    #[test]
    fn a_flat_roof_and_a_lower_one_beside_it_are_two_roofs_and_the_ground_none() {
        // A flat roof at 6000 over 8 by 8 m, and against its east side a flat one at 3500, 4 m wide: a step between them.
        let a = [0.0, 0.0, 8000.0, 8000.0];
        let b = [8000.0, 0.0, 12_000.0, 8000.0];
        let mut t = tops(a, |_, _| 6000.0);
        t.extend(tops(b, |_, _| 3500.0));
        let t = with_ground(t, [0.0, 0.0, 12_000.0, 8000.0]);
        let r = from_tops(&t, 2.0, None);
        assert_eq!(r.roofs.len(), 2, "{:#?}", r.roofs);
        assert!(r.roofs.iter().all(|x| x.kind == "flat" && x.slopes.is_empty()), "{:#?}", r.roofs);
        let mut eaves: Vec<f64> = r.roofs.iter().map(|x| x.eave).collect();
        eaves.sort_by(f64::total_cmp);
        assert!((eaves[0] - 3500.0).abs() < 30.0 && (eaves[1] - 6000.0).abs() < 30.0, "{eaves:?}");
        assert!(r.ground.abs() < 1.0);
        // The lower one, flat against the higher's side, may be a terrace on it: review sees it first.
        let (low, high) = if r.roofs[0].eave < r.roofs[1].eave { (&r.roofs[0], &r.roofs[1]) } else { (&r.roofs[1], &r.roofs[0]) };
        assert!(low.confidence < 0.8 && low.reasons.iter().any(|w| w.contains("terrace")), "{low:#?}");
        assert!(high.confidence >= 0.99 && high.reasons.is_empty(), "{high:#?}");
    }

    #[test]
    fn an_l_shaped_gable_roof_is_one_roof_whose_valley_its_outline_and_slopes_make() {
        // Two wings 6 m wide at 40°, one along x to 14 m, one along y to 12 m, gabled at their ends: a hip at the outer
        // corner, a valley at the inner one.
        let k = 40_f64.to_radians().tan();
        let mut t = tops([0.0, 0.0, 14_000.0, 12_000.0], |x, y| 3000.0 + x.min(y).min((6000.0 - x).max(6000.0 - y)) * k);
        t.retain(|c, _| {
            let m = middle(*c);
            m[0] < 6000.0 || m[1] < 6000.0
        });
        let t = with_ground(t, [0.0, 0.0, 14_000.0, 12_000.0]);
        let r = from_tops(&t, 2.0, None);
        assert_eq!(r.roofs.len(), 1, "{:#?}", r.roofs);
        let roof = &r.roofs[0];
        assert_eq!(roof.boundary.len(), 6, "{roof:#?}");
        assert_eq!(roof.gables.len(), 2, "{roof:#?}");
        assert!(roof.fit < 100.0, "{roof:#?}");
    }
}
