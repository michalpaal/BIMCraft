//! Roofs read from a scan ([scan to model](../../../../docs/areas/scan-to-model.md#roofs)): the scan's top seen from above in
//! cells, those high over the ground and facing up split into planes, the planes meeting without a step joined into roofs, and
//! each roof described as the `roof` command builds one: its eaves' outline, their height, and a slope for each edge, or a
//! gable where its plane runs along it. Flat, lean-to, gable and hip roofs, and roofs of them together, are one description.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};

use rayon::prelude::*;

use crate::cloud::fit;
use crate::model::{Model, PointCloud};
use crate::progress::Progress;

/// The cells the scan's top is read in, mm square.
pub const ROOF_CELL: f64 = 100.0;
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
const SHIFT: f64 = 1500.0;
/// A step in a ragged eave shorter than this is left out of its outline, mm.
const STEP_OUT: f64 = 1500.0;
/// How far a roof's top may stray from what its outline and slopes make before it is taken for several, split where its planes
/// meet least, mm: under it, eaves at somewhat different heights or a ragged outline, for review.
const APART: f64 = 400.0;
/// The fewest cells two planes meet along to be one roof.
const MEET: usize = 3;
/// A plane sloping less than this is flat, degrees.
const FLAT: f64 = 5.0;
/// The outline is simplified to within this of its cells' edges, mm.
const SIMPLIFY: f64 = 150.0;
/// An edge within this of a roof's direction is laid along it, degrees.
const SNAP: f64 = 12.0;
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
    /// Its planes' cells (x and y over [`ROOF_CELL`]), each with the plane's number among its planes: what it was read from,
    /// for drawing a review.
    pub cells: Vec<([i64; 2], usize)>,
}

/// The roofs of a scan, and what was read: the ground's height (the model's) and the cells of the scan's top.
#[derive(Clone, Debug)]
pub struct Roofs {
    pub roofs: Vec<RoofFound>,
    pub ground: f64,
    pub cells: usize,
}

type Cell = (i64, i64);
/// Two planes, by index, and how many cells they meet along.
type Meet = ((usize, usize), usize);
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
    let read = cloud.points_in(lo, hi, spacing, super::READ_MOST, progress)?;
    let place = model.cloud_place(pc);
    let mut tops: HashMap<Cell, [f64; 3]> = HashMap::new();
    for p in &read {
        let q = place(*p);
        if !q.iter().all(|v| v.is_finite()) {
            continue;
        }
        let c = cell_of([q[0], q[1]]);
        if tops.len() >= MOST_CELLS && !tops.contains_key(&c) {
            continue;
        }
        let e = tops.entry(c).or_insert(q);
        if q[2] > e[2] {
            *e = q;
        }
    }
    drop(read);
    Ok(from_tops(&tops, min_area, progress))
}

/// The roofs in the scan's top, `tops` the highest point of each cell.
fn from_tops(tops: &HashMap<Cell, [f64; 3]>, min_area: f64, progress: Option<&Progress>) -> Roofs {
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
    let (roofs, meets) = join(&patches);
    let mut found = Vec::new();
    for members in roofs {
        split(members, &meets, &patches, &cells, &mut found);
    }
    Roofs { roofs: found, ground, cells: tops.len() }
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
/// least are one roof. Each roof's planes, by index.
fn join(patches: &[Patch]) -> (Vec<Vec<usize>>, Vec<Meet>) {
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
    let meets: Vec<((usize, usize), usize)> = meets.into_iter().filter(|(_, n)| *n >= MEET).collect();
    for &((i, j), _) in &meets {
        {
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
    (groups.into_values().collect(), meets)
}

/// The roof of `members` (planes joined by `meets`, each pair with how many cells they meet along) described into `out`; one
/// whose top strays from what its outline and slopes make (wings at other heights, a dormer, a roof beside it) split where its
/// planes meet least, until each part is one the `roof` command builds, or a plane alone.
fn split(members: Vec<usize>, meets: &[((usize, usize), usize)], patches: &[Patch], cells: &HashMap<Cell, Top>, out: &mut Vec<RoofFound>) {
    let found = describe(&members, patches, cells);
    if members.len() <= 1 || found.as_ref().is_some_and(|r| r.fit <= APART) {
        out.extend(found);
        return;
    }
    // Its joins, weakest first, taken away until it falls apart.
    let mut mine: Vec<((usize, usize), usize)> =
        meets.iter().copied().filter(|((i, j), _)| members.contains(i) && members.contains(j)).collect();
    mine.sort_by_key(|((i, j), n)| (*n, *i, *j));
    while !mine.is_empty() {
        mine.remove(0);
        let parts = components(&members, &mine);
        if parts.len() > 1 {
            for part in parts {
                split(part, &mine, patches, cells, out);
            }
            return;
        }
    }
    // No joins left: each plane on its own.
    for m in members {
        split(vec![m], &[], patches, cells, out);
    }
}

/// `members` grouped by `meets` into those that meet, each group in order.
fn components(members: &[usize], meets: &[((usize, usize), usize)]) -> Vec<Vec<usize>> {
    let mut left: BTreeSet<usize> = members.iter().copied().collect();
    let mut out = Vec::new();
    while let Some(first) = left.pop_first() {
        let mut group = vec![first];
        let mut queue = vec![first];
        while let Some(i) = queue.pop() {
            for ((a, b), _) in meets {
                let other = if *a == i {
                    *b
                } else if *b == i {
                    *a
                } else {
                    continue;
                };
                if left.remove(&other) {
                    group.push(other);
                    queue.push(other);
                }
            }
        }
        group.sort_unstable();
        out.push(group);
    }
    out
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
        .map(|k| snapped(&simplify(&ring, SIMPLIFY * k), &directions))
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
    if spread > UNEVEN {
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
        cells: parts.iter().enumerate().flat_map(|(i, p)| p.cells.iter().map(move |c| ([c.0, c.1], i))).collect(),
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
fn close(area: &mut HashSet<Cell>, r: i64) {
    let grown: HashSet<Cell> = area.iter().flat_map(|c| (-r..=r).flat_map(move |i| (-r..=r).map(move |j| (c.0 + i, c.1 + j)))).collect();
    let shrunk: HashSet<Cell> =
        grown.iter().filter(|c| (-r..=r).all(|i| (-r..=r).all(|j| grown.contains(&(c.0 + i, c.1 + j))))).copied().collect();
    area.extend(shrunk);
}

/// The outer outline of `area`, along its cells' edges counterclockwise, mm; none for none.
fn outer_loop(area: &HashSet<Cell>) -> Option<Vec<[f64; 2]>> {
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
fn simple(ring: &[[f64; 2]]) -> bool {
    use crate::geom::P2;
    let n = ring.len();
    if n < 3 || signed_area(ring) <= 0.0 {
        return false;
    }
    let p: Vec<P2> = ring.iter().map(|q| P2(q[0], q[1])).collect();
    let at = |i: usize| p[i % n];
    for i in 0..n {
        let (a, b, c) = (at(i), at(i + 1), at(i + 2));
        if (b - a).length() < 1.0 || ((b - a).cross(c - b).abs() < 1e-9 * (b - a).length() * (c - b).length() && (b - a).dot(c - b) < 0.0) {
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

fn signed_area(p: &[[f64; 2]]) -> f64 {
    let n = p.len();
    (0..n).map(|i| p[i][0] * p[(i + 1) % n][1] - p[(i + 1) % n][0] * p[i][1]).sum::<f64>() / 2.0
}

/// A closed outline with its points within `tolerance` of the lines kept dropped (Douglas–Peucker, from its two points
/// farthest apart).
fn simplify(ring: &[[f64; 2]], tolerance: f64) -> Vec<[f64; 2]> {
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
    ring.iter().zip(&keep).filter(|(_, k)| **k).map(|(p, _)| *p).collect()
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
fn turn90(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(90.0);
    d.min(90.0 - d)
}

/// The outline with each edge near one of `directions` (or square to it) laid along it through its middle, edges then
/// running the same way joined, short ones dropped, and the points where the edges' lines meet.
fn snapped(outline: &[[f64; 2]], directions: &[f64]) -> Vec<[f64; 2]> {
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
