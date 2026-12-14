//! Floors found in a scan ([scan to model](../../../../docs/areas/scan-to-model.md#floors)): what each level's walls close
//! in, where the scan shows a floor at the level's height, outlined along the walls' outer faces.

use std::collections::{HashMap, HashSet};

use super::roofs::{Cell, ROOF_CELL as CELL, SNAP, close, outer_loop, simple, simplify, snapped, turn90};
use crate::ids::Id;
use crate::model::{Model, PointCloud};
use crate::progress::Progress;

/// How far over or under its floor's height a point may lie and be of it, mm.
pub const BAND: f64 = 60.0;
/// How far from its level a floor's height is looked for, mm: a level a little off the floor the scan shows.
pub const NEAR_LEVEL: f64 = 300.0;
/// Rooms side by side whose floors lie within this of each other are one floor (a finish's difference), mm.
const SAME: f64 = 30.0;
/// A floor's top slopes from 1 in 100 to 1 in 5, rise over run.
const SLOPE_LEAST: f64 = 0.01;
const SLOPE_MOST: f64 = 0.2;
/// How near its plane a sloped floor's cells lie, mm, and the share of them that must.
const PLANE_FIT: f64 = 15.0;
const PLANE_SHARE: f64 = 0.7;
/// The fewest points a room's floor height is read from.
const SHOWN_LEAST: usize = 20;
/// Gaps in the walls this many cells wide or less are closed (a door, a wall not found), and so the walls close a room in.
pub(crate) const SHUT: i64 = 6;
/// The least share of what the walls close in the scan shows a floor over, and the share it is sure from.
const SEEN: f64 = 0.15;
const SURE_SEEN: f64 = 0.5;
/// The least floor, m².
const LEAST: f64 = 2.0;
/// How far an outline's points may move as it is simplified, mm.
const TOLERANCE: f64 = 150.0;
/// The most cells round the walls the work looks at.
const MOST_GRID: i64 = 40_000_000;

/// A wall standing on the level, as its plan shows it.
#[derive(Clone, Debug)]
pub struct WallPrint {
    pub id: Id,
    pub start: [f64; 2],
    pub end: [f64; 2],
    pub thickness: f64,
}

/// A floor found: its outline, counterclockwise, mm.
#[derive(Clone, Debug)]
pub struct FloorFound {
    pub key: u32,
    pub boundary: Vec<[f64; 2]>,
    /// Its top's height, as the scan shows it over its rooms; where it slopes, at its slope arrow's tail.
    pub height: f64,
    /// Where its top slopes: degrees it rises along its arrow, and the arrow's tail and head in plan.
    pub slope: Option<(f64, [[f64; 2]; 2])>,
    /// Its area, m², and the share of what its walls close in the scan shows a floor over.
    pub area: f64,
    pub seen: f64,
    pub confidence: f64,
    pub reasons: Vec<String>,
}

/// The points of the scan `pc` places within [`NEAR_LEVEL`] of a level at `elevation`, read `spacing` mm apart, within the
/// box round `walls`: what its floors are found by.
pub fn floor_points(
    model: &Model,
    pc: &PointCloud,
    walls: &[WallPrint],
    elevation: f64,
    spacing: f64,
    progress: Option<&Progress>,
) -> Result<Vec<[f64; 3]>, String> {
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    let (mut lo, mut hi) = (
        [f64::INFINITY, f64::INFINITY, elevation - NEAR_LEVEL - BAND],
        [f64::NEG_INFINITY, f64::NEG_INFINITY, elevation + NEAR_LEVEL + BAND],
    );
    for w in walls {
        for q in [w.start, w.end] {
            for k in 0..2 {
                lo[k] = lo[k].min(q[k] - w.thickness);
                hi[k] = hi[k].max(q[k] + w.thickness);
            }
        }
    }
    if !(lo[0] < hi[0] && lo[1] < hi[1]) {
        return Ok(Vec::new());
    }
    let (from, to) = super::local_box(model, pc, lo, hi);
    let read = cloud.points_in(from, to, spacing, super::READ_MOST, progress)?;
    let place = model.cloud_place(pc);
    Ok(read.into_iter().map(place).filter(|q| q.iter().all(|v| v.is_finite()) && (q[2] - elevation).abs() <= NEAR_LEVEL).collect())
}

pub(crate) fn cell_of(p: [f64; 2]) -> Cell {
    ((p[0] / CELL).floor() as i64, (p[1] / CELL).floor() as i64)
}

/// The floors `walls` close in where `points` (within [`NEAR_LEVEL`] of the level at `elevation`) show one, numbered from 1:
/// each room's floor at the height the scan shows it, rooms side by side within [`SAME`] of each other one floor, and
/// floors at heights apart meeting on the middle of the wall between them.
pub fn find(walls: &[WallPrint], points: &[[f64; 3]], elevation: f64) -> Vec<FloorFound> {
    let mut wall = wall_cells(walls);
    if wall.is_empty() {
        return Vec::new();
    }
    close(&mut wall, SHUT);
    // What lies outside, flooded in from round the walls' box; the rest of the box is closed in.
    let (mut lo, mut hi) = ((i64::MAX, i64::MAX), (i64::MIN, i64::MIN));
    for c in &wall {
        lo = (lo.0.min(c.0), lo.1.min(c.1));
        hi = (hi.0.max(c.0), hi.1.max(c.1));
    }
    let (lo, hi) = ((lo.0 - 1, lo.1 - 1), (hi.0 + 1, hi.1 + 1));
    if (hi.0 - lo.0 + 1).saturating_mul(hi.1 - lo.1 + 1) > MOST_GRID {
        return Vec::new();
    }
    let mut outside: HashSet<Cell> = HashSet::new();
    let mut stack = vec![lo];
    outside.insert(lo);
    while let Some(c) = stack.pop() {
        for q in [(c.0 + 1, c.1), (c.0 - 1, c.1), (c.0, c.1 + 1), (c.0, c.1 - 1)] {
            if q.0 < lo.0 || q.1 < lo.1 || q.0 > hi.0 || q.1 > hi.1 || wall.contains(&q) || outside.contains(&q) {
                continue;
            }
            outside.insert(q);
            stack.push(q);
        }
    }
    // The heights the points show over each cell.
    let mut over: HashMap<Cell, Vec<f64>> = HashMap::new();
    for q in points.iter().filter(|q| (q[2] - elevation).abs() <= NEAR_LEVEL) {
        over.entry(cell_of([q[0], q[1]])).or_default().push(q[2]);
    }
    // The walls' directions, longest first: what the outlines are laid along.
    let mut by_length: Vec<(f64, f64)> = walls
        .iter()
        .map(|w| {
            let (dx, dy) = (w.end[0] - w.start[0], w.end[1] - w.start[1]);
            (dx.hypot(dy), dy.atan2(dx).to_degrees().rem_euclid(90.0))
        })
        .filter(|(l, a)| l.is_finite() && a.is_finite())
        .collect();
    by_length.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut directions: Vec<f64> = Vec::new();
    for (_, a) in by_length {
        if directions.len() < 3 && directions.iter().all(|b| turn90(a, *b) > SNAP) {
            directions.push(a);
        }
    }
    // Each piece the walls and what they close in make.
    let mut seen_cells: HashSet<Cell> = HashSet::new();
    let mut keys: Vec<Cell> = (lo.0..=hi.0).flat_map(|x| (lo.1..=hi.1).map(move |y| (x, y))).filter(|c| !outside.contains(c)).collect();
    keys.sort_unstable();
    let mut out = Vec::new();
    for start in keys {
        if seen_cells.contains(&start) {
            continue;
        }
        let mut piece: HashSet<Cell> = HashSet::new();
        let mut stack = vec![start];
        seen_cells.insert(start);
        while let Some(c) = stack.pop() {
            piece.insert(c);
            for q in [(c.0 + 1, c.1), (c.0 - 1, c.1), (c.0, c.1 + 1), (c.0, c.1 - 1)] {
                if q.0 < lo.0 || q.1 < lo.1 || q.0 > hi.0 || q.1 > hi.1 || outside.contains(&q) || seen_cells.contains(&q) {
                    continue;
                }
                seen_cells.insert(q);
                stack.push(q);
            }
        }
        for (cells, height) in by_height(&piece, &wall, &over) {
            let inside: Vec<&Cell> = cells.iter().filter(|c| !wall.contains(c)).collect();
            if (inside.len() as f64) * CELL * CELL / 1e6 < LEAST {
                continue;
            }
            let plane = sloped(&inside, &over);
            let top = |c: &Cell| plane.as_ref().map_or(height, |p| p.at(middle_of(*c)));
            let shows = |c: &&&Cell| over.get(**c).is_some_and(|z| z.iter().any(|z| (z - top(c)).abs() <= BAND));
            let seen = inside.iter().filter(shows).count() as f64 / inside.len() as f64;
            if seen < SEEN {
                continue;
            }
            let Some(ring) = outer_loop(&cells) else { continue };
            // Laid along the walls' directions, simplified more where that crosses itself; else as it is simplified.
            let plain = simplify(&ring, TOLERANCE);
            let laid = [TOLERANCE, 2.0 * TOLERANCE, 4.0 * TOLERANCE]
                .into_iter()
                .filter(|_| !directions.is_empty())
                .map(|t| snapped(&simplify(&ring, t), &directions))
                .find(|r| simple(r));
            let boundary = match laid {
                Some(r) => r,
                None if simple(&plain) => plain,
                None => continue,
            };
            let area = super::roofs::signed_area(&boundary) / 1e6;
            let mut reasons = Vec::new();
            if seen < SURE_SEEN {
                reasons.push(format!("the scan shows a floor over {:.0}% of it", seen * 100.0));
            }
            // A slope's arrow along its rise, across the floor from its lowest to its highest; its height at the tail.
            let (height, slope) = match &plane {
                Some(p) => {
                    let g = p.gradient.0.hypot(p.gradient.1);
                    let d = (p.gradient.0 / g, p.gradient.1 / g);
                    let along = |q: &[f64; 2]| (q[0] - p.at_point[0]) * d.0 + (q[1] - p.at_point[1]) * d.1;
                    let (lo, hi) = boundary.iter().map(along).fold((f64::INFINITY, f64::NEG_INFINITY), |a, t| (a.0.min(t), a.1.max(t)));
                    let across: Vec<f64> = boundary.iter().map(|q| (q[1] - p.at_point[1]) * d.0 - (q[0] - p.at_point[0]) * d.1).collect();
                    let mid = (across.iter().copied().fold(f64::INFINITY, f64::min)
                        + across.iter().copied().fold(f64::NEG_INFINITY, f64::max))
                        / 2.0;
                    let point = |t: f64| [p.at_point[0] + d.0 * t - d.1 * mid, p.at_point[1] + d.1 * t + d.0 * mid];
                    let (tail, head) = (point(lo), point(hi));
                    (p.at(tail), Some((g.atan().to_degrees(), [tail, head])))
                }
                None => (height, None),
            };
            out.push(FloorFound { key: 0, boundary, area, height, slope, seen, confidence: (seen / SURE_SEEN).min(1.0), reasons });
        }
    }
    for (k, f) in out.iter_mut().enumerate() {
        f.key = k as u32 + 1;
    }
    out
}

/// A piece of the plan (`piece`: the walls in it, `wall`, and what they close in) split by the heights its rooms' floors
/// show (`over`): each part's cells (its rooms', and the walls' nearest them) and its height. A room's floor is the highest
/// surface many of its points lie at (so not the ceiling of the storey under it); rooms side by side within [`SAME`] are
/// one part; a room the scan shows no floor in, or a part under [`LEAST`], joins the part beside it nearest its height.
fn by_height(piece: &HashSet<Cell>, wall: &HashSet<Cell>, over: &HashMap<Cell, Vec<f64>>) -> Vec<(HashSet<Cell>, f64)> {
    let near4 = |c: Cell| [(c.0 + 1, c.1), (c.0 - 1, c.1), (c.0, c.1 + 1), (c.0, c.1 - 1)];
    // The rooms: what the walls close in, apart.
    let mut room_of: HashMap<Cell, usize> = HashMap::new();
    let mut rooms: Vec<Vec<Cell>> = Vec::new();
    let mut cells: Vec<Cell> = piece.iter().filter(|c| !wall.contains(c)).copied().collect();
    cells.sort_unstable();
    for start in cells {
        if room_of.contains_key(&start) {
            continue;
        }
        let k = rooms.len();
        let mut room = vec![start];
        room_of.insert(start, k);
        let mut i = 0;
        while i < room.len() {
            for q in near4(room[i]) {
                if piece.contains(&q) && !wall.contains(&q) && !room_of.contains_key(&q) {
                    room_of.insert(q, k);
                    room.push(q);
                }
            }
            i += 1;
        }
        rooms.push(room);
    }
    if rooms.is_empty() {
        return Vec::new();
    }
    // The walls' cells to the room nearest each, through the walls.
    let mut queue: std::collections::VecDeque<Cell> = std::collections::VecDeque::new();
    let mut owner: HashMap<Cell, usize> = room_of.clone();
    let mut seeds: Vec<(&Cell, &usize)> = room_of.iter().collect();
    seeds.sort_unstable();
    for (c, _) in seeds {
        queue.push_back(*c);
    }
    while let Some(c) = queue.pop_front() {
        let Some(&k) = owner.get(&c) else { continue };
        for q in near4(c) {
            if piece.contains(&q) && !owner.contains_key(&q) {
                owner.insert(q, k);
                queue.push_back(q);
            }
        }
    }
    // Each room's floor height, and the rooms side by side (their cells or their walls' touching).
    let heights: Vec<Option<(f64, usize)>> = rooms
        .iter()
        .map(|room| {
            let under: Vec<f64> = room.iter().filter_map(|c| over.get(c)).flatten().map(|z| -z).collect();
            (under.len() >= SHOWN_LEAST).then(|| super::ceilings::lowest_broad(&under).map(|h| (-h, under.len()))).flatten()
        })
        .collect();
    let mut beside: Vec<HashMap<usize, usize>> = vec![HashMap::new(); rooms.len()];
    for (c, a) in &owner {
        for q in near4(*c) {
            if let Some(b) = owner.get(&q).filter(|b| *b != a) {
                *beside[*a].entry(*b).or_default() += 1;
            }
        }
    }
    // Rooms seen side by side within SAME of each other together; then the others to the part beside them nearest.
    let mut part: Vec<usize> = (0..rooms.len()).collect();
    fn root(part: &mut [usize], mut i: usize) -> usize {
        while part[i] != i {
            part[i] = part[part[i]];
            i = part[i];
        }
        i
    }
    for a in 0..rooms.len() {
        for b in beside[a].keys().copied().collect::<Vec<_>>() {
            if let (Some((ha, _)), Some((hb, _))) = (heights[a], heights[b])
                && (ha - hb).abs() <= SAME
            {
                let (x, y) = (root(&mut part, a), root(&mut part, b));
                part[x.max(y)] = x.min(y);
            }
        }
    }
    // A part's height: its rooms' heights, weighted by the points that show them; its area.
    let part_height = |part: &mut Vec<usize>, heights: &[Option<(f64, usize)>]| -> HashMap<usize, (f64, usize)> {
        let mut sum: HashMap<usize, (f64, usize)> = HashMap::new();
        for (i, h) in heights.iter().enumerate() {
            if let Some((h, n)) = h {
                let r = root(part, i);
                let e = sum.entry(r).or_insert((0.0, 0));
                e.0 += h * *n as f64;
                e.1 += n;
            }
        }
        sum.into_iter().map(|(r, (s, n))| (r, (s / n.max(1) as f64, n))).collect()
    };
    let area = |part: &mut Vec<usize>| -> HashMap<usize, usize> {
        let mut a: HashMap<usize, usize> = HashMap::new();
        for (i, room) in rooms.iter().enumerate() {
            *a.entry(root(part, i)).or_default() += room.len();
        }
        a
    };
    // Rooms with no height, then parts too small, join the part beside them nearest their height (most border on a tie);
    // one with nothing seen beside it stays as it is.
    let mut stuck: HashSet<usize> = HashSet::new();
    for _ in 0..rooms.len() {
        let known = part_height(&mut part, &heights);
        let sizes = area(&mut part);
        let lone = (0..rooms.len()).map(|i| root(&mut part, i)).find(|r| {
            !stuck.contains(r) && (!known.contains_key(r) || (sizes.get(r).copied().unwrap_or(0) as f64) * CELL * CELL / 1e6 < LEAST)
        });
        let Some(r) = lone else { break };
        let own = known.get(&r).map(|h| h.0);
        // The parts beside the lone part's rooms, with how much border.
        let mut by: HashMap<usize, usize> = HashMap::new();
        for (a, near) in beside.iter().enumerate() {
            if root(&mut part, a) != r {
                continue;
            }
            for (&b, &n) in near {
                let rb = root(&mut part, b);
                if rb != r {
                    *by.entry(rb).or_default() += n;
                }
            }
        }
        let off = |p: &usize| own.map_or(0.0, |h| known.get(p).map_or(f64::INFINITY, |k| (k.0 - h).abs()));
        let target = by
            .iter()
            .filter(|(p, _)| known.contains_key(p))
            .min_by(|a, b| off(a.0).total_cmp(&off(b.0)).then(b.1.cmp(a.1)).then(a.0.cmp(b.0)))
            .map(|(p, _)| *p);
        match target {
            Some(t) => part[r] = t,
            None => {
                stuck.insert(r);
            }
        }
    }
    let known = part_height(&mut part, &heights);
    let mut out: HashMap<usize, HashSet<Cell>> = HashMap::new();
    for (c, k) in &owner {
        let r = root(&mut part, *k);
        if known.contains_key(&r) {
            out.entry(r).or_default().insert(*c);
        }
    }
    let mut out: Vec<(HashSet<Cell>, f64)> = out.into_iter().map(|(r, cells)| (cells, known[&r].0)).collect();
    out.sort_by(|a, b| a.1.total_cmp(&b.1).then(a.0.len().cmp(&b.0.len())));
    out
}

/// A floor's top as a plane: its height at a point and how much it rises per mm east and north.
#[derive(Clone, Debug)]
struct Plane {
    at_point: [f64; 2],
    height: f64,
    gradient: (f64, f64),
}

impl Plane {
    fn at(&self, q: [f64; 2]) -> f64 {
        self.height + self.gradient.0 * (q[0] - self.at_point[0]) + self.gradient.1 * (q[1] - self.at_point[1])
    }
}

fn middle_of(c: Cell) -> [f64; 2] {
    [(c.0 as f64 + 0.5) * CELL, (c.1 as f64 + 0.5) * CELL]
}

/// The top of a floor over `cells` as a plane, where it slopes: each cell's floor (the highest of its points' heights
/// together, [`SAME`] apart at most, holding a third of them, three at least), a plane fitted through them leaving out
/// what lies off it (furniture, the storey under it through a stair's well), refitted five times. A slope from 1 in 100
/// to 1 in 5 (`SLOPE_LEAST`, `SLOPE_MOST`), rising [`SAME`] at least across the floor, with most cells on it within
/// [`PLANE_FIT`]: an old floor uneven by a few mm, or one falling to a drain from all sides, is no slope.
fn sloped(cells: &[&Cell], over: &HashMap<Cell, Vec<f64>>) -> Option<Plane> {
    let mut tops: Vec<([f64; 2], f64)> = Vec::new();
    for c in cells {
        let Some(z) = over.get(*c) else { continue };
        let mut z = z.clone();
        z.sort_by(|a, b| b.total_cmp(a));
        let least = (z.len() / 3).max(3);
        let mut i = 0;
        while i < z.len() {
            let mut j = i + 1;
            while j < z.len() && z[j - 1] - z[j] <= SAME {
                j += 1;
            }
            if j - i >= least {
                let group = &z[i..j];
                tops.push((middle_of(**c), group[group.len() / 2]));
                break;
            }
            i = j;
        }
    }
    if tops.len() < SHOWN_LEAST {
        return None;
    }
    let n = tops.len() as f64;
    let at = tops.iter().fold([0.0, 0.0], |a, (q, _)| [a[0] + q[0] / n, a[1] + q[1] / n]);
    let median = |mut v: Vec<f64>| -> f64 {
        v.sort_by(f64::total_cmp);
        v.get(v.len() / 2).copied().unwrap_or(0.0)
    };
    let mid = median(tops.iter().map(|t| t.1).collect());
    let spread = median(tops.iter().map(|t| (t.1 - mid).abs()).collect());
    let mut keep: Vec<bool> = tops.iter().map(|t| (t.1 - mid).abs() <= (4.0 * spread).max(2.0 * SAME)).collect();
    let mut plane = Plane { at_point: at, height: mid, gradient: (0.0, 0.0) };
    for _ in 0..5 {
        // Least squares of z = h + a·dx + b·dy over what is kept.
        let (mut s, mut sx, mut sy, mut sxx, mut sxy, mut syy, mut sz, mut sxz, mut syz) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        for ((q, z), k) in tops.iter().zip(&keep) {
            if !k {
                continue;
            }
            let (x, y) = (q[0] - at[0], q[1] - at[1]);
            s += 1.0;
            sx += x;
            sy += y;
            sxx += x * x;
            sxy += x * y;
            syy += y * y;
            sz += z;
            sxz += x * z;
            syz += y * z;
        }
        if s < SHOWN_LEAST as f64 {
            return None;
        }
        // Centred on what is kept, the 2 by 2 for the gradient.
        let (mx, my, mz) = (sx / s, sy / s, sz / s);
        let (cxx, cxy, cyy, cxz, cyz) = (sxx / s - mx * mx, sxy / s - mx * my, syy / s - my * my, sxz / s - mx * mz, syz / s - my * mz);
        let det = cxx * cyy - cxy * cxy;
        if !(det.is_finite() && det > 1e-6) {
            return None;
        }
        let a = (cxz * cyy - cyz * cxy) / det;
        let b = (cyz * cxx - cxz * cxy) / det;
        plane = Plane { at_point: at, height: mz - a * mx - b * my, gradient: (a, b) };
        let off: Vec<f64> = tops.iter().map(|(q, z)| (z - plane.at(*q)).abs()).collect();
        let spread = median(off.clone());
        keep = off.iter().map(|o| *o <= (3.0 * 1.4826 * spread).max(PLANE_FIT)).collect();
    }
    let on: Vec<f64> = tops.iter().map(|(q, z)| (z - plane.at(*q)).abs()).collect();
    let fits = on.iter().filter(|o| **o <= PLANE_FIT).count() as f64 / n;
    let g = plane.gradient.0.hypot(plane.gradient.1);
    let (lo, hi) = tops.iter().map(|(q, _)| plane.at(*q)).fold((f64::INFINITY, f64::NEG_INFINITY), |a, z| (a.0.min(z), a.1.max(z)));
    (g.is_finite() && (SLOPE_LEAST..=SLOPE_MOST).contains(&g) && hi - lo >= SAME && fits >= PLANE_SHARE).then_some(plane)
}

/// The walls' cells: each cell whose middle lies within a wall, grown by half a cell.
pub(crate) fn wall_cells(walls: &[WallPrint]) -> HashSet<Cell> {
    let mut wall: HashSet<Cell> = HashSet::new();
    for w in walls {
        let (dx, dy) = (w.end[0] - w.start[0], w.end[1] - w.start[1]);
        let l = dx.hypot(dy);
        if !(l > 0.0 && w.thickness.is_finite() && w.thickness > 0.0) {
            continue;
        }
        let (d, n) = ([dx / l, dy / l], [-dy / l, dx / l]);
        let half = w.thickness / 2.0 + CELL / 2.0;
        let (x0, x1) = (w.start[0].min(w.end[0]) - half, w.start[0].max(w.end[0]) + half);
        let (y0, y1) = (w.start[1].min(w.end[1]) - half, w.start[1].max(w.end[1]) + half);
        let (c0, c1) = (cell_of([x0, y0]), cell_of([x1, y1]));
        if (c1.0 - c0.0 + 1).saturating_mul(c1.1 - c0.1 + 1) > MOST_GRID {
            continue;
        }
        for cx in c0.0..=c1.0 {
            for cy in c0.1..=c1.1 {
                let m = [(cx as f64 + 0.5) * CELL - w.start[0], (cy as f64 + 0.5) * CELL - w.start[1]];
                let (u, s) = (m[0] * d[0] + m[1] * d[1], m[0] * n[0] + m[1] * n[1]);
                if u >= -CELL / 2.0 && u <= l + CELL / 2.0 && s.abs() <= half {
                    wall.insert((cx, cy));
                }
            }
        }
    }
    wall
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wall(a: [f64; 2], b: [f64; 2]) -> WallPrint {
        WallPrint { id: 1, start: a, end: b, thickness: 300.0 }
    }

    /// The floor seen over `x0..x1` by `y0..y1` at 0, a point every 50 mm.
    fn seen(x0: f64, x1: f64, y0: f64, y1: f64) -> Vec<[f64; 3]> {
        seen_at(x0, x1, y0, y1, 0.0)
    }

    /// The floor seen over `x0..x1` by `y0..y1` at `z`, a point every 50 mm.
    fn seen_at(x0: f64, x1: f64, y0: f64, y1: f64, z: f64) -> Vec<[f64; 3]> {
        let mut out = Vec::new();
        let mut x = x0;
        while x < x1 {
            let mut y = y0;
            while y < y1 {
                out.push([x, y, z]);
                y += 50.0;
            }
            x += 50.0;
        }
        out
    }

    #[test]
    fn four_walls_with_a_door_gap_close_in_a_floor_outlined_along_their_outer_faces() {
        // A 10 by 6 m room, its axes; a 900 door's gap in the south wall.
        let walls = vec![
            wall([0.0, 0.0], [4000.0, 0.0]),
            wall([4900.0, 0.0], [10_000.0, 0.0]),
            wall([10_000.0, 0.0], [10_000.0, 6000.0]),
            wall([10_000.0, 6000.0], [0.0, 6000.0]),
            wall([0.0, 6000.0], [0.0, 0.0]),
        ];
        let found = find(&walls, &seen(200.0, 9800.0, 200.0, 5800.0), 0.0);
        assert_eq!(found.len(), 1, "{found:?}");
        let f = &found[0];
        let xs: Vec<f64> = f.boundary.iter().map(|q| q[0]).collect();
        let ys: Vec<f64> = f.boundary.iter().map(|q| q[1]).collect();
        let (x0, x1) = (xs.iter().copied().fold(f64::INFINITY, f64::min), xs.iter().copied().fold(f64::NEG_INFINITY, f64::max));
        let (y0, y1) = (ys.iter().copied().fold(f64::INFINITY, f64::min), ys.iter().copied().fold(f64::NEG_INFINITY, f64::max));
        assert!((x0 + 150.0).abs() <= 100.0 && (x1 - 10_150.0).abs() <= 100.0, "{:?}", f.boundary);
        assert!((y0 + 150.0).abs() <= 100.0 && (y1 - 6150.0).abs() <= 100.0, "{:?}", f.boundary);
        assert_eq!(f.boundary.len(), 4, "a rectangle: {:?}", f.boundary);
        assert!((f.area - 10.3 * 6.3).abs() < 2.0 && f.confidence >= 0.99, "{f:?}");
        assert!(f.slope.is_none(), "{f:?}");
    }

    #[test]
    fn what_the_walls_close_in_with_no_floor_seen_and_a_lone_wall_make_no_floor() {
        let mut walls = vec![
            wall([0.0, 0.0], [5000.0, 0.0]),
            wall([5000.0, 0.0], [5000.0, 5000.0]),
            wall([5000.0, 5000.0], [0.0, 5000.0]),
            wall([0.0, 5000.0], [0.0, 0.0]),
        ];
        walls.push(wall([20_000.0, 0.0], [26_000.0, 0.0]));
        // A floor seen outside, along the lone wall: the street.
        let found = find(&walls, &seen(19_000.0, 27_000.0, -3000.0, -200.0), 0.0);
        assert!(found.is_empty(), "{found:?}");
    }

    #[test]
    fn an_l_shaped_plan_is_one_floor_its_six_corners_kept() {
        let walls = vec![
            wall([0.0, 0.0], [10_000.0, 0.0]),
            wall([10_000.0, 0.0], [10_000.0, 4000.0]),
            wall([10_000.0, 4000.0], [4000.0, 4000.0]),
            wall([4000.0, 4000.0], [4000.0, 9000.0]),
            wall([4000.0, 9000.0], [0.0, 9000.0]),
            wall([0.0, 9000.0], [0.0, 0.0]),
            wall([4000.0, 0.0], [4000.0, 4000.0]),
        ];
        let mut pts = seen(200.0, 9800.0, 200.0, 3800.0);
        pts.extend(seen(200.0, 3800.0, 3800.0, 8800.0));
        let found = find(&walls, &pts, 0.0);
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].boundary.len(), 6, "{:?}", found[0].boundary);
    }

    /// Two rooms side by side, 5 by 4 m each, the wall between them on x 5000; the storey's walls round them.
    fn two_rooms() -> Vec<WallPrint> {
        vec![
            wall([0.0, 0.0], [10_000.0, 0.0]),
            wall([10_000.0, 0.0], [10_000.0, 4000.0]),
            wall([10_000.0, 4000.0], [0.0, 4000.0]),
            wall([0.0, 4000.0], [0.0, 0.0]),
            wall([5000.0, 0.0], [5000.0, 4000.0]),
        ]
    }

    #[test]
    fn rooms_at_heights_apart_have_a_floor_each_at_its_own_meeting_on_the_wall_between_them() {
        // The west room's floor at 0, the east's 150 up; the ceiling of the storey under both 300 down.
        let mut pts = seen_at(200.0, 4800.0, 200.0, 3800.0, 0.0);
        pts.extend(seen_at(5200.0, 9800.0, 200.0, 3800.0, 150.0));
        pts.extend(seen_at(200.0, 9800.0, 200.0, 3800.0, -280.0));
        let mut found = find(&two_rooms(), &pts, 0.0);
        assert_eq!(found.len(), 2, "{found:#?}");
        found.sort_by(|a, b| a.height.total_cmp(&b.height));
        assert!(found[0].height.abs() < 5.0 && (found[1].height - 150.0).abs() < 5.0, "{found:#?}");
        let xs = |f: &FloorFound| {
            let x: Vec<f64> = f.boundary.iter().map(|q| q[0]).collect();
            (x.iter().copied().fold(f64::INFINITY, f64::min), x.iter().copied().fold(f64::NEG_INFINITY, f64::max))
        };
        let (west, east) = (xs(&found[0]), xs(&found[1]));
        assert!((west.0 + 150.0).abs() <= 100.0 && (west.1 - 5000.0).abs() <= 100.0, "{west:?}");
        assert!((east.0 - 5000.0).abs() <= 100.0 && (east.1 - 10_150.0).abs() <= 100.0, "{east:?}");
        assert!(found.iter().all(|f| f.confidence >= 0.99), "{found:#?}");
    }

    #[test]
    fn a_floor_rising_four_in_a_hundred_is_sloped_along_its_rise_and_one_uneven_by_a_little_is_flat() {
        // The west room rises 4% eastward from 0 at x 0 (a ramp); the east room is flat, uneven by ±6 mm, at 300.
        let mut pts: Vec<[f64; 3]> = seen_at(200.0, 4800.0, 200.0, 3800.0, 0.0).into_iter().map(|q| [q[0], q[1], 0.04 * q[0]]).collect();
        pts.extend(
            seen_at(5200.0, 9800.0, 200.0, 3800.0, 0.0)
                .into_iter()
                .map(|q| [q[0], q[1], 300.0 + 6.0 * (q[0] / 170.0).sin() * (q[1] / 230.0).cos()]),
        );
        let mut found = find(&two_rooms(), &pts, 100.0);
        assert_eq!(found.len(), 2, "{found:#?}");
        found.sort_by(|a, b| a.boundary[0][0].total_cmp(&b.boundary[0][0]));
        let (ramp, flat) = (&found[0], &found[1]);
        let Some((slope, [tail, head])) = ramp.slope else { panic!("no slope: {ramp:#?}") };
        assert!((slope - 0.04f64.atan().to_degrees()).abs() < 0.1, "{slope}");
        assert!(head[0] - tail[0] > 3000.0 && (head[1] - tail[1]).abs() < 50.0, "{tail:?} {head:?}");
        assert!((ramp.height - 0.04 * tail[0]).abs() < 10.0, "{} at {tail:?}", ramp.height);
        assert!(ramp.confidence >= 0.99, "{ramp:#?}");
        assert!(flat.slope.is_none() && (flat.height - 300.0).abs() < 10.0, "{flat:#?}");
    }

    #[test]
    fn rooms_within_a_finish_of_each_other_and_a_room_not_scanned_are_one_floor() {
        // Tiles 20 mm over the boards next door: one floor; and with the east room not scanned at all, one floor too.
        let mut pts = seen_at(200.0, 4800.0, 200.0, 3800.0, 0.0);
        pts.extend(seen_at(5200.0, 9800.0, 200.0, 3800.0, 20.0));
        let found = find(&two_rooms(), &pts, 0.0);
        assert_eq!(found.len(), 1, "{found:#?}");
        assert!(found[0].height.abs() < 15.0, "{found:#?}");
        let found = find(&two_rooms(), &seen_at(200.0, 4800.0, 200.0, 3800.0, 0.0), 0.0);
        assert_eq!(found.len(), 1, "{found:#?}");
        assert!((found[0].area - 10.3 * 4.3).abs() < 2.0, "{found:#?}");
    }
}
