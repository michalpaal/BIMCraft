//! Stairs found in a scan ([scan to model](../../../docs/areas/scan-to-model.md#stairs)): the level surfaces between two
//! storeys' floors, each as small as a tread or a landing, that climb from one to the next by equal risers; laid out as the
//! Stair command lays a stair out (its first riser's middle, its direction, width, riser and going, and its landings with
//! their turns), and the well the scan shows open in the floor over it.

use std::collections::{HashMap, HashSet};

use crate::geom::P2;

/// The cells the surfaces are found in, mm.
const CELL: f64 = 100.0;
/// How thick a level surface's points lie, mm.
const LAYER: f64 = 30.0;
/// A surface's points spread over its cell at least this share of the cell (the smaller standard deviation of their
/// places): a wall's or a riser's points, on a line, don't.
const SPREAD: f64 = 0.1;
/// Two neighbouring cells' surfaces within this of each other are one surface, mm.
const MERGE: f64 = 25.0;
/// A riser's least and greatest height, and how far each of a stair's may stand off their median, mm.
const RISER_LEAST: f64 = 100.0;
const RISER_MOST: f64 = 230.0;
const RISER_SLACK: f64 = 25.0;
/// A tread's or a landing's least and greatest area, m².
const TREAD_LEAST: f64 = 0.06;
const PATCH_MOST: f64 = 8.0;
/// A landing is this many times a tread's area at least.
const LANDING: f64 = 1.8;
/// The fewest treads a stair is found by.
const FEWEST: usize = 4;
/// How far apart, in cells, two surfaces may lie and be a step apart: a tread's front cell holds its riser's points too.
const REACH: i64 = 2;

type Cell = (i64, i64);

fn cell_of(x: f64, y: f64) -> Cell {
    ((x / CELL).floor() as i64, (y / CELL).floor() as i64)
}

fn middle(c: Cell) -> P2 {
    P2((c.0 as f64 + 0.5) * CELL, (c.1 as f64 + 0.5) * CELL)
}

/// A stair found: laid out as the Stair command takes it, from `base` (the lower floor's height) to `top`.
#[derive(Clone, Debug)]
pub struct StairFound {
    pub key: u32,
    /// Its first riser's middle, and the direction it climbs in, degrees from east.
    pub start: [f64; 2],
    pub angle: f64,
    pub width: f64,
    /// The floors' heights where it starts and ends, as the scan shows them there (the levels' where it shows none).
    pub bottom: f64,
    pub top: f64,
    /// The risers it climbs by, each `riser` high (the floors' heights apart over their number), and its treads' going.
    pub risers: u32,
    pub riser: f64,
    pub tread: f64,
    /// Its landings: after how many risers each is, and how the next flight turns (0, ±90, ±180, left positive).
    pub landings: Vec<(u32, f64)>,
    /// The treads and landings the scan shows of it.
    pub seen: usize,
    /// The well the scan shows open over it in the upper floor, counterclockwise, mm.
    pub well: Option<Vec<[f64; 2]>>,
    /// Its surfaces' outline in plan: the box round them along its first flight.
    pub outline: Vec<[f64; 2]>,
    pub confidence: f64,
    pub reasons: Vec<String>,
}

/// A level surface: its cells, its height and the middle of its cells.
#[derive(Clone, Debug)]
struct Patch {
    cells: Vec<Cell>,
    height: f64,
    centre: P2,
}

impl Patch {
    fn area(&self) -> f64 {
        self.cells.len() as f64 * CELL * CELL / 1e6
    }
}

/// The heights of the level surfaces in each cell `points` show, read about `spacing` mm apart: the layers [`LAYER`] thick
/// holding enough points spread over the cell, fullest first.
fn surfaces(points: &[[f64; 3]], spacing: f64) -> HashMap<Cell, Vec<f64>> {
    let mut by: HashMap<Cell, Vec<[f64; 3]>> = HashMap::new();
    for q in points {
        by.entry(cell_of(q[0], q[1])).or_default().push(*q);
    }
    let least = (0.4 * (CELL / spacing.max(1.0)).powi(2)).round().max(4.0) as usize;
    let mut out = HashMap::new();
    for (c, mut qs) in by {
        qs.sort_by(|a, b| a[2].total_cmp(&b[2]));
        let mut used = vec![false; qs.len()];
        let mut found = Vec::new();
        for _ in 0..6 {
            // The fullest layer of what is left.
            let mut best: Option<(usize, usize, usize)> = None;
            let mut j = 0;
            for i in 0..qs.len() {
                j = j.max(i);
                while j < qs.len() && qs[j][2] - qs[i][2] <= LAYER {
                    j += 1;
                }
                let n = (i..j).filter(|k| !used[*k]).count();
                if best.is_none_or(|b| n > b.2) {
                    best = Some((i, j, n));
                }
            }
            let Some((i, j, n)) = best.filter(|b| b.2 >= least) else { break };
            let layer: Vec<[f64; 3]> = (i..j).filter(|k| !used[*k]).map(|k| qs[k]).collect();
            for u in used.iter_mut().take(j).skip(i) {
                *u = true;
            }
            if spread(&layer) >= SPREAD * CELL {
                found.push(layer.iter().map(|q| q[2]).sum::<f64>() / n as f64);
            }
        }
        if !found.is_empty() {
            out.insert(c, found);
        }
    }
    out
}

/// The smaller standard deviation of the points' places in plan: how far they spread across the narrower way.
fn spread(layer: &[[f64; 3]]) -> f64 {
    let n = layer.len() as f64;
    if n < 2.0 {
        return 0.0;
    }
    let (mx, my) = (layer.iter().map(|q| q[0]).sum::<f64>() / n, layer.iter().map(|q| q[1]).sum::<f64>() / n);
    let (mut a, mut b, mut c) = (0.0, 0.0, 0.0);
    for q in layer {
        let (dx, dy) = (q[0] - mx, q[1] - my);
        a += dx * dx;
        b += dx * dy;
        c += dy * dy;
    }
    let (a, b, c) = (a / n, b / n, c / n);
    let least = (a + c) / 2.0 - (((a - c) / 2.0).powi(2) + b * b).sqrt();
    least.max(0.0).sqrt()
}

/// The surfaces joined into patches: neighbouring cells' within [`MERGE`] of each other.
fn patches(surfaces: &HashMap<Cell, Vec<f64>>) -> Vec<Patch> {
    let mut items: Vec<(Cell, f64)> = surfaces.iter().flat_map(|(c, hs)| hs.iter().map(move |h| (*c, *h))).collect();
    items.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let mut at: HashMap<Cell, Vec<usize>> = HashMap::new();
    for (i, (c, _)) in items.iter().enumerate() {
        at.entry(*c).or_default().push(i);
    }
    let mut parent: Vec<usize> = (0..items.len()).collect();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    for (i, (c, h)) in items.iter().enumerate() {
        for q in [(c.0 + 1, c.1), (c.0, c.1 + 1)] {
            for &j in at.get(&q).into_iter().flatten() {
                if (items[j].1 - h).abs() <= MERGE {
                    let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                    if a != b {
                        parent[a.max(b)] = a.min(b);
                    }
                }
            }
        }
    }
    let mut groups: HashMap<usize, Vec<usize>> = HashMap::new();
    for i in 0..items.len() {
        let r = root(&mut parent, i);
        groups.entry(r).or_default().push(i);
    }
    let mut out: Vec<Patch> = groups
        .into_values()
        .map(|members| {
            let n = members.len() as f64;
            let height = members.iter().map(|i| items[*i].1).sum::<f64>() / n;
            let mut cells: Vec<Cell> = members.iter().map(|i| items[*i].0).collect();
            cells.sort_unstable();
            cells.dedup();
            let m = cells.len() as f64;
            let centre = cells.iter().fold(P2(0.0, 0.0), |a, c| {
                let p = middle(*c);
                P2(a.0 + p.0 / m, a.1 + p.1 / m)
            });
            Patch { cells, height, centre }
        })
        .collect();
    out.sort_by(|a, b| a.height.total_cmp(&b.height).then(a.cells.cmp(&b.cells)));
    out
}

/// Whether two patches a riser apart can be steps of one stair: one big enough to be a landing, or their middles no
/// farther apart than [`STEP_MOST`].
fn near(a: &Patch, b: &Patch) -> bool {
    a.area() > LANDING_LEAST || b.area() > LANDING_LEAST || a.centre.dist(b.centre) <= STEP_MOST
}

/// A surface at a chain's end under this share of a tread's area is a stray one.
const STRAY: f64 = 0.5;

/// How far a stair's floors may stand off its levels, mm, and how far from its ends they are looked for.
pub const OFF_LEVEL: f64 = 400.0;
const FLOOR_REACH: f64 = 800.0;

/// How far apart two treads' middles may lie, mm, and the least area of a landing a flight may reach from farther, m².
const STEP_MOST: f64 = 700.0;
const LANDING_LEAST: f64 = 0.8;

/// The stairs `points` show between a level at `base` and the next at `top` (heights, mm), read about `spacing` mm apart,
/// numbered from 1: each from the floor the scan shows where it starts to the one where it ends, which may stand off the
/// levels (a storey in parts at different heights), up to [`OFF_LEVEL`].
pub fn find(points: &[[f64; 3]], base: f64, top: f64, spacing: f64) -> Vec<StairFound> {
    if !(base.is_finite() && top.is_finite() && top - base >= 2.0 * RISER_LEAST) {
        return Vec::new();
    }
    let between: Vec<[f64; 3]> = points.iter().copied().filter(|q| q[2] > base + RISER_LEAST / 2.0 && q[2] < top + OFF_LEVEL).collect();
    let mut all = patches(&surfaces(&between, spacing));
    all.retain(|p| p.area() >= TREAD_LEAST && p.area() <= PATCH_MOST);
    // Each cell's patches, and which patches lie a step apart.
    let mut by_cell: HashMap<Cell, Vec<usize>> = HashMap::new();
    for (i, p) in all.iter().enumerate() {
        for c in &p.cells {
            by_cell.entry(*c).or_default().push(i);
        }
    }
    let mut steps: Vec<HashSet<usize>> = vec![HashSet::new(); all.len()];
    for (i, p) in all.iter().enumerate() {
        for c in &p.cells {
            for dx in -REACH..=REACH {
                for dy in -REACH..=REACH {
                    for &j in by_cell.get(&(c.0 + dx, c.1 + dy)).into_iter().flatten() {
                        let dz = all[j].height - p.height;
                        if (RISER_LEAST..=RISER_MOST).contains(&dz) {
                            steps[i].insert(j);
                        }
                    }
                }
            }
        }
    }
    let mut used = vec![false; all.len()];
    let mut out = Vec::new();
    loop {
        // The chain climbing by equal risers, of the patches left: for each riser a stair may have, the longest climbing
        // by it; of those, the one scored best.
        let mut found: Option<(usize, f64, Vec<usize>)> = None;
        let mut riser = RISER_LEAST;
        while riser <= RISER_MOST {
            let mut best: Vec<(usize, f64, Option<usize>)> = vec![(1, 0.0, None); all.len()];
            for i in 0..all.len() {
                if used[i] {
                    continue;
                }
                for &j in &steps[i] {
                    let off = (all[j].height - all[i].height) - riser;
                    if used[j] || off.abs() > RISER_SLACK || !near(&all[i], &all[j]) {
                        continue;
                    }
                    let (n, e) = (best[i].0 + 1, best[i].1 + off * off);
                    if n > best[j].0 || (n == best[j].0 && e < best[j].1) {
                        best[j] = (n, e, Some(i));
                    }
                }
            }
            // Patches are in order of height, so a patch's chain is complete before it extends another.
            if let Some(last) = (0..all.len())
                .filter(|i| !used[*i])
                .max_by(|a, b| best[*a].0.cmp(&best[*b].0).then(best[*b].1.total_cmp(&best[*a].1)).then(b.cmp(a)))
            {
                let mut chain = vec![last];
                while let Some(prev) = best[chain[chain.len() - 1]].2 {
                    chain.push(prev);
                }
                // Scored by its patches, less as its risers differ from their middle: a riser that lets a patch or two
                // more in by taking steps of every height is no better.
                let mut dz: Vec<f64> = chain.windows(2).map(|w| all[w[0]].height - all[w[1]].height).collect();
                let middle = super::median_of(&mut dz).unwrap_or(riser);
                let rms = (dz.iter().map(|d| (d - middle).powi(2)).sum::<f64>() / dz.len().max(1) as f64).sqrt();
                let score = chain.len() as f64 * (1.0 - (rms / RISER_SLACK).powi(2)).max(0.0);
                if found.as_ref().is_none_or(|f| score > f.1) {
                    found = Some((chain.len(), score, chain));
                }
            }
            riser += 5.0;
        }
        let Some((n, _, mut chain)) = found else { break };
        if n < FEWEST {
            break;
        }
        chain.reverse();
        for i in &chain {
            used[*i] = true;
        }
        let mut picked: Vec<Patch> = chain.iter().map(|i| all[*i].clone()).collect();
        // A surface as big as a landing near the upper level is the floor the stair reaches: it ends there.
        let reached = picked.iter().position(|p| p.area() >= LANDING_LEAST && p.height >= top - OFF_LEVEL);
        let floor = reached.map(|i| picked[i].height);
        picked.truncate(reached.unwrap_or(picked.len()));
        // A surface at either end much smaller than a tread is a stray one a riser off (a sill, a box), no step of it.
        let mut areas: Vec<f64> = picked.iter().map(Patch::area).collect();
        let usual = super::median_of(&mut areas).unwrap_or(0.0);
        while picked.first().is_some_and(|p| p.area() < STRAY * usual) {
            picked.remove(0);
        }
        while picked.last().is_some_and(|p| p.area() < STRAY * usual) {
            picked.pop();
        }
        if picked.len() < FEWEST {
            continue;
        }
        let Some(mut laid) = lay_out(&picked, base, top, floor, points) else { continue };
        // Laid out, the chain is grown at its ends by a tread where the next one down or up would be (a stray surface
        // may have taken its place in the search).
        let (d, going) = (P2(laid.angle.to_radians().cos(), laid.angle.to_radians().sin()), laid.tread);
        let mut dz: Vec<f64> = picked.windows(2).map(|w| w[1].height - w[0].height).collect();
        let riser = super::median_of(&mut dz).unwrap_or(laid.riser);
        let mut grew = false;
        for up in [false, true] {
            while let Some(end) = (if up { picked.last() } else { picked.first() }).cloned() {
                let sign = if up { 1.0 } else { -1.0 };
                let (h, at) = (end.height + sign * riser, P2(end.centre.0 + sign * d.0 * going, end.centre.1 + sign * d.1 * going));
                let next = (0..all.len()).find(|j| {
                    let p = &all[*j];
                    !used[*j]
                        && (p.height - h).abs() <= RISER_SLACK
                        && p.centre.dist(at) <= 0.6 * going
                        && p.area() >= STRAY * usual
                        && p.area() < LANDING * usual
                        && floor.is_none_or(|f| p.height < f - riser / 2.0)
                        && p.height > base + RISER_LEAST / 2.0
                });
                let Some(j) = next else { break };
                used[j] = true;
                grew = true;
                if up {
                    picked.push(all[j].clone());
                } else {
                    picked.insert(0, all[j].clone());
                }
            }
        }
        if grew {
            match lay_out(&picked, base, top, floor, points) {
                Some(again) => laid = again,
                None => continue,
            }
        }
        out.push(laid);
    }
    for (k, s) in out.iter_mut().enumerate() {
        s.key = k as u32 + 1;
    }
    out
}

/// The fullest height of `points` within [`FLOOR_REACH`] of `at` in plan and between `lo` and `hi`: a floor beside a
/// stair's end.
fn floor_near(points: &[[f64; 3]], at: P2, lo: f64, hi: f64) -> Option<f64> {
    let near: Vec<f64> = points.iter().filter(|q| q[2] > lo && q[2] < hi && P2(q[0], q[1]).dist(at) <= FLOOR_REACH).map(|q| q[2]).collect();
    let mut count: HashMap<i64, usize> = HashMap::new();
    for z in &near {
        *count.entry((z / LAYER).floor() as i64).or_default() += 1;
    }
    let (bin, n) = count
        .keys()
        .map(|k| (*k, (0..2).map(|d| count.get(&(k + d)).copied().unwrap_or(0)).sum::<usize>()))
        .max_by(|a, b| a.1.cmp(&b.1).then(b.0.cmp(&a.0)))?;
    if n < 20 {
        return None;
    }
    let (from, to) = (bin as f64 * LAYER, (bin + 2) as f64 * LAYER);
    let on: Vec<f64> = near.into_iter().filter(|z| *z >= from && *z < to).collect();
    (!on.is_empty()).then(|| on.iter().sum::<f64>() / on.len() as f64)
}

/// A chain of patches, lowest first, laid out as a stair between levels at `base` and `top`, from the floors `points`
/// show by its ends (the upper one at `floor` where the chain reached it).
fn lay_out(chain: &[Patch], base: f64, top: f64, floor: Option<f64>, points: &[[f64; 3]]) -> Option<StairFound> {
    let mut dz: Vec<f64> = chain.windows(2).map(|w| w[1].height - w[0].height).collect();
    let measured = super::median_of(&mut dz)?;
    // The floors by its ends: under its lowest surface, over its highest, a riser or two away.
    let (first, last) = (chain.first()?, chain.last()?);
    let bottom = floor_near(points, first.centre, first.height - 2.5 * measured, first.height - 0.5 * measured)
        .filter(|h| (h - base).abs() <= OFF_LEVEL)
        .unwrap_or(base);
    let top = floor
        .or_else(|| floor_near(points, last.centre, last.height + 0.5 * measured, last.height + 2.5 * measured))
        .filter(|h| (h - top).abs() <= OFF_LEVEL)
        .unwrap_or(top);
    let upper: HashSet<Cell> = points.iter().filter(|q| (q[2] - top).abs() <= LAYER).map(|q| cell_of(q[0], q[1])).collect();
    let base = bottom;
    let risers = ((top - base) / measured).round().max(2.0) as u32;
    let riser = (top - base) / f64::from(risers);
    let at = |h: f64| ((h - base) / riser).round() as i64;
    // Treads, and landings: a patch as big as several treads.
    let mut areas: Vec<f64> = chain.iter().map(Patch::area).collect();
    let tread_area = super::median_of(&mut areas)?;
    let landing: Vec<bool> = chain.iter().map(|p| p.area() > LANDING * tread_area).collect();
    // Leading landings are no part of what can be laid out from the first riser.
    let first = landing.iter().position(|l| !l)?;
    let chain = &chain[first..];
    let landing = &landing[first..];
    // The flights: runs of treads between landings.
    let mut flights: Vec<Vec<&Patch>> = vec![Vec::new()];
    let mut pads: Vec<&Patch> = Vec::new();
    for (p, l) in chain.iter().zip(landing) {
        if *l {
            pads.push(p);
            flights.push(Vec::new());
        } else if let Some(f) = flights.last_mut() {
            f.push(p);
        }
    }
    // A landing last of all is the floor's edge, not a landing.
    while flights.last().is_some_and(Vec::is_empty) {
        flights.pop();
        pads.pop();
    }
    // Each flight's direction and going: its treads' middles fitted against how many risers up each is (so one stray
    // middle, or a tread missed, moves it little), or from the landing before to its one tread.
    let mut dirs: Vec<P2> = Vec::new();
    let mut goings: Vec<f64> = Vec::new();
    for (k, f) in flights.iter().enumerate() {
        let d = match f.as_slice() {
            [a, _, ..] => {
                let steps: Vec<f64> = f.iter().map(|p| ((p.height - a.height) / measured).round()).collect();
                let n = f.len() as f64;
                let mean = steps.iter().sum::<f64>() / n;
                let (cx, cy) = (f.iter().map(|p| p.centre.0).sum::<f64>() / n, f.iter().map(|p| p.centre.1).sum::<f64>() / n);
                let var: f64 = steps.iter().map(|i| (i - mean).powi(2)).sum();
                if var <= 0.0 {
                    return None;
                }
                let slope = P2(
                    f.iter().zip(&steps).map(|(p, i)| (i - mean) * (p.centre.0 - cx)).sum::<f64>() / var,
                    f.iter().zip(&steps).map(|(p, i)| (i - mean) * (p.centre.1 - cy)).sum::<f64>() / var,
                );
                goings.push(slope.length());
                slope.unit()
            }
            [a] => {
                let pad = k.checked_sub(1).and_then(|i| pads.get(i))?;
                P2(a.centre.0 - pad.centre.0, a.centre.1 - pad.centre.1).unit()
            }
            [] => return None,
        };
        if !(d.0.is_finite() && d.1.is_finite()) {
            return None;
        }
        dirs.push(d);
    }
    let going = super::median_of(&mut goings)?;
    let d0 = *dirs.first()?;
    let n0 = d0.perp();
    // Its width: each tread's cells across its flight.
    let mut widths: Vec<f64> = flights
        .iter()
        .zip(&dirs)
        .flat_map(|(f, d)| {
            let n = d.perp();
            f.iter().map(move |p| {
                let across = p.cells.iter().map(|c| middle(*c).dot(n));
                let (lo, hi) = across.fold((f64::INFINITY, f64::NEG_INFINITY), |a, v| (a.0.min(v), a.1.max(v)));
                hi - lo + CELL
            })
        })
        .collect();
    let width = super::median_of(&mut widths)?;
    // The first riser: half a going before the first tread's middle, and a going more for each tread the scan missed.
    let lowest = flights.first()?.first()?;
    let missed = (at(lowest.height) - 1).max(0) as f64;
    let start = P2(lowest.centre.0 - d0.0 * going * (0.5 + missed), lowest.centre.1 - d0.1 * going * (0.5 + missed));
    // The landings: after as many risers as they stand high, the next flight turned as it is.
    let mut landings = Vec::new();
    for (k, pad) in pads.iter().enumerate() {
        let (Some(before), Some(after)) = (dirs.get(k), dirs.get(k + 1)) else { break };
        let a = before.cross(*after).atan2(before.dot(*after)).to_degrees();
        let turn = if a.abs() < 45.0 {
            0.0
        } else if a.abs() <= 135.0 {
            90.0f64.copysign(a)
        } else {
            // Back beside it: to the side the next flight stands on.
            let (Some(last), Some(next)) = (flights[k].last(), flights[k + 1].first()) else { break };
            let side = before.cross(P2(next.centre.0 - last.centre.0, next.centre.1 - last.centre.1));
            180.0f64.copysign(side)
        };
        landings.push((at(pad.height).max(1) as u32, turn));
    }
    // Its outline: the box round its surfaces along the first flight.
    let cells: Vec<Cell> = chain.iter().flat_map(|p| p.cells.iter().copied()).collect();
    let (mut u0, mut u1, mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for c in &cells {
        let m = middle(*c);
        let (u, v) = (m.dot(d0), m.dot(n0));
        (u0, u1, v0, v1) = (u0.min(u - CELL / 2.0), u1.max(u + CELL / 2.0), v0.min(v - CELL / 2.0), v1.max(v + CELL / 2.0));
    }
    u0 = u0.min(start.dot(d0));
    let corner = |u: f64, v: f64| [d0.0 * u + n0.0 * v, d0.1 * u + n0.1 * v];
    let outline = vec![corner(u0, v0), corner(u1, v0), corner(u1, v1), corner(u0, v1)];
    let well = well(&outline, &upper);
    // How sure: the treads seen of those it has, and how alike its risers are.
    let treads_due = (risers as usize).saturating_sub(1 + landings.len()).max(1);
    let seen = chain.len();
    let share = (chain.iter().zip(landing).filter(|(_, l)| !**l).count() as f64 / treads_due as f64).min(1.0);
    let mut reasons = Vec::new();
    if share < 0.6 {
        reasons.push(format!("the scan shows {:.0}% of its treads", share * 100.0));
    }
    if (measured - riser).abs() > 10.0 {
        reasons.push(format!("its risers measure {measured:.0} mm, the floors {riser:.0} mm apart a riser"));
    }
    if well.is_none() {
        reasons.push("no well seen open over it".to_string());
    }
    let confidence = (0.3 + 0.7 * share - 0.15 * reasons.len().saturating_sub(usize::from(share < 0.6)) as f64).clamp(0.0, 1.0);
    Some(StairFound {
        key: 0,
        start: [start.0, start.1],
        angle: d0.1.atan2(d0.0).to_degrees(),
        width,
        bottom,
        top,
        risers,
        riser,
        tread: going,
        landings,
        seen,
        well,
        outline,
        confidence,
        reasons,
    })
}

/// The well over a stair's `outline` (four corners along its first flight): the part of the box no floor is seen over,
/// as a box along it, where the floor is seen round it; none where the floor over it shows nowhere near.
fn well(outline: &[[f64; 2]], upper: &HashSet<Cell>) -> Option<Vec<[f64; 2]>> {
    let [a, b, _, d] = outline else { return None };
    let (o, du, dv) = (P2(a[0], a[1]), P2(b[0] - a[0], b[1] - a[1]), P2(d[0] - a[0], d[1] - a[1]));
    let (lu, lv) = (du.length(), dv.length());
    if !(lu > CELL && lv > CELL) {
        return None;
    }
    let (u, v) = (du.unit(), dv.unit());
    // Samples a cell apart over the box and round it a metre wide: whether the floor shows at each.
    let at = |s: f64, t: f64| upper.contains(&cell_of(o.0 + u.0 * s + v.0 * t, o.1 + u.1 * s + v.1 * t));
    let ring = 1000.0;
    let (mut round, mut round_seen) = (0usize, 0usize);
    let mut s = -ring;
    while s <= lu + ring {
        let mut t = -ring;
        while t <= lv + ring {
            if s < 0.0 || s > lu || t < 0.0 || t > lv {
                round += 1;
                round_seen += usize::from(at(s, t));
            }
            t += CELL;
        }
        s += CELL;
    }
    if round_seen * 5 < round {
        return None;
    }
    // The slices across it and along it mostly open.
    let slices = |len: f64, other: f64, open: &dyn Fn(f64, f64) -> bool| -> Option<(f64, f64)> {
        let mut first: Option<f64> = None;
        let mut last = 0.0;
        let mut s = CELL / 2.0;
        while s < len {
            let (mut n, mut gone) = (0, 0);
            let mut t = CELL / 2.0;
            while t < other {
                n += 1;
                gone += usize::from(open(s, t));
                t += CELL;
            }
            if gone * 2 > n {
                first.get_or_insert(s - CELL / 2.0);
                last = s + CELL / 2.0;
            }
            s += CELL;
        }
        first.map(|f| (f, last.min(len)))
    };
    let (s0, s1) = slices(lu, lv, &|s, t| !at(s, t))?;
    let (t0, t1) = slices(lv, s1 - s0, &|t, s| !at(s0 + s, t))?;
    if (s1 - s0) * (t1 - t0) < 0.5e6 {
        return None;
    }
    let corner = |s: f64, t: f64| [o.0 + u.0 * s + v.0 * t, o.1 + u.1 * s + v.1 * t];
    let mut ring = vec![corner(s0, t0), corner(s1, t0), corner(s1, t1), corner(s0, t1)];
    if super::roofs::signed_area(&ring) < 0.0 {
        ring.reverse();
    }
    Some(ring)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A level surface's points from `(x0, y0)` to `(x1, y1)` at `z`, `step` apart.
    fn sheet(out: &mut Vec<[f64; 3]>, x0: f64, y0: f64, x1: f64, y1: f64, z: f64, step: f64) {
        let mut x = x0;
        while x <= x1 {
            let mut y = y0;
            while y <= y1 {
                out.push([x, y, z]);
                y += step;
            }
            x += step;
        }
    }

    /// A riser's points across x from `y0` to `y1`, `z0` to `z1` high.
    fn riser(out: &mut Vec<[f64; 3]>, x: f64, y0: f64, y1: f64, z0: f64, z1: f64, step: f64) {
        let mut y = y0;
        while y <= y1 {
            let mut z = z0;
            while z <= z1 {
                out.push([x, y, z]);
                z += step;
            }
            y += step;
        }
    }

    /// A straight stair climbing east from x 1000 between y 0 and 1000: 16 risers of 175 to 2800, treads 280; the floors
    /// round it, the upper open over the stair's upper half; and a table 750 high and a chair 450 high beside it.
    fn straight(step: f64) -> Vec<[f64; 3]> {
        let mut p = Vec::new();
        sheet(&mut p, -2000.0, -2000.0, 7000.0, 3000.0, 0.0, step);
        for k in 1..16 {
            let x0 = 1000.0 + f64::from(k - 1) * 280.0;
            riser(&mut p, x0, 0.0, 1000.0, f64::from(k - 1) * 175.0, f64::from(k) * 175.0, step);
            sheet(&mut p, x0 + 10.0, 10.0, x0 + 270.0, 990.0, f64::from(k) * 175.0, step);
        }
        // The upper floor, open from x 2400 to 5200 over the stair.
        sheet(&mut p, -2000.0, -2000.0, 2400.0, 3000.0, 2800.0, step);
        sheet(&mut p, 5200.0, -2000.0, 7000.0, 3000.0, 2800.0, step);
        sheet(&mut p, 2400.0, 1000.0, 5200.0, 3000.0, 2800.0, step);
        sheet(&mut p, 2400.0, -2000.0, 5200.0, 0.0, 2800.0, step);
        sheet(&mut p, 1000.0, 1800.0, 2200.0, 2600.0, 750.0, step);
        sheet(&mut p, 2400.0, 2000.0, 2800.0, 2400.0, 450.0, step);
        p
    }

    #[test]
    fn a_straight_stair_is_laid_out_from_its_treads_its_well_open_over_it_and_the_furniture_beside_it_is_none() {
        let found = find(&straight(25.0), 0.0, 2800.0, 25.0);
        assert_eq!(found.len(), 1, "{found:#?}");
        let s = &found[0];
        assert_eq!(s.risers, 16, "{s:?}");
        assert!((s.riser - 175.0).abs() < 1.0 && (s.tread - 280.0).abs() < 15.0, "{s:?}");
        assert!(s.angle.abs() < 2.0, "{s:?}");
        assert!((s.start[0] - 1000.0).abs() < 40.0 && (s.start[1] - 500.0).abs() < 40.0, "{s:?}");
        assert!((s.width - 1000.0).abs() < 120.0, "{s:?}");
        assert!(s.landings.is_empty(), "{s:?}");
        let w = s.well.as_ref().unwrap();
        let xs: Vec<f64> = w.iter().map(|q| q[0]).collect();
        let (lo, hi) = (xs.iter().copied().fold(f64::INFINITY, f64::min), xs.iter().copied().fold(f64::NEG_INFINITY, f64::max));
        assert!((lo - 2400.0).abs() < 150.0 && hi > 5000.0, "{w:?}");
        assert!(s.confidence >= 0.8, "{s:?}");
    }

    #[test]
    fn a_stair_turning_back_at_a_landing_has_it_after_its_risers_and_turns_to_the_side_its_second_flight_stands() {
        // Up east 8 risers of 175 from x 0 between y 0 and 1000, a landing 1000 deep at 1400, then back west between y 1100
        // and 2100 (on its left) up to 2800.
        let step = 25.0;
        let mut p = Vec::new();
        sheet(&mut p, -3000.0, -1000.0, 4000.0, 3000.0, 0.0, step);
        for k in 1..8 {
            let x0 = f64::from(k - 1) * 280.0;
            sheet(&mut p, x0 + 10.0, 10.0, x0 + 270.0, 990.0, f64::from(k) * 175.0, step);
        }
        sheet(&mut p, 1960.0 + 10.0, 10.0, 2960.0, 2090.0, 1400.0, step);
        for k in 9..16 {
            let x1 = 1960.0 - f64::from(k - 8) * 280.0;
            sheet(&mut p, x1 + 10.0, 1110.0, x1 + 270.0, 2090.0, f64::from(k) * 175.0, step);
        }
        let found = find(&p, 0.0, 2800.0, step);
        assert_eq!(found.len(), 1, "{found:#?}");
        let s = &found[0];
        assert_eq!(s.risers, 16, "{s:?}");
        assert_eq!(s.landings, vec![(8, 180.0)], "{s:?}");
        assert!(s.angle.abs() < 2.0 && (s.start[0] - 0.0).abs() < 40.0, "{s:?}");
    }

    #[test]
    fn a_stair_reaching_a_floor_off_its_level_climbs_to_the_floor_it_reaches_not_to_the_level() {
        // The level over it at 2900; the floor the stair reaches, round its top, at 2800, as a storey in parts would have it.
        let found = find(&straight(25.0), 0.0, 2900.0, 25.0);
        assert_eq!(found.len(), 1, "{found:#?}");
        let s = &found[0];
        assert!((s.top - 2800.0).abs() < 5.0 && s.bottom.abs() < 5.0, "{s:?}");
        assert_eq!(s.risers, 16, "{s:?}");
        assert!(s.well.is_some(), "{s:?}");
    }

    #[test]
    fn furniture_and_a_floor_alone_are_no_stair() {
        let mut p = Vec::new();
        sheet(&mut p, 0.0, 0.0, 5000.0, 4000.0, 0.0, 25.0);
        sheet(&mut p, 500.0, 500.0, 1700.0, 1300.0, 750.0, 25.0);
        sheet(&mut p, 2000.0, 500.0, 2400.0, 900.0, 450.0, 25.0);
        sheet(&mut p, 3000.0, 500.0, 3600.0, 1100.0, 900.0, 25.0);
        sheet(&mut p, 3000.0, 1200.0, 3600.0, 1800.0, 1100.0, 25.0);
        sheet(&mut p, 0.0, 0.0, 5000.0, 4000.0, 2800.0, 25.0);
        assert!(find(&p, 0.0, 2800.0, 25.0).is_empty());
    }
}
