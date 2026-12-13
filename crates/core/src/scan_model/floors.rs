//! Floors found in a scan ([scan to model](../../../../docs/areas/scan-to-model.md#floors)): what each level's walls close
//! in, where the scan shows a floor at the level's height, outlined along the walls' outer faces.

use std::collections::HashSet;

use super::roofs::{Cell, ROOF_CELL as CELL, SNAP, close, outer_loop, simple, simplify, snapped, turn90};
use crate::ids::Id;
use crate::model::{Model, PointCloud};
use crate::progress::Progress;

/// How far over or under its floor's height a point may lie and be of it, mm.
pub const BAND: f64 = 60.0;
/// How far from its level a floor's height is looked for, mm: a level a little off the floor the scan shows.
pub const NEAR_LEVEL: f64 = 300.0;
/// The histogram's bins the floor's height is found by, mm.
const BIN: f64 = 10.0;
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
    /// Its area, m², and the share of what its walls close in the scan shows a floor over.
    pub area: f64,
    pub seen: f64,
    pub confidence: f64,
    pub reasons: Vec<String>,
}

/// The floor of the scan `pc` places on a level at `elevation`, read `spacing` mm apart, within the box round `walls`: its
/// height (the most points' within [`NEAR_LEVEL`] of the level, none where none lie there) and its points' places in plan.
pub fn floor_points(
    model: &Model,
    pc: &PointCloud,
    walls: &[WallPrint],
    elevation: f64,
    spacing: f64,
    progress: Option<&Progress>,
) -> Result<(Option<f64>, Vec<[f64; 2]>), String> {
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
        return Ok((None, Vec::new()));
    }
    let (from, to) = super::local_box(model, pc, lo, hi);
    let read = cloud.points_in(from, to, spacing, super::READ_MOST, progress)?;
    let place = model.cloud_place(pc);
    let near: Vec<[f64; 3]> =
        read.into_iter().map(place).filter(|q| q.iter().all(|v| v.is_finite()) && (q[2] - elevation).abs() <= NEAR_LEVEL).collect();
    let Some(height) = floor_height(&near, elevation) else { return Ok((None, Vec::new())) };
    Ok((Some(height), near.iter().filter(|q| (q[2] - height).abs() <= BAND).map(|q| [q[0], q[1]]).collect()))
}

/// The height most of `points` lie at, near `elevation`: the fullest of [`BIN`] mm bins, the nearest the level among
/// equals, refined to its points' mean.
fn floor_height(points: &[[f64; 3]], elevation: f64) -> Option<f64> {
    let bins = (2.0 * NEAR_LEVEL / BIN).ceil() as usize + 1;
    let mut count = vec![0usize; bins];
    for q in points {
        let b = ((q[2] - elevation + NEAR_LEVEL) / BIN).floor();
        if b >= 0.0 && (b as usize) < bins {
            count[b as usize] += 1;
        }
    }
    let middle = |b: usize| elevation - NEAR_LEVEL + (b as f64 + 0.5) * BIN;
    let best = (0..bins)
        .filter(|b| count[*b] > 0)
        .max_by(|a, b| count[*a].cmp(&count[*b]).then_with(|| (middle(*b) - elevation).abs().total_cmp(&(middle(*a) - elevation).abs())))?;
    let near: Vec<f64> = points.iter().map(|q| q[2]).filter(|z| (z - middle(best)).abs() <= BIN * 1.5).collect();
    (!near.is_empty()).then(|| near.iter().sum::<f64>() / near.len() as f64)
}

pub(crate) fn cell_of(p: [f64; 2]) -> Cell {
    ((p[0] / CELL).floor() as i64, (p[1] / CELL).floor() as i64)
}

/// The floors `walls` close in where `floor` (points in plan) shows one, numbered from 1.
pub fn find(walls: &[WallPrint], floor: &[[f64; 2]]) -> Vec<FloorFound> {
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
    let shown: HashSet<Cell> = floor.iter().map(|p| cell_of(*p)).collect();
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
        let inside: Vec<&Cell> = piece.iter().filter(|c| !wall.contains(c)).collect();
        if (inside.len() as f64) * CELL * CELL / 1e6 < LEAST {
            continue;
        }
        let seen = inside.iter().filter(|c| shown.contains(c)).count() as f64 / inside.len() as f64;
        if seen < SEEN {
            continue;
        }
        let Some(ring) = outer_loop(&piece) else { continue };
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
        out.push(FloorFound { key: 0, boundary, area, seen, confidence: (seen / SURE_SEEN).min(1.0), reasons });
    }
    for (k, f) in out.iter_mut().enumerate() {
        f.key = k as u32 + 1;
    }
    out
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

    /// The floor seen over `x0..x1` by `y0..y1`, a point every 50 mm.
    fn seen(x0: f64, x1: f64, y0: f64, y1: f64) -> Vec<[f64; 2]> {
        let mut out = Vec::new();
        let mut x = x0;
        while x < x1 {
            let mut y = y0;
            while y < y1 {
                out.push([x, y]);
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
        let found = find(&walls, &seen(200.0, 9800.0, 200.0, 5800.0));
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
        let found = find(&walls, &seen(19_000.0, 27_000.0, -3000.0, -200.0));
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
        let found = find(&walls, &pts);
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].boundary.len(), 6, "{:?}", found[0].boundary);
    }
}
