//! Ceilings found in a scan ([scan to model](../../../docs/areas/scan-to-model.md#ceilings)): each room a level's walls close
//! in, at the height the scan shows its ceiling over it, the lowest surface seen broadly there, so a suspended ceiling, not
//! the slab over it nor the next storey's floor.

use std::collections::{HashMap, HashSet, VecDeque};

use super::floors::{SHUT, WallPrint, cell_of, wall_cells};
use super::roofs::{Cell, ROOF_CELL as CELL, close, outer_loop, simple, simplify};
use crate::model::{Model, PointCloud};
use crate::progress::Progress;

/// The histogram's bins a ceiling's height is found by, mm.
const BIN: f64 = 10.0;
/// How far over or under its height a point may lie and be of a ceiling, mm.
const BAND: f64 = 40.0;
/// The lowest of the surfaces a room shows is its ceiling when it holds this share of the fullest's points at least.
const BROAD: f64 = 0.5;
/// The least share of a room the scan shows its ceiling over, and the share it is sure from.
const SEEN: f64 = 0.2;
const SURE_SEEN: f64 = 0.6;
/// The least room, m².
const LEAST: f64 = 2.0;
/// How far its outline's points may move as it is simplified, mm.
const TOLERANCE: f64 = 100.0;

/// A room's ceiling found: a point well inside the room, the ceiling's height, the room's area (m²), the share of it
/// the scan shows the ceiling over, how sure, why not more, and the room's outline (counterclockwise, mm).
#[derive(Clone, Debug)]
pub struct CeilingFound {
    pub key: u32,
    pub at: [f64; 2],
    pub height: f64,
    pub area: f64,
    pub seen: f64,
    pub confidence: f64,
    pub reasons: Vec<String>,
    pub outline: Vec<[f64; 2]>,
}

/// The points of the scan `pc` places between heights `lo` and `hi` (the model's), read `spacing` mm apart, within the
/// box round `walls`.
pub fn ceiling_points(
    model: &Model,
    pc: &PointCloud,
    walls: &[WallPrint],
    lo: f64,
    hi: f64,
    spacing: f64,
    progress: Option<&Progress>,
) -> Result<Vec<[f64; 3]>, String> {
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    let (mut min, mut max) = ([f64::INFINITY, f64::INFINITY, lo], [f64::NEG_INFINITY, f64::NEG_INFINITY, hi]);
    for w in walls {
        for q in [w.start, w.end] {
            for k in 0..2 {
                min[k] = min[k].min(q[k] - w.thickness);
                max[k] = max[k].max(q[k] + w.thickness);
            }
        }
    }
    if !(min[0] < max[0] && min[1] < max[1] && lo < hi) {
        return Ok(Vec::new());
    }
    let (from, to) = super::local_box(model, pc, min, max);
    let read = cloud.points_in(from, to, spacing, super::READ_MOST, progress)?;
    let place = model.cloud_place(pc);
    Ok(read.into_iter().map(place).filter(|q| q.iter().all(|v| v.is_finite()) && q[2] >= lo && q[2] <= hi).collect())
}

/// The ceilings of the rooms `walls` close in, where `points` show one, numbered from 1.
pub fn find(walls: &[WallPrint], points: &[[f64; 3]]) -> Vec<CeilingFound> {
    let mut wall = wall_cells(walls);
    if wall.is_empty() {
        return Vec::new();
    }
    close(&mut wall, SHUT);
    let (mut lo, mut hi) = ((i64::MAX, i64::MAX), (i64::MIN, i64::MIN));
    for c in &wall {
        lo = (lo.0.min(c.0), lo.1.min(c.1));
        hi = (hi.0.max(c.0), hi.1.max(c.1));
    }
    let (lo, hi) = ((lo.0 - 1, lo.1 - 1), (hi.0 + 1, hi.1 + 1));
    let inside = |c: &Cell| c.0 >= lo.0 && c.1 >= lo.1 && c.0 <= hi.0 && c.1 <= hi.1;
    // What lies outside, flooded in from round the walls' box.
    let mut outside: HashSet<Cell> = HashSet::from([lo]);
    let mut stack = vec![lo];
    while let Some(c) = stack.pop() {
        for q in [(c.0 + 1, c.1), (c.0 - 1, c.1), (c.0, c.1 + 1), (c.0, c.1 - 1)] {
            if inside(&q) && !wall.contains(&q) && outside.insert(q) {
                stack.push(q);
            }
        }
    }
    // The heights the points show over each cell.
    let mut over: HashMap<Cell, Vec<f64>> = HashMap::new();
    for q in points {
        over.entry(cell_of([q[0], q[1]])).or_default().push(q[2]);
    }
    let mut keys: Vec<Cell> =
        (lo.0..=hi.0).flat_map(|x| (lo.1..=hi.1).map(move |y| (x, y))).filter(|c| !outside.contains(c) && !wall.contains(c)).collect();
    keys.sort_unstable();
    let mut done: HashSet<Cell> = HashSet::new();
    let mut out = Vec::new();
    for start in keys {
        if !done.insert(start) {
            continue;
        }
        // The room: the cells between the walls joined to this one.
        let mut room: HashSet<Cell> = HashSet::from([start]);
        let mut stack = vec![start];
        while let Some(c) = stack.pop() {
            for q in [(c.0 + 1, c.1), (c.0 - 1, c.1), (c.0, c.1 + 1), (c.0, c.1 - 1)] {
                if inside(&q) && !outside.contains(&q) && !wall.contains(&q) && done.insert(q) {
                    room.insert(q);
                    stack.push(q);
                }
            }
        }
        let area = room.len() as f64 * CELL * CELL / 1e6;
        if area < LEAST {
            continue;
        }
        let heights: Vec<f64> = room.iter().filter_map(|c| over.get(c)).flatten().copied().collect();
        let Some(height) = lowest_broad(&heights) else { continue };
        let shown = room.iter().filter(|c| over.get(c).is_some_and(|z| z.iter().any(|z| (z - height).abs() <= BAND))).count();
        let seen = shown as f64 / room.len() as f64;
        if seen < SEEN {
            continue;
        }
        let Some(ring) = outer_loop(&room) else { continue };
        let outline = Some(simplify(&ring, TOLERANCE)).filter(|r| simple(r)).unwrap_or(ring);
        let mut reasons = Vec::new();
        if seen < SURE_SEEN {
            reasons.push(format!("the scan shows its ceiling over {:.0}% of it", seen * 100.0));
        }
        let confidence = (0.5 + 0.5 * (seen - SEEN) / (SURE_SEEN - SEEN)).clamp(0.0, 1.0);
        out.push(CeilingFound { key: 0, at: deepest(&room), height, area, seen, confidence, reasons, outline });
    }
    for (i, c) in out.iter_mut().enumerate() {
        c.key = i as u32 + 1;
    }
    out
}

/// The lowest height many of `heights` lie at: of [`BIN`] mm bins, the lowest holding [`BROAD`] of the fullest's at least,
/// refined to its points' mean.
pub(crate) fn lowest_broad(heights: &[f64]) -> Option<f64> {
    let low = heights.iter().copied().fold(f64::INFINITY, f64::min);
    let high = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if !(low.is_finite() && high.is_finite()) {
        return None;
    }
    let bins = ((high - low) / BIN).floor() as usize + 1;
    let mut count = vec![0usize; bins];
    for z in heights {
        if let Some(c) = count.get_mut(((z - low) / BIN).floor() as usize) {
            *c += 1;
        }
    }
    // Three bins together, as a surface's points straddle a bin's edge.
    let sum: Vec<usize> = (0..bins).map(|i| (i.saturating_sub(1)..(i + 2).min(bins)).map(|j| count[j]).sum()).collect();
    let most = sum.iter().copied().max()?;
    let first = (0..bins).find(|i| sum[*i] as f64 >= BROAD * most as f64)?;
    // The fullest bin round the first broad one.
    let best = (first.saturating_sub(1)..(first + 2).min(bins)).max_by_key(|i| (count[*i], std::cmp::Reverse(*i)))?;
    let middle = low + (best as f64 + 0.5) * BIN;
    let near: Vec<f64> = heights.iter().copied().filter(|z| (z - middle).abs() <= BIN * 1.5).collect();
    (!near.is_empty()).then(|| near.iter().sum::<f64>() / near.len() as f64)
}

/// The room's cell farthest from its edge, its middle: where a ceiling clicked into the room would be.
fn deepest(room: &HashSet<Cell>) -> [f64; 2] {
    let mut depth: HashMap<Cell, u32> = HashMap::new();
    let mut queue: VecDeque<Cell> = VecDeque::new();
    let mut cells: Vec<&Cell> = room.iter().collect();
    cells.sort_unstable();
    for c in &cells {
        if [(c.0 + 1, c.1), (c.0 - 1, c.1), (c.0, c.1 + 1), (c.0, c.1 - 1)].iter().any(|q| !room.contains(q)) {
            depth.insert(**c, 0);
            queue.push_back(**c);
        }
    }
    let mut last = cells.first().map_or((0, 0), |c| **c);
    while let Some(c) = queue.pop_front() {
        last = c;
        let d = depth.get(&c).copied().unwrap_or(0);
        for q in [(c.0 + 1, c.1), (c.0 - 1, c.1), (c.0, c.1 + 1), (c.0, c.1 - 1)] {
            if room.contains(&q) && !depth.contains_key(&q) {
                depth.insert(q, d + 1);
                queue.push_back(q);
            }
        }
    }
    [(last.0 as f64 + 0.5) * CELL, (last.1 as f64 + 0.5) * CELL]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wall(id: u64, start: [f64; 2], end: [f64; 2]) -> WallPrint {
        WallPrint { id, start, end, thickness: 200.0 }
    }

    /// Two rooms, 6 by 4 m and 4 by 4 m, side by side, their walls 200 thick on their axes.
    fn rooms() -> Vec<WallPrint> {
        vec![
            wall(1, [0.0, 0.0], [10_000.0, 0.0]),
            wall(2, [10_000.0, 0.0], [10_000.0, 4000.0]),
            wall(3, [10_000.0, 4000.0], [0.0, 4000.0]),
            wall(4, [0.0, 4000.0], [0.0, 0.0]),
            wall(5, [6000.0, 0.0], [6000.0, 4000.0]),
        ]
    }

    /// A ceiling at `z` over the box, a point every 50 mm.
    fn sheet(x0: f64, x1: f64, z: f64) -> Vec<[f64; 3]> {
        let mut out = Vec::new();
        let mut x = x0;
        while x <= x1 {
            let mut y = 100.0;
            while y <= 3900.0 {
                out.push([x, y, z]);
                y += 50.0;
            }
            x += 50.0;
        }
        out
    }

    #[test]
    fn each_room_gets_its_own_ceiling_at_its_own_height_a_suspended_one_under_the_slab() {
        // The big room: the slab's underside at 2800. The small one: a suspended ceiling at 2500 under the slab at 2800,
        // seen between its panels too, and the next storey's floor over both at 3050.
        let mut points = sheet(100.0, 5900.0, 2800.0);
        points.extend(sheet(6100.0, 9900.0, 2500.0));
        points.extend(sheet(6100.0, 9900.0, 2800.0).into_iter().step_by(4));
        points.extend(sheet(100.0, 9900.0, 3050.0));
        let found = find(&rooms(), &points);
        assert_eq!(found.len(), 2, "{found:#?}");
        let big = found.iter().find(|c| c.at[0] < 6000.0).unwrap();
        let small = found.iter().find(|c| c.at[0] > 6000.0).unwrap();
        assert!((big.height - 2800.0).abs() < 5.0, "{big:?}");
        assert!((small.height - 2500.0).abs() < 5.0, "{small:?}");
        assert!((big.area - 22.0).abs() < 3.0 && (small.area - 14.0).abs() < 3.0, "{big:?} {small:?}");
        assert!(big.at[0] > 1500.0 && big.at[0] < 4500.0 && big.at[1] > 1000.0 && big.at[1] < 3000.0, "{big:?}");
        assert!(big.confidence >= 0.9, "{big:?}");
    }

    #[test]
    fn a_room_whose_ceiling_the_scan_barely_shows_gets_none() {
        let points: Vec<[f64; 3]> = sheet(100.0, 900.0, 2800.0);
        let found = find(&rooms(), &points);
        assert!(found.is_empty(), "{found:#?}");
    }
}
