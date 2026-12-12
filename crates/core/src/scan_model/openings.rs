//! Doors and windows found in a scan ([scan to model](../../../../docs/areas/scan-to-model.md#openings)): the points along
//! each wall of the model, rastered over its face, and the gaps in them both faces agree on.

use std::collections::HashMap;

use crate::ids::Id;
use crate::model::{Model, PointCloud};
use crate::progress::Progress;

/// The raster's cells over a wall's face, mm.
const CELL: f64 = 100.0;
/// How far off a face a point may lie and still be of it, mm.
const NEAR: f64 = 80.0;
/// A cell is solid holding this share of the face's usual cell, at least one point.
const SOLID: f64 = 0.2;
/// A face is seen where this share of its cells holds points.
const SEEN: f64 = 0.3;
/// The least width and height of an opening, and the most width, mm.
const LEAST: f64 = 450.0;
const WIDEST: f64 = 6000.0;
/// An opening wider than this is less sure, mm.
const WIDE: f64 = 2500.0;
/// A door is this tall at least, mm; a gap reaching the floor less tall is something stood before the wall.
const DOOR: f64 = 1700.0;
/// A gap whose bottom lies this near the wall's base reaches the floor, mm.
const FLOOR: f64 = 150.0;
/// The least share of its box a gap fills: an opening is a rectangle.
const FILL: f64 = 0.75;
/// An edge is where this share of the points near it lie within [`FRONT_DEPTH`] of it, and this many at least.
const FRONT: f64 = 0.15;
const FRONT_LEAST: usize = 5;
const FRONT_DEPTH: f64 = 30.0;
/// A run of solid cells this many thin or less stands in an opening (a transom, a mullion).
const THIN: usize = 1;
/// The rows and the columns, inward from the gap's box, whose points find its edges, as a share of its size.
const MIDDLE: f64 = 0.2;

/// A straight wall of the model, as it is measured.
#[derive(Clone, Debug)]
pub struct WallFace {
    pub id: Id,
    pub start: [f64; 2],
    pub end: [f64; 2],
    pub thickness: f64,
    /// Its base and top, mm.
    pub base: f64,
    pub top: f64,
    /// What the doors and windows in it already take along it, from its start, mm.
    pub taken: Vec<(f64, f64)>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Door,
    Window,
}

/// An opening found in a wall.
#[derive(Clone, Debug)]
pub struct OpeningFound {
    pub key: u32,
    pub wall: Id,
    pub kind: Kind,
    /// Its middle along the wall from its start, its width and height, and its sill over the wall's base, mm.
    pub offset: f64,
    pub width: f64,
    pub height: f64,
    pub sill: f64,
    /// Its middle in plan.
    pub at: [f64; 2],
    pub confidence: f64,
    pub reasons: Vec<String>,
}

/// The openings the scan `pc` places, read `spacing` mm apart, shows in `walls`.
pub fn openings(
    model: &Model,
    pc: &PointCloud,
    walls: &[WallFace],
    spacing: f64,
    progress: Option<&Progress>,
) -> Result<Vec<OpeningFound>, String> {
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    if walls.is_empty() {
        return Ok(Vec::new());
    }
    // The box round the walls, in the scan's own coordinates.
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for w in walls {
        for q in [w.start, w.end] {
            for (k, v) in [q[0], q[1]].into_iter().enumerate() {
                lo[k] = lo[k].min(v - w.thickness - NEAR);
                hi[k] = hi[k].max(v + w.thickness + NEAR);
            }
        }
        lo[2] = lo[2].min(w.base);
        hi[2] = hi[2].max(w.top);
    }
    let (from, to) = local_box(model, pc, lo, hi);
    if let Some(p) = progress {
        p.stage("Reading the scan", 0);
    }
    let read = cloud.points_in(from, to, spacing, super::READ_MOST, progress)?;
    let place = model.cloud_place(pc);
    let points: Vec<[f64; 3]> = read.into_iter().map(place).filter(|q| q.iter().all(|v| v.is_finite())).collect();
    if let Some(p) = progress {
        p.stage("Finding openings", 0);
    }
    Ok(find(&points, walls))
}

/// The box in the scan's own coordinates round the model's box `lo`–`hi`.
fn local_box(model: &Model, pc: &PointCloud, lo: [f64; 3], hi: [f64; 3]) -> ([f64; 3], [f64; 3]) {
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

/// The openings `points` show in `walls`, numbered from 1.
pub(crate) fn find(points: &[[f64; 3]], walls: &[WallFace]) -> Vec<OpeningFound> {
    // The points by plan cells a metre wide.
    const PLAN: f64 = 1000.0;
    let mut by: HashMap<(i64, i64), Vec<u32>> = HashMap::new();
    for (i, p) in points.iter().enumerate() {
        by.entry(((p[0] / PLAN).floor() as i64, (p[1] / PLAN).floor() as i64)).or_default().push(i as u32);
    }
    let mut out = Vec::new();
    for w in walls {
        let (dx, dy) = (w.end[0] - w.start[0], w.end[1] - w.start[1]);
        let length = dx.hypot(dy);
        let height = w.top - w.base;
        if !(length >= 2.0 * LEAST && height >= LEAST && w.thickness.is_finite()) {
            continue;
        }
        let (d, n) = ([dx / length, dy / length], [-dy / length, dx / length]);
        let half = w.thickness / 2.0;
        let reach = half + NEAR;
        // Its points: along it, across it, up it, and which face (0 the side the normal leaves, 1 the other).
        let mut mine: Vec<(f64, f64, f64)> = Vec::new();
        let (x0, x1) = (w.start[0].min(w.end[0]) - reach, w.start[0].max(w.end[0]) + reach);
        let (y0, y1) = (w.start[1].min(w.end[1]) - reach, w.start[1].max(w.end[1]) + reach);
        for cx in (x0 / PLAN).floor() as i64..=(x1 / PLAN).floor() as i64 {
            for cy in (y0 / PLAN).floor() as i64..=(y1 / PLAN).floor() as i64 {
                for &i in by.get(&(cx, cy)).into_iter().flatten() {
                    let Some(p) = points.get(i as usize) else { continue };
                    let (rx, ry) = (p[0] - w.start[0], p[1] - w.start[1]);
                    let (u, s, v) = (rx * d[0] + ry * d[1], rx * n[0] + ry * n[1], p[2] - w.base);
                    if (0.0..=length).contains(&u) && (0.0..=height).contains(&v) && s.abs() <= reach {
                        mine.push((u, s, v));
                    }
                }
            }
        }
        out.extend(in_wall(w, &mine, length, height, half));
    }
    for (k, o) in out.iter_mut().enumerate() {
        o.key = k as u32 + 1;
    }
    out
}

/// The openings in wall `w` from its points `mine` (along, across, up).
fn in_wall(w: &WallFace, mine: &[(f64, f64, f64)], length: f64, height: f64, half: f64) -> Vec<OpeningFound> {
    let cols = (length / CELL).ceil() as usize;
    let rows = (height / CELL).ceil() as usize;
    if cols < 3 || rows < 3 || cols.saturating_mul(rows) > 4_000_000 {
        return Vec::new();
    }
    // Each face's count per cell: a point within NEAR of a face is of it.
    let mut faces = [vec![0u32; cols * rows], vec![0u32; cols * rows]];
    let at = |u: f64, v: f64| ((v / CELL) as usize).min(rows - 1) * cols + ((u / CELL) as usize).min(cols - 1);
    for &(u, s, v) in mine {
        for (f, side) in [(0, half), (1, -half)] {
            if (s - side).abs() <= NEAR {
                faces[f][at(u, v)] += 1;
            }
        }
    }
    // A face seen, and its usual cell.
    let mut seen = [false; 2];
    let mut usual = [0u32; 2];
    for f in 0..2 {
        let mut full: Vec<u32> = faces[f].iter().copied().filter(|c| *c > 0).collect();
        seen[f] = full.len() as f64 >= SEEN * (cols * rows) as f64;
        full.sort_unstable();
        usual[f] = full.get(full.len() / 2).copied().unwrap_or(0);
    }
    if !seen[0] && !seen[1] {
        return Vec::new();
    }
    // Solid where a face seen holds enough there.
    let solid: Vec<bool> =
        (0..cols * rows).map(|i| (0..2).any(|f| seen[f] && f64::from(faces[f][i]) >= (SOLID * f64::from(usual[f])).max(1.0))).collect();
    // A run of solid cells one cell thin, across or up (a transom, a mullion, a blind's slat), stands in an opening: the gaps
    // either side are one.
    let run = |i: usize, step: isize, count: usize, along: &dyn Fn(usize) -> usize| -> usize {
        let mut n = 1;
        for dir in [-1isize, 1] {
            let mut j = i as isize;
            loop {
                let k = j + dir * step;
                if k < 0 || k as usize >= cols * rows || along(k as usize) != along(i) || !solid[k as usize] {
                    break;
                }
                n += 1;
                j = k;
                if n > count {
                    return n;
                }
            }
        }
        n
    };
    let row_of = |i: usize| i / cols;
    let col_of = |i: usize| i % cols;
    let solid: Vec<bool> =
        (0..cols * rows).map(|i| solid[i] && run(i, 1, THIN, &row_of) > THIN && run(i, cols as isize, THIN, &col_of) > THIN).collect();
    // The gaps, joined side to side.
    let mut group = vec![usize::MAX; cols * rows];
    let mut out = Vec::new();
    for start in 0..cols * rows {
        if solid[start] || group[start] != usize::MAX {
            continue;
        }
        let g = start;
        group[start] = g;
        let mut stack = vec![start];
        let mut cells = 0usize;
        let (mut c0, mut c1, mut r0, mut r1) = (usize::MAX, 0, usize::MAX, 0);
        while let Some(i) = stack.pop() {
            cells += 1;
            let (r, c) = (i / cols, i % cols);
            (c0, c1, r0, r1) = (c0.min(c), c1.max(c), r0.min(r), r1.max(r));
            let mut near = Vec::with_capacity(4);
            if c > 0 {
                near.push(i - 1);
            }
            if c + 1 < cols {
                near.push(i + 1);
            }
            if r > 0 {
                near.push(i - cols);
            }
            if r + 1 < rows {
                near.push(i + cols);
            }
            for j in near {
                if !solid[j] && group[j] == usize::MAX {
                    group[j] = g;
                    stack.push(j);
                }
            }
        }
        // Not at the wall's ends nor its top, and a rectangle.
        if c0 == 0 || c1 + 1 == cols || r1 + 1 == rows {
            continue;
        }
        let boxed = (c1 - c0 + 1) * (r1 - r0 + 1);
        let fill = cells as f64 / boxed as f64;
        if fill < FILL {
            continue;
        }
        let (u0, u1) = (c0 as f64 * CELL, (c1 + 1) as f64 * CELL);
        let (v0, v1) = (r0 as f64 * CELL, ((r1 + 1) as f64 * CELL).min(height));
        let Some(edges) = edges(mine, half, (u0, u1), (v0, v1), r0 == 0) else { continue };
        let (left, right, bottom, top) = edges;
        let (width, tall) = (right - left, top - bottom);
        if !(LEAST..=WIDEST).contains(&width) || tall < LEAST {
            continue;
        }
        let kind = if bottom <= FLOOR { Kind::Door } else { Kind::Window };
        if kind == Kind::Door && tall < DOOR {
            continue;
        }
        let middle = (left + right) / 2.0;
        if w.taken.iter().any(|t| t.0 < right && t.1 > left) {
            continue;
        }
        let mut reasons = Vec::new();
        let mut confidence: f64 = 1.0;
        if !(seen[0] && seen[1]) {
            confidence -= 0.3;
            reasons.push("one face of the wall seen: something stood before it would look the same".to_string());
        }
        if fill < 0.9 {
            confidence -= 0.2;
            reasons.push(format!("the gap fills {:.0}% of its rectangle", fill * 100.0));
        }
        if width > WIDE {
            confidence -= 0.3;
            reasons.push("wider than a door or a window: a passage, or a part the scan didn't reach".to_string());
        }
        if kind == Kind::Door && top >= height - CELL {
            confidence -= 0.2;
            reasons.push("it reaches the wall's top".to_string());
        }
        let (dx, dy) = (w.end[0] - w.start[0], w.end[1] - w.start[1]);
        let k = middle / length;
        out.push(OpeningFound {
            key: 0,
            wall: w.id,
            kind,
            offset: middle,
            width,
            height: tall,
            sill: if kind == Kind::Door { 0.0 } else { bottom },
            at: [w.start[0] + dx * k, w.start[1] + dy * k],
            confidence: confidence.clamp(0.0, 1.0),
            reasons,
        });
    }
    out
}

/// The edges of a gap whose cells lie across `u` and up `v`: in the row of cells round it, the front of the wall's points
/// nearest it (its faces and its reveals, dense: what stands inside it, a frame, glass or a blind, is sparse), looked for
/// along its middle rows and columns. Its bottom is the wall's base where it reaches the floor.
fn edges(mine: &[(f64, f64, f64)], half: f64, u: (f64, f64), v: (f64, f64), floor: bool) -> Option<(f64, f64, f64, f64)> {
    let (wu, wv) = ((u.1 - u.0) * MIDDLE, (v.1 - v.0) * MIDDLE);
    let (mut left, mut right, mut bottom, mut top) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for &(pu, s, pv) in mine {
        if s.abs() > half + NEAR {
            continue;
        }
        if pv > v.0 + wv && pv < v.1 - wv {
            if pu >= u.0 - CELL && pu < u.0 + CELL {
                left.push(pu);
            }
            if pu > u.1 - CELL && pu <= u.1 + CELL {
                right.push(-pu);
            }
        }
        if pu > u.0 + wu && pu < u.1 - wu {
            if pv >= v.0 - CELL && pv < v.0 + CELL {
                bottom.push(pv);
            }
            if pv > v.1 - CELL && pv <= v.1 + CELL {
                top.push(-pv);
            }
        }
    }
    let left = front(&mut left).unwrap_or(u.0);
    let right = front(&mut right).map_or(u.1, |x| -x);
    let bottom = if floor { 0.0 } else { front(&mut bottom).unwrap_or(v.0).max(0.0) };
    let top = front(&mut top).map_or(v.1, |x| -x);
    (right > left && top > bottom).then_some((left, right, bottom, top))
}

/// The front of `values`, from the highest down: the first lying with a dense share of them ([`FRONT`]) within [`FRONT_DEPTH`]
/// under it, and of those the middle one.
fn front(values: &mut [f64]) -> Option<f64> {
    values.sort_by(|a, b| b.total_cmp(a));
    let need = ((values.len() as f64 * FRONT).ceil() as usize).max(FRONT_LEAST);
    let mut end = 0;
    for (k, x) in values.iter().enumerate() {
        end = end.max(k);
        while end < values.len() && values[end] >= x - FRONT_DEPTH {
            end += 1;
        }
        if end - k >= need {
            return values.get((k + end) / 2).copied();
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wall 6 m long along x, 300 thick, 2.8 m tall, its two faces scanned every 20 mm but where `holes` (along, up: from,
    /// to) are; and anything else in `more`.
    /// A hole's span along the wall and up it, mm.
    type Hole = ((f64, f64), (f64, f64));

    fn scanned(holes: &[Hole], faces: [bool; 2]) -> Vec<[f64; 3]> {
        let mut out = Vec::new();
        for i in 0..=300 {
            for j in 0..=140 {
                let (u, v) = (f64::from(i) * 20.0, f64::from(j) * 20.0);
                if holes.iter().any(|((a, b), (c, d))| u > *a && u < *b && v > *c && v < *d) {
                    continue;
                }
                for (f, y) in [(0, 150.0), (1, -150.0)] {
                    if faces[f] {
                        out.push([u, y, v]);
                    }
                }
            }
        }
        // The reveals: across the wall at each hole's sides, top and bottom.
        for ((a, b), (c, d)) in holes {
            for k in 0..=15 {
                let y = -150.0 + f64::from(k) * 20.0;
                let mut v = *c;
                while v <= *d {
                    out.push([*a, y, v]);
                    out.push([*b, y, v]);
                    v += 20.0;
                }
                let mut u = *a;
                while u <= *b {
                    if *c > 0.0 {
                        out.push([u, y, *c]);
                    }
                    out.push([u, y, *d]);
                    u += 20.0;
                }
            }
        }
        out
    }

    fn wall() -> WallFace {
        WallFace { id: 7, start: [0.0, 0.0], end: [6000.0, 0.0], thickness: 300.0, base: 0.0, top: 2800.0, taken: Vec::new() }
    }

    #[test]
    fn a_gap_to_the_floor_is_a_door_one_with_a_sill_a_window_each_its_size_to_a_few_mm() {
        let points = scanned(&[((1000.0, 1900.0), (-50.0, 2100.0)), ((3000.0, 4500.0), (900.0, 2400.0))], [true, true]);
        let found = find(&points, &[wall()]);
        assert_eq!(found.len(), 2, "{found:#?}");
        let door = found.iter().find(|o| o.kind == Kind::Door).unwrap();
        let window = found.iter().find(|o| o.kind == Kind::Window).unwrap();
        assert!((door.width - 900.0).abs() <= 25.0 && (door.height - 2100.0).abs() <= 25.0, "{door:?}");
        assert!((door.offset - 1450.0).abs() <= 15.0 && door.sill == 0.0 && door.wall == 7, "{door:?}");
        assert!((window.width - 1500.0).abs() <= 25.0 && (window.height - 1500.0).abs() <= 25.0, "{window:?}");
        assert!((window.sill - 900.0).abs() <= 25.0 && (window.offset - 3750.0).abs() <= 15.0, "{window:?}");
        assert!(door.confidence >= 0.8 && window.confidence >= 0.8, "{found:?}");
        assert_eq!((door.at[1], window.at[1]), (0.0, 0.0));
    }

    #[test]
    fn a_low_gap_to_the_floor_a_small_one_a_gap_at_the_wall_s_end_and_where_a_door_stands_already_are_no_openings() {
        let points = scanned(
            &[
                ((500.0, 1500.0), (-50.0, 900.0)),    // a cabinet's shadow: too low for a door
                ((2000.0, 2200.0), (1200.0, 1400.0)), // too small
                ((5600.0, 6100.0), (500.0, 2000.0)),  // at the end
                ((3000.0, 3900.0), (-50.0, 2100.0)),  // a door already there
            ],
            [true, true],
        );
        let mut w = wall();
        w.taken = vec![(3000.0, 3900.0)];
        let found = find(&points, &[w]);
        assert!(found.is_empty(), "{found:#?}");
    }

    #[test]
    fn what_stands_in_a_window_its_glass_and_a_transom_is_no_edge_of_it() {
        let mut points = scanned(&[((2000.0, 3200.0), (800.0, 2000.0))], [true, true]);
        // Glass, sparse, in the wall's middle; and a transom across it at 1.6 m, on its outer face.
        for i in 0..6 {
            for j in 0..6 {
                points.push([2050.0 + f64::from(i) * 200.0, 0.0, 850.0 + f64::from(j) * 200.0]);
            }
        }
        for i in 0..60 {
            points.push([2000.0 + f64::from(i) * 20.0, 150.0, 1600.0]);
        }
        let found = find(&points, &[wall()]);
        assert_eq!(found.len(), 1, "{found:#?}");
        let o = &found[0];
        assert!((o.width - 1200.0).abs() <= 25.0 && (o.height - 1200.0).abs() <= 25.0 && (o.sill - 800.0).abs() <= 25.0, "{o:?}");
    }

    #[test]
    fn a_wall_seen_from_one_side_still_shows_its_window_but_less_sure() {
        let points = scanned(&[((2000.0, 3200.0), (800.0, 2000.0))], [true, false]);
        let found = find(&points, &[wall()]);
        assert_eq!(found.len(), 1, "{found:#?}");
        assert!(found[0].kind == Kind::Window && found[0].confidence < 0.8 && !found[0].reasons.is_empty(), "{:?}", found[0]);
    }
}
