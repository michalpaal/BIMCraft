//! Slanted walls in a scan: an attic's lining rising from its knee walls to its ceiling under the roof, a face that leans
//! between 15° and 60° from upright and hangs over the room. Its points are grouped by their normal and how far their plane
//! lies, refitted as one plane and split where they are apart; each piece that ends under the storey's top is a wall leaning
//! toward the room (Revit's Cross-Section Slanted), its inner face's line at its foot. One that runs on up past the storey's top
//! is the roof's underside, which `scan_roofs` proposes.

use std::collections::HashMap;

use super::{READ_MOST, SPACING, THICKNESS, WallFound};
use crate::cloud::fit;
use crate::model::{Model, PointCloud};
use crate::progress::Progress;

/// How far a slanted face leans from upright, degrees: less is a wall's upright face, more a ramp's or a ceiling's.
const LEAN: (f64, f64) = (15.0, 60.0);
/// A point's neighbours lie on a flat face: the curvature of their spread at most this.
const FLAT: f32 = 0.03;
/// A region grows to the points this near a point of it, mm, whose normals lie within `NEAR` degrees of its, each on the
/// other's tangent plane within `TANGENT` mm.
const NEIGHBOUR: f64 = 120.0;
const NEAR: f64 = 10.0;
const TANGENT: f64 = 25.0;
/// A slanted wall rises this much at least, mm, and is this long at least along its foot.
const RISE: f64 = 500.0;
const LENGTH: f64 = 1500.0;
/// The points a piece holds at least.
const POINTS: usize = 200;
/// How far over the storey's top a lining may reach, mm: past it, it runs on up as the roof's underside.
const OVER_TOP: f64 = 300.0;
/// A lining's ceiling: level points (their normals' upright part at least `CEILING_LEVEL`) within `CAP.0` mm of its top's
/// height, from its top edge to `CAP.1` mm on into the room, as many as `CAP_ROWS` rows of points along it.
const CEILING_LEVEL: f64 = 0.95;
const CAP: (f64, f64) = (150.0, 1000.0);
const CAP_ROWS: f64 = 2.0;
/// How far over the storey's top the scan is read, to see whether a face runs on up, mm.
const LOOK_OVER: f64 = 1500.0;
/// A knee wall: its points within this of the lining's foot line, mm, their normals this near square to it, degrees; in bins
/// this high, mm, each with points along this share of the wall; and this high at least, mm.
const KNEE_OFF: f64 = 80.0;
const KNEE_TURN: f64 = 15.0;
const KNEE_BIN: f64 = 100.0;
const KNEE_SHARE: f64 = 0.2;
const KNEE_LEAST: f64 = 300.0;
/// How far in front of a knee wall, mm, what hides it may stand.
const HIDDEN_BY: f64 = 1000.0;
/// The most points a plane is fitted to: a sample of more.
const FIT_MOST: usize = 50_000;

/// A sloping point: where it is (the model's, mm) and its normal turned to hang down.
struct Sloping {
    at: [f64; 3],
    normal: [f64; 3],
}

/// The slanted walls of the storey from `base` to `top` (the model's elevations, mm), at least `min_length` long.
pub(crate) fn slanted(
    model: &Model,
    pc: &PointCloud,
    base: f64,
    top: f64,
    min_length: f64,
    progress: Option<&Progress>,
) -> Result<Vec<WallFound>, String> {
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    let lift = model.elevation(pc.level) + pc.offset;
    let (lo, hi) = cloud.bounds();
    let (z0, z1) = ((base - lift).max(lo[2]), (top + LOOK_OVER - lift).min(hi[2]));
    if z0 >= z1 {
        return Ok(Vec::new());
    }
    let read = cloud.points_in([lo[0], lo[1], z0], [hi[0], hi[1], z1], SPACING, READ_MOST, progress)?;
    let kept = fit::thin_kept(&read, SPACING);
    let points: Vec<[f32; 3]> = kept.iter().filter_map(|&i| read.get(i).copied()).collect();
    let normals = fit::normals(&points, SPACING * 3.0);
    if let Some(p) = progress {
        p.check()?;
    }
    let place = model.cloud_place(pc);
    // The level points, the model's: the ceiling a lining meets at its top.
    let level: Vec<[f64; 3]> = points
        .iter()
        .zip(&normals)
        .filter(|(_, n)| n.as_ref().is_some_and(|n| f64::from(n.normal[2]).abs() >= CEILING_LEVEL))
        .map(|(p, _)| place(*p))
        .collect();
    let turn = pc.angle.to_radians();
    let (sin_lo, sin_hi) = (LEAN.0.to_radians().sin(), LEAN.1.to_radians().sin());
    // The upright points, for the knee walls under the linings: where each is and its normal in plan.
    let (st, ct) = turn.sin_cos();
    let upright: Vec<Sloping> = points
        .iter()
        .zip(&normals)
        .filter_map(|(p, n)| {
            let n = n.as_ref().filter(|n| n.curvature <= FLAT && f64::from(n.normal[2]).abs() <= sin_lo)?;
            let v = n.normal.map(f64::from);
            Some(Sloping { at: place(*p), normal: [v[0] * ct - v[1] * st, v[0] * st + v[1] * ct, 0.0] })
        })
        .collect();
    let sloping: Vec<Sloping> = points
        .iter()
        .zip(&normals)
        .filter_map(|(p, n)| {
            let n = n.as_ref().filter(|n| n.curvature <= FLAT)?;
            let mut v = n.normal.map(f64::from);
            // Hanging over the room: its normal points down, into the room under it.
            if v[2] > 0.0 {
                v = v.map(|c| -c);
            }
            if !(sin_lo..=sin_hi).contains(&-v[2]) {
                return None;
            }
            let (s, c) = turn.sin_cos();
            let normal = [v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2]];
            Some(Sloping { at: place(*p), normal })
        })
        .collect();
    let mut found = Vec::new();
    for piece in regions(&sloping) {
        if let Some(mut w) = describe(&sloping, &piece, &level, top, min_length.max(LENGTH)) {
            knee(&mut w, &upright, &level, base);
            found.push(w);
        }
    }
    found.sort_by_key(|w| std::cmp::Reverse(w.points));
    Ok(found)
}

/// The points in regions grown from each to its neighbours on the same face: within `NEIGHBOUR` of it, their normals within
/// `NEAR` and each on the other's tangent plane within `TANGENT`; each region of `POINTS` at least. A lining and the roof
/// behind it, parallel, stay apart, as a plane fitted to both would not keep them.
fn regions(points: &[Sloping]) -> Vec<Vec<usize>> {
    let key = |p: [f64; 3]| ((p[0] / NEIGHBOUR).floor() as i64, (p[1] / NEIGHBOUR).floor() as i64, (p[2] / NEIGHBOUR).floor() as i64);
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for (i, p) in points.iter().enumerate() {
        grid.entry(key(p.at)).or_default().push(i);
    }
    let cos_near = NEAR.to_radians().cos();
    let mut seen = vec![false; points.len()];
    let mut out = Vec::new();
    for start in 0..points.len() {
        if seen[start] {
            continue;
        }
        seen[start] = true;
        let (mut stack, mut members) = (vec![start], Vec::new());
        while let Some(i) = stack.pop() {
            members.push(i);
            let p = &points[i];
            let k = key(p.at);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let Some(near) = grid.get(&(k.0 + dx, k.1 + dy, k.2 + dz)) else { continue };
                        for &j in near {
                            if seen[j] {
                                continue;
                            }
                            let q = &points[j];
                            let d = [q.at[0] - p.at[0], q.at[1] - p.at[1], q.at[2] - p.at[2]];
                            let along = |n: [f64; 3]| (0..3).map(|c| d[c] * n[c]).sum::<f64>().abs();
                            if d.iter().map(|v| v * v).sum::<f64>() <= NEIGHBOUR * NEIGHBOUR
                                && (0..3).map(|c| p.normal[c] * q.normal[c]).sum::<f64>() >= cos_near
                                && along(p.normal) <= TANGENT
                                && along(q.normal) <= TANGENT
                            {
                                seen[j] = true;
                                stack.push(j);
                            }
                        }
                    }
                }
            }
        }
        if members.len() >= POINTS {
            out.push(members);
        }
    }
    out
}

/// A slanted wall's knee: the upright face under its foot, on its line, scanned up to its foot from as low as it runs on
/// unbroken (but a step's gap): found, the wall stands upright from there and bends at its foot.
fn knee(w: &mut WallFound, upright: &[Sloping], level: &[[f64; 3]], base: f64) {
    let Some((foot, top)) = w.rise else { return };
    let (dx, dy) = (w.to[0] - w.from[0], w.to[1] - w.from[1]);
    let length = dx.hypot(dy);
    if length <= 0.0 {
        return;
    }
    let u = [dx / length, dy / length];
    // Into the room: to the right of the line.
    let h = [u[1], -u[0]];
    // The floor it stands on: the room's in front of it, which may lie higher than the storey's (a wing's, a step up).
    let base = local_floor(w.from, u, h, length, level, base, foot - KNEE_LEAST);
    let cos = KNEE_TURN.to_radians().cos();
    let bins = ((foot - base).max(0.0) / KNEE_BIN).ceil() as usize;
    if bins == 0 {
        return;
    }
    // Its face's points by height, and those of what stands in front of it, facing the room as it does (a cupboard's).
    let (mut count, mut front) = (vec![0_usize; bins], vec![0_usize; bins]);
    for p in upright {
        let r = [p.at[0] - w.from[0], p.at[1] - w.from[1]];
        let (t, off) = (r[0] * u[0] + r[1] * u[1], r[0] * h[0] + r[1] * h[1]);
        if !(0.0..=length).contains(&t) || off < -KNEE_OFF || off > HIDDEN_BY || p.at[2] < base - KNEE_BIN || p.at[2] > foot {
            continue;
        }
        if (p.normal[0] * h[0] + p.normal[1] * h[1]).abs() < cos {
            continue;
        }
        let k = (((p.at[2] - base) / KNEE_BIN).floor().max(0.0) as usize).min(bins - 1);
        if off <= KNEE_OFF {
            count[k] += 1;
        } else {
            front[k] += 1;
        }
    }
    // A bin is filled when its points run along a share of the wall at least.
    let least = ((length / SPACING) * KNEE_SHARE).max(3.0) as usize;
    let (mut low, mut gap) = (bins, 0);
    for k in (0..bins).rev() {
        if count[k] >= least {
            low = k;
            gap = 0;
        } else {
            gap += 1;
            if gap > 1 {
                break;
            }
        }
    }
    if low < bins {
        let from = base + low as f64 * KNEE_BIN;
        // Down to the floor when it reached it but for the corner, where the points' normals turn.
        let from = if from - base <= 2.0 * KNEE_BIN { base } else { from };
        // Or when, under what was seen of it, something stood in front of it all the way down: it was hidden, not missing.
        let hidden = from > base && {
            let (mut k, mut gap) = (low, 0);
            // Two bins' gap at most: where the cupboard's top meets the wall, the points' normals turn.
            while k > 2 && gap <= 2 {
                k -= 1;
                gap = if count[k] >= least || front[k] >= least { 0 } else { gap + 1 };
            }
            k <= 2 && gap <= 2
        };
        let from = if hidden { base } else { from };
        if foot - from >= KNEE_LEAST {
            w.bend = Some(foot);
            w.rise = Some((from, top));
            w.reasons.push("upright from its foot to where it bends, then slanted");
            if hidden {
                w.reasons.push("its knee wall hidden low down behind what stands in front of it: taken down to the floor");
            }
        }
    }
}

/// How much of the most level points' height a lower one must hold to be the floor, a share; its bins, mm.
const FLOOR_SHARE: f64 = 0.3;
const FLOOR_BIN: f64 = 50.0;

/// The floor in front of a knee wall from `from` along `u` for `length`, `h` into the room: the lowest height of `level`
/// points there from `base` (the storey's floor) up to `below` holding a share [`FLOOR_SHARE`] of the most any holds;
/// `base` where none is.
fn local_floor(from: [f64; 2], u: [f64; 2], h: [f64; 2], length: f64, level: &[[f64; 3]], base: f64, below: f64) -> f64 {
    let bins = ((below - base + KNEE_BIN) / FLOOR_BIN).ceil();
    if bins.is_nan() || bins < 1.0 {
        return base;
    }
    let mut count = vec![0_usize; (bins as usize).min(1000)];
    for p in level {
        let r = [p[0] - from[0], p[1] - from[1]];
        let (t, off) = (r[0] * u[0] + r[1] * u[1], r[0] * h[0] + r[1] * h[1]);
        if !(0.0..=length).contains(&t) || !(KNEE_OFF..=HIDDEN_BY).contains(&off) || p[2] < base - KNEE_BIN || p[2] > below {
            continue;
        }
        if let Some(c) = count.get_mut(((p[2] - (base - KNEE_BIN)) / FLOOR_BIN) as usize) {
            *c += 1;
        }
    }
    let most = count.iter().copied().max().unwrap_or(0);
    if most < 10 {
        return base;
    }
    let Some(k) = count.iter().position(|&c| c as f64 >= most as f64 * FLOOR_SHARE) else { return base };
    // Its points' bin's middle; within a bin of the storey's floor, that.
    let z = base - KNEE_BIN + (k as f64 + 0.5) * FLOOR_BIN;
    if (z - base).abs() <= FLOOR_BIN { base } else { z }
}

/// The value at share `q` (0 to 1) of `v`, sorted.
fn at_share(v: &mut [f64], q: f64) -> f64 {
    v.sort_by(f64::total_cmp);
    let i = ((v.len().saturating_sub(1)) as f64 * q).round() as usize;
    v.get(i).copied().unwrap_or(0.0)
}

/// A piece as a slanted wall: none when it runs on up past the storey's top (the roof's underside), rises too little or is
/// too short.
fn describe(points: &[Sloping], piece: &[usize], level: &[[f64; 3]], top: f64, least: f64) -> Option<WallFound> {
    let step = piece.len().div_ceil(FIT_MOST).max(1);
    let sample: Vec<[f64; 3]> = piece.iter().step_by(step).map(|&i| points[i].at).collect();
    let plane = fit::fit_plane_of(&sample)?;
    let mut n = plane.normal;
    if n[2] > 0.0 {
        n = n.map(|c| -c);
    }
    let level_len = n[0].hypot(n[1]);
    if level_len <= 1e-6 {
        return None;
    }
    // Into the room in plan, and along the wall with the room on its right.
    let h = [n[0] / level_len, n[1] / level_len];
    let u = [-h[1], h[0]];
    let lean = (-n[2]).clamp(-1.0, 1.0).asin().to_degrees();
    if !(LEAN.0..=LEAN.1).contains(&lean) {
        return None;
    }
    let mut z: Vec<f64> = piece.iter().map(|&i| points[i].at[2]).collect();
    let mut t: Vec<f64> = piece.iter().map(|&i| points[i].at[0] * u[0] + points[i].at[1] * u[1]).collect();
    let (bottom, high) = (at_share(&mut z, 0.01), at_share(&mut z, 0.99));
    let (from, to) = (at_share(&mut t, 0.01), at_share(&mut t, 0.99));
    if high > top + OVER_TOP || high - bottom < RISE || to - from < least {
        return None;
    }
    // A lining meets a ceiling at its top, which runs on from it into the room; the roof's underside, cut short by its rafters
    // or a brace, meets none.
    let d: f64 = (0..3).map(|k| plane.at[k] * n[k]).sum();
    let edge = (d - n[2] * high) / level_len;
    let capped = level
        .iter()
        .filter(|q| {
            let (t, o) = (q[0] * u[0] + q[1] * u[1], q[0] * h[0] + q[1] * h[1] - edge);
            (q[2] - high).abs() <= CAP.0 && (from..=to).contains(&t) && (-CAP.0..=CAP.1).contains(&o)
        })
        .count();
    if (capped as f64) < (to - from) / SPACING * CAP_ROWS {
        return None;
    }
    // Its foot: where its plane is at `bottom`, in plan along `h` from the origin.
    let s = (d - n[2] * bottom) / level_len;
    let foot = |t: f64| [h[0] * s + u[0] * t, h[1] * s + u[1] * t];
    let rms = plane.rms;
    let mut reasons = vec!["slanted: seen from the room under it, its thickness is a guess"];
    let mut confidence = 0.6;
    if rms > 6.0 {
        confidence *= 0.8;
        reasons.push("its face is uneven");
    }
    Some(WallFound {
        from: foot(from),
        to: foot(to),
        thickness: THICKNESS,
        faces: 1,
        points: piece.len(),
        rms,
        confidence,
        reasons,
        dropped: None,
        open: 0.0,
        slant: -((lean * 2.0).round() / 2.0),
        rise: Some((bottom, high)),
        bend: None,
    })
}
