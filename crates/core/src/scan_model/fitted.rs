//! A wall laid on the scan along a line drawn roughly for it: by the assistant, where it saw a wall the finder missed, or by
//! a person. The faces standing near the line, in the band over the doors, are found as `scan_walls` finds them, turned to
//! the line's direction within [`TURN_MOST`]; the pair nearest the line is the wall, or the face nearest it with the wall
//! behind it, away from the room. Its ends are the faces', not the line's.

use super::{
    FACE_BAND, MASONRY_FACE, OVER_DOORS, THICK, THICKNESS, UNDER_CEILING, Upright, WallFound, apart, axes, dot, empty, faces, room_side,
    uprights_in,
};
use crate::model::{Model, PointCloud};
use crate::progress::Progress;

/// How far a drawn line may lie from the wall's face, mm, and how far past its ends the faces are looked for.
const CORRIDOR: f64 = 700.0;
const PAST_ENDS: f64 = 2000.0;
/// How far a drawn line's direction may be off the wall's, degrees.
const TURN_MOST: f64 = 20.0;
/// The shortest face taken, mm.
const SHORTEST: f64 = 300.0;
/// The most a fitted pair's faces may lie apart, mm: a thicker one is two walls.
const PAIR_MOST: f64 = 1200.0;

/// How far apart, across, a face's pieces may lie to be one, mm; how long a break between them may be, mm.
const ON_LINE: f64 = 40.0;
const JOIN: f64 = 1500.0;

/// The span `span` along the wall, made longer by the faces of `found` on the lines of its faces seen (`sides`), piece by piece, while each lies within [`JOIN`] of it.
fn joined(span: (f64, f64), found: &[super::Face], sides: &[f64]) -> (f64, f64) {
    let mut pieces: Vec<(f64, f64)> =
        found.iter().filter(|f| sides.iter().any(|o| (f.offset - o).abs() <= ON_LINE)).map(|f| (f.from, f.to)).collect();
    pieces.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (mut lo, mut hi) = span;
    let mut grew = true;
    while grew {
        grew = false;
        for &(a, b) in &pieces {
            if a < lo && b >= lo - JOIN {
                lo = a;
                grew = true;
            }
            if b > hi && a <= hi + JOIN {
                hi = b;
                grew = true;
            }
        }
    }
    (lo, hi)
}

/// How near a picked face's line a point is on it, mm, when its direction is refined.
const REFINE: f64 = 60.0;

/// The mean direction of upright points' normals, degrees from 0 to 180.
fn mean<'a>(ups: impl Iterator<Item = &'a Upright>) -> f64 {
    let (mut c, mut s) = (0.0, 0.0);
    for u in ups {
        let a = (2.0 * u.angle).to_radians();
        c += a.cos();
        s += a.sin();
    }
    (s.atan2(c).to_degrees() / 2.0).rem_euclid(180.0)
}

/// A wall picked among the faces near a line: its faces' direction, its axis' offset across it, its thickness, its span
/// along it, the faces seen and their points and spread, and the lines of the faces seen.
#[derive(Clone)]
struct Picked {
    angle: f64,
    offset: f64,
    thickness: f64,
    span: (f64, f64),
    faces: u8,
    points: usize,
    rms: f64,
    sides: Vec<f64>,
}

/// The faces of the direction `angle` near the line `line`, and the wall among them: the pair nearest it with nothing
/// scanned between, else the face nearest it, the wall behind it away from the room; its span joined over clutter's breaks.
fn pick(up: &[Upright], all: &[[f64; 2]], angle: f64, line: ([f64; 2], [f64; 2]), band: (f64, f64), spacing: f64) -> Option<Picked> {
    let (from, to) = line;
    let (n, d) = axes(angle);
    let line_off = (dot(from, n) + dot(to, n)) / 2.0;
    let (t0, t1) = (dot(from, d).min(dot(to, d)), dot(from, d).max(dot(to, d)));
    let found: Vec<_> = faces(up, &[], angle, spacing, SHORTEST, band.1 - band.0)
        .into_iter()
        .filter(|f| (f.offset - line_off).abs() <= CORRIDOR && f.to >= t0 - PAST_ENDS && f.from <= t1 + PAST_ENDS)
        .filter(|f| f.to.min(t1) - f.from.max(t0) > 0.0)
        .collect();
    let mut best: Option<(f64, usize, usize)> = None;
    for i in 0..found.len() {
        for j in i + 1..found.len() {
            let (a, b) = (&found[i], &found[j]);
            let gap = (a.offset - b.offset).abs();
            let overlap = a.to.min(b.to) - a.from.max(b.from);
            let shorter = (a.to - a.from).min(b.to - b.from);
            if !(THICK.0..=PAIR_MOST).contains(&gap)
                || overlap < shorter / 2.0
                || !empty(a, b, &found, all, if gap > THICK.1 { MASONRY_FACE } else { FACE_BAND })
            {
                continue;
            }
            let off = ((a.offset + b.offset) / 2.0 - line_off).abs();
            if best.is_none_or(|b| off < b.0) {
                best = Some((off, i, j));
            }
        }
    }
    let mut picked = match best {
        Some((_, i, j)) => {
            let (a, b) = (&found[i], &found[j]);
            Picked {
                angle,
                offset: (a.offset + b.offset) / 2.0,
                thickness: (a.offset - b.offset).abs(),
                span: (a.from.min(b.from), a.to.max(b.to)),
                faces: 2,
                points: a.points + b.points,
                rms: a.rms.max(b.rms),
                sides: vec![a.offset, b.offset],
            }
        }
        None => {
            let f = found.iter().min_by(|a, b| (a.offset - line_off).abs().total_cmp(&(b.offset - line_off).abs()))?;
            let room = room_side(f, all);
            Picked {
                angle,
                offset: f.offset - room * THICKNESS / 2.0,
                thickness: THICKNESS,
                span: (f.from, f.to),
                faces: 1,
                points: f.points,
                rms: f.rms,
                sides: vec![f.offset],
            }
        }
    };
    // The pieces of a face clutter breaks up, on its line: joined, where they lie no further apart than JOIN.
    picked.span = joined(picked.span, &found, &picked.sides);
    Some(picked)
}

/// The wall along the line `from`–`to` (the model's plan, mm) on the storey from `base` to `top` (elevations), read `spacing`
/// mm apart: none, with why, where no face stands near it.
pub(crate) fn fit(
    model: &Model,
    pc: &PointCloud,
    base: f64,
    top: f64,
    line: ([f64; 2], [f64; 2]),
    spacing: f64,
    progress: Option<&Progress>,
) -> Result<Result<WallFound, &'static str>, String> {
    let (from, to) = line;
    let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
    let length = dx.hypot(dy);
    if length.is_nan() || length <= 0.0 {
        return Err("the line has no length".into());
    }
    let hi = top - base - UNDER_CEILING;
    let band = if hi - OVER_DOORS >= 150.0 { (OVER_DOORS, hi) } else { ((hi - 300.0).max(0.0), hi) };
    let pad = CORRIDOR.max(PAST_ENDS);
    let lo_box = [from[0].min(to[0]) - pad, from[1].min(to[1]) - pad];
    let hi_box = [from[0].max(to[0]) + pad, from[1].max(to[1]) + pad];
    let (up, all) = uprights_in(model, pc, (base + band.0, base + band.1), spacing, Some((lo_box, hi_box)), progress)?;
    // The faces' direction: the normals within TURN_MOST of the line's square, refined to their mean.
    let square = (dy.atan2(dx).to_degrees() + 90.0).rem_euclid(180.0);
    let near: Vec<&Upright> = up.iter().filter(|u| apart(u.angle, square) <= TURN_MOST).collect();
    if near.len() < 10 {
        return Ok(Err("no face stands near the line"));
    }
    let Some(first) = pick(&up, &all, mean(near.iter().copied()), line, band, spacing) else {
        return Ok(Err("no face stands near the line"));
    };
    // Clutter's normals in the cone pull its mean off the face's: turned to the normals on the face picked, and picked again.
    let (n, d) = axes(first.angle);
    let on: Vec<&Upright> = up
        .iter()
        .filter(|u| apart(u.angle, first.angle) <= TURN_MOST)
        .filter(|u| first.sides.iter().any(|o| (dot(u.at, n) - o).abs() <= REFINE))
        .filter(|u| (first.span.0..=first.span.1).contains(&dot(u.at, d)))
        .collect();
    let picked = if on.len() >= 10 { pick(&up, &all, mean(on.into_iter()), line, band, spacing).unwrap_or(first) } else { first };
    let Picked { angle, offset, thickness, span, faces: faces_n, points, rms, .. } = picked;
    let (n, d) = axes(angle);
    let at = |offset: f64, t: f64| [n[0] * offset + d[0] * t, n[1] * offset + d[1] * t];
    let mut reasons = vec!["laid on the scan along a line drawn for it"];
    if faces_n < 2 {
        reasons.push("seen from one side: its thickness is a guess");
    }
    Ok(Ok(WallFound {
        from: at(offset, span.0),
        to: at(offset, span.1),
        thickness,
        faces: faces_n,
        points,
        rms,
        confidence: if faces_n == 2 { 0.8 } else { 0.6 },
        reasons,
        dropped: None,
        open: 0.0,
        slant: 0.0,
        rise: None,
        bend: None,
    }))
}
