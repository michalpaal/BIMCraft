//! Snap to Scan: a wall drawn or moved by hand put on the faces the scan shows of it, across its line, turned as they
//! turn and as thick as they stand apart ([scan to model](../../../docs/areas/scan-to-model.md#snap)).

use crate::model::{Model, PointCloud};
use crate::progress::Progress;

/// How wide a bin of the faces' histogram is, mm.
const BIN: f64 = 5.0;
/// Points along a face, at least, for it to count as one.
const LEAST: usize = 30;
/// How far from its peak a point still lies on a face, mm: the line through it is fitted to those.
const ON: f64 = 20.0;
/// How far in from a wall's ends and from its base and top the faces are read, mm: corners and floors left out.
const IN: f64 = 150.0;
/// How near two peaks may stand and both count, mm.
const APART: f64 = 40.0;
/// The thinnest and thickest a wall's two faces may stand apart, mm: thinner, and a rough face's two sides would pass,
/// with nothing between them.
const THINNEST: f64 = 3.0 * ON;
const THICKEST: f64 = 1500.0;
/// The most the points between two faces may be of the thinner face's, for them to be one wall's.
const HOLLOW: f64 = 0.3;
/// How much thinner or thicker than drawn two faces may stand apart and be the wall's: farther, and a face seen with
/// a radiator or a window's reveal by it would be.
const AS_THICK: (f64, f64) = (0.6, 1.6);
/// The most a wall is turned to its faces, degrees: more, and it keeps its direction.
const TURN: f64 = 5.0;
/// How long a stretch of a face, at least, says which way it runs, mm.
const SPAN: f64 = 1000.0;
/// How far a single face may stand from where the wall's is drawn before a face as strong but nearer wins over it, mm:
/// its points count for e^(−distance / NEAR).
const NEAR: f64 = 150.0;
/// The least share of a wall's length its faces must show for it to be snapped: less, and what shows is no face of it.
const LEAST_SHOWN: f64 = 0.1;
/// How long a piece of the wall's length is, in counting how much of it the scan shows, mm.
const PIECE: f64 = 200.0;

/// A wall as Snap to Scan reads it: its location line, where its faces lie to the left of it, and how high it stands.
#[derive(Clone, Debug)]
pub struct SnapWall {
    pub start: [f64; 2],
    pub end: [f64; 2],
    /// The exterior and interior faces, how far to the left of the line (the interior's the less).
    pub faces: (f64, f64),
    pub base: f64,
    pub top: f64,
}

/// What the scan shows of a wall's faces: where its centre line is, as an offset to the left of the location line at
/// its middle and a slope along it, and how thick, when both faces show.
#[derive(Clone, Debug, PartialEq)]
pub struct SnapFit {
    /// The centre line's offset to the left of the location line at the line's middle, mm.
    pub centre: f64,
    /// How much the centre line moves to the left for each mm along the line.
    pub slope: f64,
    /// Both faces' distance apart, when both show.
    pub thickness: Option<f64>,
    /// Which faces showed: the exterior, the interior.
    pub seen: (bool, bool),
    /// The points on the faces.
    pub points: usize,
    /// How far the face points lie from the lines fitted, root mean square, mm.
    pub rms: f64,
    /// The share of the wall's length the scan shows of it.
    pub coverage: f64,
    pub confidence: f64,
    pub reasons: Vec<String>,
}

/// The scan's points round wall `w`, reaching `reach` mm beyond each face, read `spacing` mm apart, in the model's
/// coordinates.
pub fn wall_points(
    model: &Model,
    pc: &PointCloud,
    w: &SnapWall,
    reach: f64,
    spacing: f64,
    progress: Option<&Progress>,
) -> Result<Vec<[f64; 3]>, String> {
    let cloud = model.clouds.get(&pc.cloud).ok_or_else(|| format!("the project holds no scan {}", pc.cloud))?;
    let Some((_, left, _)) = frame(w) else { return Ok(Vec::new()) };
    let (mut lo, mut hi) = ([f64::INFINITY, f64::INFINITY, w.base], [f64::NEG_INFINITY, f64::NEG_INFINITY, w.top]);
    for q in [w.start, w.end] {
        for d in [w.faces.0 + reach, w.faces.1 - reach] {
            let p = [q[0] + left[0] * d, q[1] + left[1] * d];
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
    }
    if !(lo.iter().chain(&hi).all(|v| v.is_finite()) && lo[2] < hi[2]) {
        return Ok(Vec::new());
    }
    let (from, to) = super::local_box(model, pc, lo, hi);
    let read = cloud.points_in(from, to, spacing, super::READ_MOST, progress)?;
    let place = model.cloud_place(pc);
    Ok(read.into_iter().map(place).filter(|q| q.iter().all(|v| v.is_finite())).collect())
}

/// The wall's direction, its left and its length; none of a wall too short to have one.
fn frame(w: &SnapWall) -> Option<([f64; 2], [f64; 2], f64)> {
    let (dx, dy) = (w.end[0] - w.start[0], w.end[1] - w.start[1]);
    let length = dx.hypot(dy);
    if !length.is_finite() || length < 1e-6 {
        return None;
    }
    let dir = [dx / length, dy / length];
    Some((dir, [-dir[1], dir[0]], length))
}

/// A face found: its offset at the line's middle, its slope, its points and how far they lie from it.
#[derive(Clone, Copy, Debug)]
struct Face {
    at: f64,
    slope: f64,
    points: usize,
    rms: f64,
}

/// What the scan's `points` show of wall `w`'s faces, reaching `reach` mm beyond where they are drawn; none where it
/// shows no face of it.
pub fn fit(points: &[[f64; 3]], w: &SnapWall, reach: f64) -> Option<SnapFit> {
    let (dir, left, length) = frame(w)?;
    if length <= 2.0 * IN || w.top - w.base <= 2.0 * IN || !(reach.is_finite() && reach > 0.0) {
        return None;
    }
    let (ext, int) = w.faces;
    let (low, high) = (int - reach, ext + reach);
    let middle = length / 2.0;
    // Each point's place along the wall, from its middle, and how far to the left of the line it lies.
    let mine: Vec<(f64, f64)> = points
        .iter()
        .filter(|q| q[2] >= w.base + IN && q[2] <= w.top - IN)
        .map(|q| {
            let (x, y) = (q[0] - w.start[0], q[1] - w.start[1]);
            (x * dir[0] + y * dir[1], x * left[0] + y * left[1])
        })
        .filter(|(u, d)| *u >= IN && *u <= length - IN && *d >= low && *d <= high)
        .map(|(u, d)| (u - middle, d))
        .collect();
    // The peaks of how many points lie at each offset: where faces may be.
    let bins = ((high - low) / BIN).ceil() as usize + 1;
    let mut count = vec![0usize; bins];
    for (_, d) in &mine {
        let b = ((d - low) / BIN).floor();
        if b >= 0.0 && (b as usize) < bins {
            count[b as usize] += 1;
        }
    }
    let smooth: Vec<usize> = (0..bins).map(|i| (i.saturating_sub(1)..(i + 2).min(bins)).map(|j| count[j]).sum()).collect();
    let mut order: Vec<usize> = (0..bins).filter(|i| smooth[*i] >= LEAST).collect();
    order.sort_by_key(|i| (std::cmp::Reverse(smooth[*i]), *i));
    let mut peaks: Vec<f64> = Vec::new();
    for i in order {
        let at = low + (i as f64 + 0.5) * BIN;
        if peaks.iter().all(|p| (p - at).abs() >= APART) {
            peaks.push(at);
        }
    }
    let faces: Vec<Face> = peaks.iter().filter_map(|p| line(&mine, *p)).filter(|f| f.points >= LEAST).collect();
    let between = |a: &Face, b: &Face| mine.iter().filter(|(u, d)| *d > b.at + b.slope * u + ON && *d < a.at + a.slope * u - ON).count();
    // Two faces of one wall: as near where it is drawn as any, with little between them.
    let mut best: Option<(f64, Face, Option<Face>)> = None;
    for (i, a) in faces.iter().enumerate() {
        for b in &faces[i + 1..] {
            let (hi, lo) = if a.at > b.at { (a, b) } else { (b, a) };
            let thick = hi.at - lo.at;
            let drawn = ext - int;
            if !(THINNEST..=THICKEST).contains(&thick)
                || !(AS_THICK.0 * drawn..=AS_THICK.1 * drawn).contains(&thick)
                || between(hi, lo) as f64 > HOLLOW * hi.points.min(lo.points) as f64
            {
                continue;
            }
            let cost = (hi.at - ext).abs() + (lo.at - int).abs();
            if best.as_ref().is_none_or(|b| cost < b.0) {
                best = Some((cost, *hi, Some(*lo)));
            }
        }
    }
    // Else the face most points show, as the drawn face it is nearer: the wall's thickness kept. Not the nearest: by a
    // wall drawn off, a sill, a cupboard or a rough face's other side may stand nearer than its face.
    let pair = best.is_some();
    for f in faces.iter().filter(|_| !pair) {
        let cost = -(f.points as f64) * (-(f.at - ext).abs().min((f.at - int).abs()) / NEAR).exp();
        if best.as_ref().is_none_or(|b| cost < b.0) {
            best = Some((cost, *f, None));
        }
    }
    let (_, a, b) = best?;
    let thickness = ext - int;
    let (centre, mut slope, seen, points, rms, thick) = match b {
        Some(b) => (
            (a.at + b.at) / 2.0,
            (a.slope * a.points as f64 + b.slope * b.points as f64) / (a.points + b.points) as f64,
            (true, true),
            a.points + b.points,
            ((a.rms.powi(2) * a.points as f64 + b.rms.powi(2) * b.points as f64) / (a.points + b.points) as f64).sqrt(),
            Some(a.at - b.at),
        ),
        None if (a.at - ext).abs() <= (a.at - int).abs() => (a.at - thickness / 2.0, a.slope, (true, false), a.points, a.rms, None),
        None => (a.at + thickness / 2.0, a.slope, (false, true), a.points, a.rms, None),
    };
    let mut reasons = Vec::new();
    if slope.atan().to_degrees().abs() > TURN {
        slope = 0.0;
    }
    // How much of the length the face points cover.
    let pieces = ((length - 2.0 * IN) / PIECE).ceil().max(1.0) as usize;
    let mut shown = vec![false; pieces];
    for (u, d) in &mine {
        let on = |f: &Face| (d - (f.at + f.slope * u)).abs() <= ON;
        if on(&a) || b.as_ref().is_some_and(on) {
            let i = ((u + middle - IN) / PIECE).floor().max(0.0) as usize;
            if let Some(s) = shown.get_mut(i) {
                *s = true;
            }
        }
    }
    let coverage = shown.iter().filter(|s| **s).count() as f64 / pieces as f64;
    if coverage < LEAST_SHOWN {
        return None;
    }
    let mut confidence = 0.3 + 0.4 * coverage + if b.is_some() { 0.3 } else { 0.1 };
    if b.is_none() {
        reasons.push("one face shows: its thickness kept".to_string());
    }
    if coverage < 0.5 {
        reasons.push(format!("the scan shows {:.0}% of its length", coverage * 100.0));
    }
    if rms > 10.0 {
        reasons.push(format!("its faces are rough or bent: {rms:.0} mm from flat"));
        confidence -= 0.2;
    }
    Some(SnapFit { centre, slope, thickness: thick, seen, points, rms, coverage, confidence: confidence.clamp(0.0, 1.0), reasons })
}

/// The line through the points near offset `at`, fitted twice, the second time to the points near the first.
fn line(mine: &[(f64, f64)], at: f64) -> Option<Face> {
    let mut face = Face { at, slope: 0.0, points: 0, rms: 0.0 };
    for _ in 0..2 {
        let near: Vec<(f64, f64)> = mine.iter().copied().filter(|(u, d)| (d - (face.at + face.slope * u)).abs() <= ON).collect();
        let n = near.len() as f64;
        if near.len() < 2 {
            return None;
        }
        let (su, sd) = near.iter().fold((0.0, 0.0), |a, (u, d)| (a.0 + u, a.1 + d));
        let (mu, md) = (su / n, sd / n);
        let (suu, sud) = near.iter().fold((0.0, 0.0), |a, (u, d)| (a.0 + (u - mu).powi(2), a.1 + (u - mu) * (d - md)));
        // Along a short stretch, or turned more than a wall is, a line through the points says nothing of its direction:
        // the face runs along the wall.
        let span = near.iter().map(|q| q.0).fold(f64::NEG_INFINITY, f64::max) - near.iter().map(|q| q.0).fold(f64::INFINITY, f64::min);
        let slope = if suu > 1e-6 { sud / suu } else { 0.0 };
        let slope = if span < SPAN || slope.atan().to_degrees().abs() > TURN { 0.0 } else { slope };
        face = Face { at: md - slope * mu, slope, points: near.len(), rms: 0.0 };
        let r = near.iter().map(|(u, d)| (d - (face.at + face.slope * u)).powi(2)).sum::<f64>() / n;
        face.rms = r.sqrt();
    }
    face.at.is_finite().then_some(face)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wall 4 m long along x, drawn 200 thick on its centre line (y 0), 3 m high.
    fn drawn() -> SnapWall {
        SnapWall { start: [0.0, 0.0], end: [4000.0, 0.0], faces: (100.0, -100.0), base: 0.0, top: 3000.0 }
    }

    /// A face of points every 20 mm, at `y` + `slope` · x, a little noisy.
    fn face(y: f64, slope: f64) -> Vec<[f64; 3]> {
        let mut out = Vec::new();
        for i in 0..200 {
            for k in 0..150 {
                let (x, z) = (i as f64 * 20.0, k as f64 * 20.0);
                let noise = ((i * 7 + k * 13) % 5) as f64 - 2.0;
                out.push([x, y + slope * x + noise, z]);
            }
        }
        out
    }

    #[test]
    fn a_wall_drawn_60_mm_off_and_30_mm_too_thin_is_put_on_both_its_faces() {
        // The real wall: centre at y 60, 230 thick.
        let mut points = face(175.0, 0.0);
        points.extend(face(-55.0, 0.0));
        let f = fit(&points, &drawn(), 200.0).unwrap();
        assert!((f.centre - 60.0).abs() < 2.0, "{f:?}");
        assert!((f.thickness.unwrap() - 230.0).abs() < 2.0, "{f:?}");
        assert_eq!(f.seen, (true, true));
        assert!(f.slope.abs() < 1e-3 && f.confidence >= 0.9, "{f:?}");
    }

    #[test]
    fn a_wall_turned_a_little_turns_and_one_seen_from_one_side_moves_its_thickness_kept() {
        let mut points = face(130.0, 0.01);
        points.extend(face(-70.0, 0.01));
        let f = fit(&points, &drawn(), 200.0).unwrap();
        assert!((f.slope - 0.01).abs() < 1e-3, "{f:?}");
        // The middle (x 2000): 130 + 20 and -70 + 20.
        assert!((f.centre - 50.0).abs() < 2.0, "{f:?}");
        // Only the interior face, 40 mm further in than drawn.
        let f = fit(&face(-140.0, 0.0), &drawn(), 200.0).unwrap();
        assert_eq!((f.seen, f.thickness), ((false, true), None));
        assert!((f.centre + 40.0).abs() < 2.0, "{f:?}");
        assert!(f.confidence < 0.9, "{f:?}");
    }

    #[test]
    fn a_wall_seen_from_one_side_takes_its_face_near_where_drawn_over_a_stronger_surface_farther_off() {
        // Its interior face 40 mm in from where drawn, half its height seen (a cupboard before the rest); a wall-high
        // surface 190 mm out beyond its exterior face, as many points again.
        let mut points: Vec<[f64; 3]> = face(-140.0, 0.0).into_iter().filter(|q| q[2] < 1500.0).collect();
        points.extend(face(290.0, 0.0));
        let f = fit(&points, &drawn(), 200.0).unwrap();
        assert_eq!(f.seen, (false, true), "{f:?}");
        assert!((f.centre + 40.0).abs() < 2.0, "{f:?}");
    }

    #[test]
    fn what_stands_in_front_of_a_wall_is_no_face_of_it_and_nothing_near_is_no_fit() {
        // A cupboard's front 400 in front of the wall, 1 m of it, and the wall where it is drawn.
        let mut points = face(100.0, 0.0);
        points.extend(face(-100.0, 0.0));
        points.extend(face(-250.0, 0.0).into_iter().filter(|q| q[0] < 1000.0 && q[2] < 2000.0));
        let f = fit(&points, &drawn(), 200.0).unwrap();
        assert!(f.centre.abs() < 2.0 && (f.thickness.unwrap() - 200.0).abs() < 2.0, "{f:?}");
        assert!(fit(&face(600.0, 0.0), &drawn(), 200.0).is_none());
        assert!(fit(&[], &drawn(), 200.0).is_none());
    }
}
