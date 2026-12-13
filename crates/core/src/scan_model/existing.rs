//! What a model holds already, set against what a scan shows: a wall proposed where one stands is left out, one where
//! a wall stands along part of it proposed for the rest, a column where one stands left out
//! ([scan to model](../../../docs/areas/scan-to-model.md#modelled)).

use crate::ids::Id;

/// How far a wall modelled may turn from one proposed and still be it, degrees.
const TURN: f64 = 10.0;
/// How far beyond their bodies' touching two walls' lines may stand and still be one, mm.
const SLACK: f64 = 50.0;
/// How far past its ends a wall modelled covers one proposed, mm: a corner's join.
const PAST: f64 = 50.0;

/// A wall of the model in plan: its line and thickness.
#[derive(Clone, Debug)]
pub struct Standing {
    pub id: Id,
    pub start: [f64; 2],
    pub end: [f64; 2],
    pub thickness: f64,
}

/// What stands of a wall proposed: the stretches of it no wall covers (from, to), the walls that cover any of it, and how
/// far the longest one's line stands from the proposal's, to its left (mm).
#[derive(Clone, Debug, PartialEq)]
pub struct Covered {
    pub free: Vec<([f64; 2], [f64; 2])>,
    pub by: Vec<(Id, f64)>,
}

/// What of the wall from `from` to `to`, `thickness` thick, the walls `standing` cover: the stretches left, as long as
/// `least` at least, and the walls covering it, each with how far its line stands to the proposal's left.
pub fn covered(from: [f64; 2], to: [f64; 2], thickness: f64, standing: &[Standing], least: f64) -> Covered {
    let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
    let length = dx.hypot(dy);
    if !length.is_finite() || length < 1e-6 {
        return Covered { free: Vec::new(), by: Vec::new() };
    }
    let (dir, left) = ([dx / length, dy / length], [-dy / length, dx / length]);
    let along = |q: [f64; 2]| (q[0] - from[0]) * dir[0] + (q[1] - from[1]) * dir[1];
    let across = |q: [f64; 2]| (q[0] - from[0]) * left[0] + (q[1] - from[1]) * left[1];
    let mut taken: Vec<(f64, f64)> = Vec::new();
    let mut by = Vec::new();
    for w in standing {
        let (ex, ey) = (w.end[0] - w.start[0], w.end[1] - w.start[1]);
        let l = ex.hypot(ey);
        if !l.is_finite() || l < 1e-6 {
            continue;
        }
        let sin = ((ex * dir[1] - ey * dir[0]) / l).abs();
        if sin > TURN.to_radians().sin() {
            continue;
        }
        // Where along the proposal it covers, and how far its line stands from the proposal's over that stretch.
        let (a, b) = (along(w.start), along(w.end));
        let (lo, hi) = (a.min(b) - PAST, a.max(b) + PAST);
        let (lo, hi) = (lo.max(0.0), hi.min(length));
        if hi <= lo {
            continue;
        }
        let at = |t: f64| {
            let k = if (b - a).abs() > 1e-9 { (t - a) / (b - a) } else { 0.0 };
            across(w.start) + (across(w.end) - across(w.start)) * k
        };
        let off = (at(lo) + at(hi)) / 2.0;
        if off.abs() > (thickness + w.thickness) / 2.0 + SLACK {
            continue;
        }
        taken.push((lo, hi));
        by.push((w.id, off, hi - lo));
    }
    taken.sort_by(|p, q| p.0.total_cmp(&q.0));
    let mut free = Vec::new();
    let mut from_t = 0.0;
    for (lo, hi) in taken {
        if lo > from_t && lo - from_t >= least {
            free.push((from_t, lo));
        }
        from_t = from_t.max(hi);
    }
    if length - from_t >= least {
        free.push((from_t, length));
    }
    by.sort_by(|p, q| q.2.total_cmp(&p.2).then(p.0.cmp(&q.0)));
    let point = |t: f64| [from[0] + dir[0] * t, from[1] + dir[1] * t];
    Covered {
        free: free.into_iter().map(|(a, b)| (point(a), point(b))).collect(),
        by: by.into_iter().map(|(id, off, _)| (id, off)).collect(),
    }
}

/// Whether a column proposed at `at`, `width` across, stands where one of the `columns` does (their middles nearer than
/// the wider one's width).
pub fn column_stands(at: [f64; 2], width: f64, columns: &[([f64; 2], f64)]) -> bool {
    columns.iter().any(|(q, w)| (q[0] - at[0]).hypot(q[1] - at[1]) < width.max(*w))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wall(id: Id, start: [f64; 2], end: [f64; 2]) -> Standing {
        Standing { id, start, end, thickness: 200.0 }
    }

    #[test]
    fn a_wall_where_one_stands_is_covered_whole_and_one_along_part_of_it_leaves_the_rest() {
        // Modelled 30 mm off, along the whole of it: nothing left; how far it stands said.
        let c = covered([0.0, 0.0], [6000.0, 0.0], 200.0, &[wall(1, [0.0, 30.0], [6000.0, 30.0])], 500.0);
        assert!(c.free.is_empty(), "{c:?}");
        assert_eq!(c.by.len(), 1);
        assert!((c.by[0].1 - 30.0).abs() < 1e-6, "{c:?}");
        // Along its first 2 m: the last 4 m left (from 2050, past the corner's slack).
        let c = covered([0.0, 0.0], [6000.0, 0.0], 200.0, &[wall(2, [0.0, 0.0], [2000.0, 0.0])], 500.0);
        assert_eq!(c.free.len(), 1, "{c:?}");
        assert!((c.free[0].0[0] - 2050.0).abs() < 1e-6 && (c.free[0].1[0] - 6000.0).abs() < 1e-6, "{c:?}");
        // In the middle: two stretches left; a short end left out.
        let c = covered([0.0, 0.0], [6000.0, 0.0], 200.0, &[wall(3, [1000.0, 0.0], [5700.0, 0.0])], 500.0);
        assert_eq!(c.free.len(), 1, "{c:?}");
        assert!((c.free[0].1[0] - 950.0).abs() < 1e-6, "{c:?}");
    }

    #[test]
    fn a_wall_beside_it_square_to_it_or_reversed_far_off_covers_none_of_it() {
        let c = covered(
            [0.0, 0.0],
            [6000.0, 0.0],
            200.0,
            &[wall(1, [0.0, 400.0], [6000.0, 400.0]), wall(2, [3000.0, -2000.0], [3000.0, 2000.0])],
            500.0,
        );
        assert_eq!(c.free.len(), 1, "{c:?}");
        assert!(c.by.is_empty(), "{c:?}");
        // Drawn the other way round, on it: covered.
        let c = covered([0.0, 0.0], [6000.0, 0.0], 200.0, &[wall(3, [6000.0, -20.0], [0.0, -20.0])], 500.0);
        assert!(c.free.is_empty(), "{c:?}");
        assert!((c.by[0].1 + 20.0).abs() < 1e-6, "{c:?}");
    }

    #[test]
    fn a_column_where_one_stands_is_modelled() {
        let columns = [([1000.0, 1000.0], 300.0)];
        assert!(column_stands([1100.0, 1000.0], 300.0, &columns));
        assert!(!column_stands([2000.0, 1000.0], 300.0, &columns));
    }
}
