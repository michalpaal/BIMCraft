//! A scan's points in a box, as finely as asked: what Scan to Model reads of a scan to fit walls and floors to
//! ([scan to model](../../../../docs/areas/scan-to-model.md)). The points the project holds, and those of its index's nodes the
//! box touches, read on every core through the index's cache.

use rayon::prelude::*;

use super::{Cloud, lod};
use crate::progress::Progress;

/// The most points one query gives: what fitting takes at once ([`super::fit::MAX_FIT_POINTS`]).
pub const MAX_QUERY_POINTS: usize = super::fit::MAX_FIT_POINTS;
/// Nodes read at once, between looks at Cancel.
const BATCH: usize = 64;

impl Cloud {
    /// Its points within the box `lo`–`hi` (from its middle, mm): those the project holds and, when its index is open, those of
    /// the index's nodes the box touches, down to the level whose points are `spacing` mm apart (every point for nought), no
    /// more than `most` read. The same points in the same order every time. Why it can't, if it can't: a box that isn't one,
    /// a node that can't be read, or Cancel.
    pub fn points_in(
        &self,
        lo: [f64; 3],
        hi: [f64; 3],
        spacing: f64,
        most: usize,
        progress: Option<&Progress>,
    ) -> Result<Vec<[f32; 3]>, String> {
        if !(lo.iter().chain(&hi).all(|v| v.is_finite()) && (0..3).all(|k| lo[k] <= hi[k])) {
            return Err(format!("{lo:?} to {hi:?} is no box"));
        }
        if !(spacing.is_finite() && spacing >= 0.0) {
            return Err(format!("points can't be {spacing} mm apart"));
        }
        let most = most.min(MAX_QUERY_POINTS);
        let inside = |p: &[f32; 3]| (0..3).all(|k| (lo[k]..=hi[k]).contains(&f64::from(p[k])));
        let held = || self.points().iter().copied().filter(inside).take(most).collect::<Vec<_>>();
        let Some(ix) = self.indexed() else { return Ok(held()) };
        // The project holds the index's top levels whole, or, when even its root was thinned to fit, a sample of what the
        // nodes hold: then the nodes alone, every node read.
        let mut out = if ix.levels() > 0 { held() } else { Vec::new() };
        // Each node the box touches, read below any whose points lie farther apart than `spacing`.
        let px = if spacing > 0.0 { lod::SPREAD / spacing } else { f64::MAX / 4.0 };
        let seen = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| a[k] <= hi[k] && b[k] >= lo[k]).then_some(px);
        let nodes = ix.select(&seen, most.saturating_sub(out.len()));
        if let Some(p) = progress {
            p.stage("Reading the scan", nodes.len() as u64);
        }
        for batch in nodes.chunks(BATCH) {
            if let Some(p) = progress {
                p.check()?;
            }
            let read: Vec<Option<Vec<[f32; 3]>>> =
                batch.par_iter().map(|&i| ix.fetch(i).map(|n| n.points.iter().copied().filter(inside).collect())).collect();
            for (i, points) in batch.iter().zip(read) {
                let points = points.ok_or_else(|| format!("node {i} of the index {} can't be read", ix.path().display()))?;
                let room = most.saturating_sub(out.len());
                out.extend(points.into_iter().take(room));
            }
            if let Some(p) = progress {
                p.step(batch.len() as u64);
            }
        }
        Ok(out)
    }
}
