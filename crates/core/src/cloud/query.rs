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
/// Points and, if the scan has them, their intensities.
pub type Lit = (Vec<[f32; 3]>, Option<Vec<u8>>);
/// The intensity of a point that has none, among those that have: the middle of the range.
const MIDDLE: u8 = 128;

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
        Ok(self.points_lit_in(lo, hi, spacing, most, progress)?.0)
    }

    /// As [`Cloud::points_in`], with each point's intensity (0 to 255 over the file's range) when the scan has them: none
    /// when it hasn't, and 128 for a point of a node that has none.
    pub fn points_lit_in(&self, lo: [f64; 3], hi: [f64; 3], spacing: f64, most: usize, progress: Option<&Progress>) -> Result<Lit, String> {
        if !(lo.iter().chain(&hi).all(|v| v.is_finite()) && (0..3).all(|k| lo[k] <= hi[k])) {
            return Err(format!("{lo:?} to {hi:?} is no box"));
        }
        if !(spacing.is_finite() && spacing >= 0.0) {
            return Err(format!("points can't be {spacing} mm apart"));
        }
        let most = most.min(MAX_QUERY_POINTS);
        let inside = |p: &[f32; 3]| (0..3).all(|k| (lo[k]..=hi[k]).contains(&f64::from(p[k])));
        let lit = self.intensity();
        let held = || {
            let (mut points, mut levels) = (Vec::new(), Vec::new());
            for (i, p) in self.points().iter().enumerate().filter(|(_, p)| inside(p)).take(most) {
                points.push(*p);
                levels.push(lit.and_then(|l| l.get(i).copied()).unwrap_or(MIDDLE));
            }
            (points, levels)
        };
        let Some(ix) = self.indexed() else {
            let (points, levels) = held();
            return Ok((points, lit.map(|_| levels)));
        };
        // The project holds the index's top levels whole, or, when even its root was thinned to fit, a sample of what the
        // nodes hold: then the nodes alone, every node read.
        let (mut out, mut levels) = if ix.levels() > 0 { held() } else { (Vec::new(), Vec::new()) };
        let mut any = lit.is_some();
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
            let read: Vec<Option<Lit>> = batch
                .par_iter()
                .map(|&i| {
                    ix.fetch(i).map(|n| {
                        let (mut points, mut levels) = (Vec::new(), n.intensity.as_ref().map(|_| Vec::new()));
                        for (k, p) in n.points.iter().enumerate().filter(|(_, p)| inside(p)) {
                            points.push(*p);
                            if let (Some(l), Some(all)) = (levels.as_mut(), n.intensity.as_ref()) {
                                l.push(all.get(k).copied().unwrap_or(MIDDLE));
                            }
                        }
                        (points, levels)
                    })
                })
                .collect();
            for (i, node) in batch.iter().zip(read) {
                let (points, lit) = node.ok_or_else(|| format!("node {i} of the index {} can't be read", ix.path().display()))?;
                let room = most.saturating_sub(out.len());
                let n = points.len().min(room);
                any |= lit.is_some();
                levels.extend(lit.map_or_else(|| vec![MIDDLE; n], |l| l.into_iter().take(n).collect()));
                out.extend(points.into_iter().take(n));
            }
            if let Some(p) = progress {
                p.step(batch.len() as u64);
            }
        }
        Ok((out, any.then_some(levels)))
    }
}
