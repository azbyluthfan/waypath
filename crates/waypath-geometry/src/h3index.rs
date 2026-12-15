//! H3 cells of every road, computed once per graph, so an H3 isochrone only
//! has to look up cells instead of converting sampled points.
//!
//! Each road geometry is sampled the same way [`crate::isochrone::h3_bands`]
//! samples a piece (about a third of the cell edge apart). Consecutive samples
//! in the same cell become one run, spanning its first to last sample. A
//! piece takes the cells of the runs it overlaps, plus the exact cells of its
//! ends where it stops partway along a road (as `h3_bands`, which samples the
//! piece's own ends). Cells are numbered densely, so a query keeps its best
//! times in a flat array.
//!
//! On Java at resolution 9: 0.8 M cells, 7.7 M runs, 122 MB, 3 s to build on
//! 8 cores. Output differs from `h3_bands` by under 1% of cells, all at cell
//! edges where the two sample positions differ.

use h3o::Resolution;
use rayon::prelude::*;
use std::cell::RefCell;
use waypath_core::geo::{haversine_m, lerp, LatLng};
use waypath_core::search::ReachedPiece;
use waypath_core::Graph;

#[derive(Clone, Copy, Debug)]
struct Run {
    /// Dense cell number (index into `cells`).
    cell: u32,
    /// First and last sample of the run, as fractions of the geometry's
    /// length in digitisation order.
    lo: f32,
    hi: f32,
}

pub struct H3RoadIndex {
    resolution: Resolution,
    graph_version: String,
    cells: Vec<u64>,
    /// Runs of geometry `g` are `runs[start[g]..start[g + 1]]`.
    start: Vec<u32>,
    runs: Vec<Run>,
}

thread_local! {
    /// Per-thread best time per dense cell (all infinite between queries),
    /// and the cells touched by the current query.
    static SCRATCH: RefCell<(Vec<f32>, Vec<u32>)> = const { RefCell::new((Vec::new(), Vec::new())) };
}

impl H3RoadIndex {
    /// Builds the index for `g` at `resolution`, in parallel.
    pub fn build(g: &Graph, resolution: u8) -> Result<H3RoadIndex, String> {
        let res = Resolution::try_from(resolution)
            .map_err(|e| format!("h3 resolution {resolution}: {e}"))?;
        let step = (res.edge_length_m() / 3.0).max(5.0);
        let per_geom: Vec<Vec<(u64, f32, f32)>> = (0..g.num_geoms() as u32)
            .into_par_iter()
            .map(|gid| {
                let pts: Vec<LatLng> = g.geom_points(gid).iter().map(|c| c.to_latlng()).collect();
                geom_runs(&pts, res, step)
            })
            .collect();
        let mut cells: Vec<u64> = per_geom.iter().flatten().map(|r| r.0).collect();
        cells.par_sort_unstable();
        cells.dedup();
        if cells.len() > u32::MAX as usize {
            return Err("too many H3 cells for the index".into());
        }
        let total: usize = per_geom.iter().map(Vec::len).sum();
        if total > u32::MAX as usize {
            return Err("too many H3 runs for the index".into());
        }
        let mut start = Vec::with_capacity(per_geom.len() + 1);
        let mut runs = Vec::with_capacity(total);
        for rs in &per_geom {
            start.push(runs.len() as u32);
            for &(c, lo, hi) in rs {
                // Present: `cells` holds every cell of every run.
                let cell = cells.binary_search(&c).unwrap_or_default() as u32;
                runs.push(Run { cell, lo, hi });
            }
        }
        start.push(runs.len() as u32);
        Ok(H3RoadIndex {
            resolution: res,
            graph_version: g.version().to_string(),
            cells,
            start,
            runs,
        })
    }

    pub fn resolution(&self) -> u8 {
        u8::from(self.resolution)
    }

    /// True if this index was built for `g` (same version and geometry count).
    pub fn fits(&self, g: &Graph) -> bool {
        self.graph_version == g.version() && self.start.len() == g.num_geoms() + 1
    }

    pub fn num_cells(&self) -> usize {
        self.cells.len()
    }

    pub fn num_runs(&self) -> usize {
        self.runs.len()
    }

    /// Approximate memory use in bytes.
    pub fn bytes(&self) -> usize {
        self.cells.len() * 8 + self.start.len() * 4 + self.runs.len() * std::mem::size_of::<Run>()
    }

    /// H3 cells per duration (sorted cell ids, nested bands), like
    /// [`crate::isochrone::h3_bands`] at this index's resolution.
    pub fn bands(&self, g: &Graph, pieces: &[ReachedPiece], durations_s: &[u32]) -> Vec<Vec<u64>> {
        let max = durations_s.iter().copied().max().unwrap_or(0) as f32;
        SCRATCH.with(|s| {
            let (best, touched) = &mut *s.borrow_mut();
            if best.len() < self.cells.len() {
                best.resize(self.cells.len(), f32::INFINITY);
            }
            let mut visit = |cell: u32, t: f32| {
                if t >= max {
                    return;
                }
                let slot = &mut best[cell as usize];
                if *slot == f32::INFINITY {
                    touched.push(cell);
                }
                if t < *slot {
                    *slot = t;
                }
            };
            for p in pieces {
                if p.min_time() >= max {
                    continue;
                }
                let rec = g.edge(p.edge);
                let gid = rec.geom_id() as usize;
                let rev = rec.geom_reversed();
                // Ends partway along the road: their exact cells.
                for (pos, t) in [(p.pos_a, p.t_a), (p.pos_b, p.t_b)] {
                    if pos > 0.0 && pos < 1.0 && t < max {
                        let gpos = if rev { 1.0 - pos } else { pos };
                        if let Some(c) = self.cell_at(g, gid as u32, gpos) {
                            visit(c, t);
                        }
                    }
                }
                let (a, b) = (p.pos_a.min(p.pos_b) as f32, p.pos_a.max(p.pos_b) as f32);
                let runs = &self.runs[self.start[gid] as usize..self.start[gid + 1] as usize];
                for r in runs {
                    // Run in the edge's own direction.
                    let (lo, hi) = if rev {
                        (1.0 - r.hi, 1.0 - r.lo)
                    } else {
                        (r.lo, r.hi)
                    };
                    let (x0, x1) = (lo.max(a), hi.min(b));
                    if x0 > x1 {
                        continue;
                    }
                    // Time is linear along the piece: the minimum is at an end.
                    visit(r.cell, p.time_at(x0 as f64).min(p.time_at(x1 as f64)));
                }
            }
            let mut out: Vec<Vec<u64>> = durations_s.iter().map(|_| Vec::new()).collect();
            for &c in touched.iter() {
                let t = best[c as usize];
                for (band, &d) in out.iter_mut().zip(durations_s) {
                    if t <= d as f32 {
                        band.push(self.cells[c as usize]);
                    }
                }
                best[c as usize] = f32::INFINITY;
            }
            touched.clear();
            for band in &mut out {
                band.sort_unstable();
            }
            out
        })
    }
}

impl H3RoadIndex {
    /// Dense number of the cell at fraction `pos` along geometry `gid`, if
    /// that cell is in the index (it is unless the point falls in a cell no
    /// sample of any road hit).
    fn cell_at(&self, g: &Graph, gid: u32, pos: f64) -> Option<u32> {
        let pts: Vec<LatLng> = g.geom_points(gid).iter().map(|c| c.to_latlng()).collect();
        let seg: Vec<f64> = pts.windows(2).map(|w| haversine_m(w[0], w[1])).collect();
        let total: f64 = seg.iter().sum();
        let mut p = pts[0];
        if total > 0.0 {
            let d = pos * total;
            let mut acc = 0.0;
            for (i, &l) in seg.iter().enumerate() {
                if acc + l >= d || i + 1 == seg.len() {
                    let f = if l > 0.0 {
                        ((d - acc) / l).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    p = lerp(pts[i], pts[i + 1], f);
                    break;
                }
                acc += l;
            }
        }
        let c = u64::from(
            h3o::LatLng::new(p.lat, p.lng)
                .ok()?
                .to_cell(self.resolution),
        );
        self.cells.binary_search(&c).ok().map(|i| i as u32)
    }
}

/// Runs of one geometry: (cell, first sample, last sample).
fn geom_runs(pts: &[LatLng], res: Resolution, step: f64) -> Vec<(u64, f32, f32)> {
    let cell_of = |p: LatLng| {
        h3o::LatLng::new(p.lat, p.lng)
            .ok()
            .map(|ll| u64::from(ll.to_cell(res)))
    };
    let seg: Vec<f64> = pts.windows(2).map(|w| haversine_m(w[0], w[1])).collect();
    let total: f64 = seg.iter().sum();
    let mut samples: Vec<(u64, f32)> = Vec::new();
    if total <= 0.0 || seg.is_empty() {
        if let Some(c) = pts.first().and_then(|&p| cell_of(p)) {
            samples.push((c, 0.0));
        }
    } else {
        let n = ((total / step).ceil() as usize).max(1);
        let (mut si, mut acc) = (0usize, 0.0);
        for k in 0..=n {
            let d = total * k as f64 / n as f64;
            while si + 1 < seg.len() && acc + seg[si] < d {
                acc += seg[si];
                si += 1;
            }
            let f = if seg[si] > 0.0 {
                ((d - acc) / seg[si]).clamp(0.0, 1.0)
            } else {
                0.0
            };
            if let Some(c) = cell_of(lerp(pts[si], pts[si + 1], f)) {
                samples.push((c, (k as f64 / n as f64) as f32));
            }
        }
    }
    let mut runs: Vec<(u64, f32, f32)> = Vec::new();
    for &(c, pos) in &samples {
        match runs.last_mut() {
            Some(r) if r.0 == c => r.2 = pos,
            _ => runs.push((c, pos, pos)),
        }
    }
    runs
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::isochrone::h3_bands;
    use std::collections::HashSet;
    use waypath_core::types::*;
    use waypath_core::{GraphBuilder, RoadSpec};

    /// A two-way L-shaped road, 1.5 km east then 1.5 km north, and a short
    /// road of zero length.
    fn graph() -> (Graph, LatLng) {
        let mut b = GraphBuilder::new();
        let k = 110_574.0;
        let a = LatLng::new(-6.2, 106.8);
        let m = LatLng::new(-6.2, 106.8 + 1500.0 / k / 6.2f64.to_radians().cos());
        let z = LatLng::new(-6.2 + 1500.0 / k, m.lng);
        let (na, nz) = (b.add_node(a), b.add_node(z));
        b.add_road(&RoadSpec {
            from: na,
            to: nz,
            shape: vec![a, m, z],
            road_class: RoadClass::Local,
            zone: ZoneType::Rural,
            access_fwd: ACCESS_ALL,
            access_bwd: ACCESS_ALL,
            car_kmh: 36,
            moto_kmh: 36,
            width_dm: 50,
            flags: 0,
        });
        (b.finish("t").unwrap(), a)
    }

    fn edges(g: &Graph) -> (u32, u32) {
        let fwd = (0..g.num_edges() as u32)
            .find(|&e| !g.edge(e).geom_reversed())
            .unwrap();
        let bwd = (0..g.num_edges() as u32)
            .find(|&e| g.edge(e).geom_reversed())
            .unwrap();
        (fwd, bwd)
    }

    fn diff_share(a: &[Vec<u64>], b: &[Vec<u64>]) -> f64 {
        let (mut d, mut n) = (0, 0);
        for (x, y) in a.iter().zip(b) {
            let (sx, sy): (HashSet<_>, HashSet<_>) = (x.iter().collect(), y.iter().collect());
            d += sx.symmetric_difference(&sy).count();
            n += x.len().max(y.len());
        }
        d as f64 / n.max(1) as f64
    }

    #[test]
    fn matches_sampling_and_nests() {
        let (g, a) = graph();
        let (fwd, _) = edges(&g);
        let idx = H3RoadIndex::build(&g, 10).unwrap();
        assert!(idx.fits(&g));
        let len = g.edge(fwd).length_m;
        let pieces = vec![ReachedPiece {
            edge: fwd,
            pos_a: 0.0,
            pos_b: 1.0,
            t_a: 0.0,
            t_b: len / 10.0,
        }];
        let durations = [60, 120, 400];
        let new = idx.bands(&g, &pieces, &durations);
        let old = h3_bands(&g, &pieces, &durations, 10).unwrap();
        assert!(diff_share(&new, &old) < 0.1, "{new:?} vs {old:?}");
        assert!(new[0].len() < new[1].len() && new[1].len() < new[2].len());
        for w in new.windows(2) {
            assert!(w[0].iter().all(|c| w[1].binary_search(c).is_ok()));
        }
        let start = u64::from(
            h3o::LatLng::new(a.lat, a.lng)
                .unwrap()
                .to_cell(Resolution::Ten),
        );
        assert!(new[0].contains(&start));
        // Scratch is reset: the same query again gives the same answer.
        assert_eq!(idx.bands(&g, &pieces, &durations), new);
    }

    #[test]
    fn reversed_and_partial_pieces() {
        let (g, _) = graph();
        let (_, bwd) = edges(&g);
        let idx = H3RoadIndex::build(&g, 10).unwrap();
        let len = g.edge(bwd).length_m;
        // The backward edge reached from 30% to 70% of its length, with time
        // falling along it (as an inbound search gives).
        let pieces = vec![ReachedPiece {
            edge: bwd,
            pos_a: 0.3,
            pos_b: 0.7,
            t_a: 0.4 * len / 10.0,
            t_b: 0.0,
        }];
        let new = idx.bands(&g, &pieces, &[30, 1000]);
        let old = h3_bands(&g, &pieces, &[30, 1000], 10).unwrap();
        assert!(diff_share(&new, &old) < 0.15, "{new:?} vs {old:?}");
        // Nothing outside the reached part: the road's two ends are not in.
        let pts = g.edge_points(bwd);
        for p in [pts[0], *pts.last().unwrap()] {
            let c = u64::from(
                h3o::LatLng::new(p.lat, p.lng)
                    .unwrap()
                    .to_cell(Resolution::Ten),
            );
            assert!(!new[1].contains(&c));
        }
    }

    #[test]
    fn bad_resolution_and_other_graph() {
        let (g, _) = graph();
        assert!(H3RoadIndex::build(&g, 99).is_err());
        let idx = H3RoadIndex::build(&g, 9).unwrap();
        assert_eq!(idx.resolution(), 9);
        let mut b = GraphBuilder::new();
        let n = b.add_node(LatLng::new(-6.0, 106.0));
        let _ = n;
        let other = b.finish("other").unwrap();
        assert!(!idx.fits(&other));
    }
}
