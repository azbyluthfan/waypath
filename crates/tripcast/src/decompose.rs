//! Map-match and decompose (design A6 [5]) on Waypath's own graph.
//!
//! The provider's route line is matched with the traffic importer's
//! corridor matcher (roads within 20 m of the line, shortest path between
//! its ends obeying car access, one-way and turn rules, length check,
//! ambiguity check), first as a whole.
//!
//! If that fails, a spot of the route disagrees with our map: a road we
//! close to cars (a tagged width under 2.5 m) or have one-way, a road we
//! lack. Then the route is matched in the **longest runs** around such
//! spots: from the current point, the longest prefix that still matches
//! (binary search on the line's points), then a short skip past the bad
//! spot, and again. Long runs keep their ends off stacked and parallel
//! roads, so they stay unambiguous; fixed pieces did not (measured on real
//! TomTom and HERE routes in Jakarta: most 3 km pieces along an elevated
//! toll road or a service-road pair were ambiguous). A run that stays
//! ambiguous counts as unmatched rather than guessed: toll versus arterial
//! is exactly what the factors separate.
//!
//! Result: length and our free-flow car time per (zone type, road class)
//! over the matched part, plus the matched share of the line.

use std::collections::BTreeMap;
use waypath_core::geo::{haversine_m, lerp};
use waypath_core::search::Weighting;
use waypath_core::snap::SnapIndex;
use waypath_core::{Graph, LatLng, Mode, RoadClass, ZoneType};
use waypath_speeds::{SpeedBounds, SpeedConfig, TrafficMode, TravelTime};
use waypath_traffic::links::{Confidence, OsmIndex};
use waypath_traffic::matcher::{MatchConfig, Matcher};

use crate::store::CellPart;

/// What decomposition needs, built once per run.
pub struct Context {
    pub graph: std::sync::Arc<Graph>,
    pub snap: SnapIndex,
    osm: OsmIndex,
    pub speeds: SpeedConfig,
    pub bounds: SpeedBounds,
    pub match_cfg: MatchConfig,
}

impl Context {
    pub fn new(graph: std::sync::Arc<Graph>, speeds: SpeedConfig) -> Context {
        let snap = SnapIndex::new(&graph);
        let bounds = SpeedBounds::from_graph(&graph);
        Context {
            graph,
            snap,
            // Routes carry no OSM ids, so no index is needed.
            osm: OsmIndex::new(Vec::new()),
            speeds,
            bounds,
            match_cfg: MatchConfig::default(),
        }
    }

    pub fn free_flow(&self) -> TravelTime<'_> {
        TravelTime {
            mode: Mode::Car,
            cfg: &self.speeds,
            bounds: self.bounds,
            traffic: TrafficMode::FreeFlow,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Decomposition {
    pub line_m: f64,
    pub matched_m: f64,
    pub cells: Vec<CellPart>,
}

pub fn line_length(line: &[LatLng]) -> f64 {
    line.windows(2).map(|w| haversine_m(w[0], w[1])).sum()
}

/// Cuts a line into consecutive pieces of about `chunk_m` (the last piece
/// absorbs a short remainder). Pieces share their end points.
pub fn chunks(line: &[LatLng], chunk_m: f64) -> Vec<Vec<LatLng>> {
    let total = line_length(line);
    if line.len() < 2 || total <= chunk_m * 1.5 {
        return vec![line.to_vec()];
    }
    let n = (total / chunk_m).round().max(1.0) as usize;
    let step = total / n as f64;
    let mut out = Vec::with_capacity(n);
    let mut cur = vec![line[0]];
    let mut acc = 0.0; // distance at the start of the current line segment
    let mut next_cut = step;
    for w in line.windows(2) {
        let l = haversine_m(w[0], w[1]);
        while out.len() + 1 < n && acc + l >= next_cut && l > 0.0 {
            let p = lerp(w[0], w[1], ((next_cut - acc) / l).clamp(0.0, 1.0));
            cur.push(p);
            out.push(std::mem::replace(&mut cur, vec![p]));
            next_cut += step;
        }
        cur.push(w[1]);
        acc += l;
    }
    out.push(cur);
    out
}

/// Shortest run worth matching, in metres.
const MIN_RUN_M: f64 = 150.0;

/// Index of the first point at least `d` metres along `line` from `from`
/// (the last point if the line is shorter).
fn index_after(cum: &[f64], from: usize, d: f64) -> usize {
    let target = cum[from] + d;
    match cum[from..].iter().position(|&c| c >= target) {
        Some(i) => from + i,
        None => cum.len() - 1,
    }
}

/// Matches `line` as a sequence of maximal runs, skipping `skip_m` past
/// each spot where nothing matches. Returns each unambiguous run's point
/// range and path.
fn longest_runs(
    m: &Matcher,
    line: &[LatLng],
    skip_m: f64,
) -> Vec<(std::ops::Range<usize>, waypath_core::search::RoutePath)> {
    let mut cum = Vec::with_capacity(line.len());
    let mut acc = 0.0;
    cum.push(0.0);
    for w in line.windows(2) {
        acc += haversine_m(w[0], w[1]);
        cum.push(acc);
    }
    let last = line.len() - 1;
    let mut out = Vec::new();
    let mut i = 0;
    while i < last && cum[last] - cum[i] >= MIN_RUN_M {
        let lo = index_after(&cum, i, MIN_RUN_M).max(i + 1);
        // Largest j in [lo, last] whose prefix i..=j matches at all; a bad
        // spot makes every longer prefix fail, so this is a binary search.
        let try_to = |j: usize| m.match_line(&line[i..=j], Mode::Car);
        let mut best = None;
        let whole = try_to(last);
        if whole.is_ok() {
            best = Some((last, whole));
        } else {
            let (mut a, mut b) = (lo, last); // b fails
            let first = try_to(lo);
            if first.is_ok() {
                best = Some((lo, first));
                while b - a > 1 {
                    let mid = (a + b) / 2;
                    let r = try_to(mid);
                    if r.is_ok() {
                        a = mid;
                        best = Some((mid, r));
                    } else {
                        b = mid;
                    }
                }
            }
        }
        match best {
            Some((j, Ok((path, Confidence::High)))) => {
                out.push((i..j + 1, path));
                if j == last {
                    break;
                }
                // The bad spot is just past j.
                i = index_after(&cum, j, skip_m).max(j + 1);
            }
            Some((j, _)) => {
                // Matched only ambiguously as far as it goes.
                i = index_after(&cum, j, skip_m).max(j + 1);
            }
            None => i = index_after(&cum, i, skip_m).max(i + 1),
        }
    }
    out
}

/// The unambiguous matched runs of `line`: point range and path on our
/// graph. The whole route first: its ends lie off any stacked road, so it
/// is rarely ambiguous. Only if that fails, the longest runs.
pub fn match_runs(
    ctx: &Context,
    line: &[LatLng],
    skip_m: f64,
) -> Vec<(std::ops::Range<usize>, waypath_core::search::RoutePath)> {
    if line.len() < 2 {
        return Vec::new();
    }
    let m = Matcher {
        graph: &ctx.graph,
        snap: &ctx.snap,
        osm: &ctx.osm,
        cfg: ctx.match_cfg.clone(),
    };
    match m.match_line(line, Mode::Car) {
        Ok((path, Confidence::High)) => vec![(0..line.len(), path)],
        _ => longest_runs(&m, line, skip_m),
    }
}

pub fn decompose(ctx: &Context, line: &[LatLng], skip_m: f64) -> Decomposition {
    let g = &*ctx.graph;
    let ff = ctx.free_flow();
    let mut by: BTreeMap<(ZoneType, RoadClass), (f64, f64)> = BTreeMap::new();
    let mut d = Decomposition {
        line_m: line_length(line),
        ..Default::default()
    };
    let mut paths = Vec::new();
    for (run, path) in match_runs(ctx, line, skip_m) {
        d.matched_m += line_length(&line[run]);
        paths.push(path);
    }
    for path in &paths {
        for (e, a, b) in path.pieces() {
            let r = g.edge(e);
            let f = (b - a).max(0.0);
            let c = by.entry((r.zone(), r.road_class())).or_default();
            c.0 += r.length_m as f64 * f;
            c.1 += ff.edge_time(e, r) as f64 * f;
        }
    }
    d.cells = by
        .into_iter()
        .filter(|(_, (len, _))| *len > 0.0)
        .map(|((zone, class), (length_m, free_flow_s))| CellPart {
            zone,
            class,
            length_m,
            free_flow_s,
        })
        .collect();
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chunks_cover_the_line() {
        let k = 1.0 / 110_574.0;
        let line: Vec<LatLng> = (0..=100)
            .map(|i| LatLng::new(-6.2 + i as f64 * 100.0 * k, 106.8))
            .collect();
        let total = line_length(&line); // 10 km
        let cs = chunks(&line, 3000.0);
        assert_eq!(cs.len(), 3);
        let sum: f64 = cs.iter().map(|c| line_length(c)).sum();
        assert!((sum - total).abs() < 1e-6);
        for c in &cs {
            assert!((line_length(c) - total / 3.0).abs() < 1.0);
        }
        for w in cs.windows(2) {
            assert_eq!(w[0].last(), w[1].first());
        }
        assert_eq!(chunks(&line, 8000.0).len(), 1);
    }
}
