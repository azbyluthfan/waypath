//! Point-to-point routing: edge-based A* and penalty-method alternatives.

use super::landmarks::Landmarks;
use super::{Deadline, Endpoint, SearchError, Weighting, Workspace};
use crate::geo::haversine_m;
use crate::graph::{EdgeId, GeomId, Graph, NONE};
use crate::types::RoadClass;
use std::collections::HashMap;
use std::time::Instant;

/// A path from a source position to a target position.
#[derive(Clone, Debug, PartialEq)]
pub struct RoutePath {
    pub edges: Vec<EdgeId>,
    /// Position on the first edge where the path starts.
    pub start_pos: f64,
    /// Position on the last edge where the path ends.
    pub end_pos: f64,
    /// Search cost in seconds (includes penalties and off-road legs).
    pub cost: f64,
}

impl RoutePath {
    /// (edge, from_pos, to_pos) for each traversed piece.
    pub fn pieces(&self) -> impl Iterator<Item = (EdgeId, f64, f64)> + '_ {
        let last = self.edges.len() - 1;
        self.edges.iter().enumerate().map(move |(i, &e)| {
            let a = if i == 0 { self.start_pos } else { 0.0 };
            let b = if i == last { self.end_pos } else { 1.0 };
            (e, a, b)
        })
    }
}

/// Fastest path by edge-based A*. `penalties` multiplies the cost of edges
/// by geometry (used by the alternatives search). Returns `Ok(None)` when the
/// target is unreachable.
pub fn shortest_path(
    g: &Graph,
    w: &dyn Weighting,
    ws: &mut Workspace,
    src: &Endpoint,
    dst: &Endpoint,
    penalties: &HashMap<GeomId, f32>,
    deadline: Option<Instant>,
) -> Result<Option<RoutePath>, SearchError> {
    shortest_path_lm(g, w, ws, src, dst, penalties, deadline, None)
}

/// [`shortest_path`] with landmark bounds (ALT) for motorized modes: the
/// heuristic is the larger of the straight-line bound and the landmark
/// bound to the target edges' tails. Both are lower bounds, so the path is
/// the same; fewer edges are searched.
#[allow(clippy::too_many_arguments)]
pub fn shortest_path_lm(
    g: &Graph,
    w: &dyn Weighting,
    ws: &mut Workspace,
    src: &Endpoint,
    dst: &Endpoint,
    penalties: &HashMap<GeomId, f32>,
    deadline: Option<Instant>,
    lm: Option<&Landmarks>,
) -> Result<Option<RoutePath>, SearchError> {
    astar(g, w, ws, src, dst, penalties, deadline, lm, f32::INFINITY)
}

/// A* returning the cheapest path costing at most `max_cost` (penalties
/// included), or `None`. The cap bounds alternative searches.
#[allow(clippy::too_many_arguments)]
fn astar(
    g: &Graph,
    w: &dyn Weighting,
    ws: &mut Workspace,
    src: &Endpoint,
    dst: &Endpoint,
    penalties: &HashMap<GeomId, f32>,
    deadline: Option<Instant>,
    lm: Option<&Landmarks>,
    max_cost: f32,
) -> Result<Option<RoutePath>, SearchError> {
    let mode = w.mode();
    let deadline = Deadline(deadline);
    let vmax = w.max_speed_mps().max(0.1);
    let cost = |e: EdgeId| -> f32 {
        let rec = g.edge(e);
        let t = w.edge_time(e, rec);
        t * penalties.get(&rec.geom_id()).copied().unwrap_or(1.0)
    };
    let tails: Vec<_> = dst.edges.iter().map(|&(t, _)| g.edge(t).tail).collect();
    let bound = lm
        .filter(|_| mode.is_motorized())
        .map(|l| l.towards(&tails));
    let h = |e: EdgeId| -> f32 {
        let head = g.edge(e).head;
        let euclid = (haversine_m(g.node(head), dst.point) / vmax) as f32;
        match &bound {
            Some(b) => euclid.max(b.seconds(head)),
            None => euclid,
        }
    };
    let fixed = src.offroad_s + dst.offroad_s;

    ws.start(g.num_edges());
    // best: (cost, last settled edge or NONE, target edge, target pos)
    let mut best: (f32, EdgeId, EdgeId, f64) = (f32::INFINITY, NONE, NONE, 0.0);
    let mut start_pos_of = HashMap::new();

    for &(e, pos) in &src.edges {
        let c = cost(e);
        if !c.is_finite() {
            continue;
        }
        start_pos_of.insert(e, pos);
        // Same edge, target ahead of source.
        for &(t, tpos) in &dst.edges {
            if t == e && tpos >= pos {
                let cand = fixed + ((tpos - pos) as f32) * c;
                if cand < best.0 {
                    best = (cand, NONE, e, tpos);
                }
            }
        }
        let d = fixed + ((1.0 - pos) as f32) * c;
        if d < ws.dist(e) {
            ws.set(e, d, NONE);
            ws.push(e, d, d + h(e));
        }
    }

    while let Some(item) = ws.heap.pop() {
        if item.dist > ws.dist(item.edge) {
            continue;
        }
        if item.key >= best.0 || item.key > max_cost {
            break;
        }
        ws.settled += 1;
        deadline.check(ws.settled)?;
        let e = item.edge;
        let d = item.dist;
        for o in g.out_edges(g.edge(e).head) {
            let ro = g.edge(o);
            if !ro.allows(mode) || !g.turn_allowed(e, o, mode) {
                continue;
            }
            let c = cost(o);
            if !c.is_finite() {
                continue;
            }
            for &(t, tpos) in &dst.edges {
                if t == o {
                    let cand = d + (tpos as f32) * c;
                    if cand < best.0 {
                        best = (cand, e, o, tpos);
                    }
                }
            }
            let nd = d + c;
            if nd < ws.dist(o) {
                ws.set(o, nd, e);
                ws.push(o, nd, nd + h(o));
            }
        }
    }

    if !best.0.is_finite() || best.0 > max_cost {
        return Ok(None);
    }
    let (total, last, target, end_pos) = best;
    let mut edges = vec![target];
    let mut cur = last;
    while cur != NONE {
        edges.push(cur);
        cur = ws.parent(cur);
    }
    edges.reverse();
    // If the target edge was reached directly as the same source edge, `edges` is [target].
    let start_pos = start_pos_of.get(&edges[0]).copied().unwrap_or(0.0);
    Ok(Some(RoutePath {
        edges,
        start_pos,
        end_pos,
        cost: total as f64,
    }))
}

/// True (unpenalised) statistics of a path.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PathStats {
    pub duration_s: f64,
    pub distance_m: f64,
    /// Travel time on edges that fell back to free-flow.
    pub fallback_s: f64,
    /// Travel time on edges that used a per-road speed.
    pub road_speed_s: f64,
    /// Distance per road class.
    pub class_distance_m: [f64; RoadClass::COUNT],
}

pub fn path_stats(g: &Graph, w: &dyn Weighting, path: &RoutePath, offroad_s: f64) -> PathStats {
    let mut s = PathStats {
        duration_s: offroad_s,
        ..Default::default()
    };
    for (e, a, b) in path.pieces() {
        let rec = g.edge(e);
        let frac = (b - a).max(0.0);
        let t = w.edge_time(e, rec) as f64 * frac;
        let d = rec.length_m as f64 * frac;
        s.duration_s += t;
        s.distance_m += d;
        match w.time_source(e, rec) {
            super::TimeSource::Fallback => s.fallback_s += t,
            super::TimeSource::RoadSpeed => s.road_speed_s += t,
            _ => {}
        }
        s.class_distance_m[rec.road_class as usize] += d;
    }
    s
}

/// Options for the penalty-method alternatives search.
#[derive(Clone, Copy, Debug)]
pub struct AltOptions {
    pub max_paths: usize,
    /// Max shared length with any accepted path, as a share of the candidate's length.
    pub max_overlap: f64,
    /// Max true duration relative to the fastest path.
    pub max_stretch: f64,
    /// Weight multiplier applied to edges of every path found.
    pub penalty: f32,
    pub max_iterations: usize,
}

impl Default for AltOptions {
    fn default() -> Self {
        AltOptions {
            max_paths: 3,
            max_overlap: 0.6,
            max_stretch: 1.3,
            penalty: 1.4,
            max_iterations: 10,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Alternative {
    pub path: RoutePath,
    pub stats: PathStats,
    /// Shared length with the fastest path, as a share of this path's length.
    pub overlap_with_best: f64,
}

fn coverage(g: &Graph, p: &RoutePath) -> HashMap<GeomId, f64> {
    let mut m = HashMap::new();
    for (e, a, b) in p.pieces() {
        let rec = g.edge(e);
        *m.entry(rec.geom_id()).or_insert(0.0) += rec.length_m as f64 * (b - a).max(0.0);
    }
    m
}

fn overlap(cand: &HashMap<GeomId, f64>, cand_len: f64, other: &HashMap<GeomId, f64>) -> f64 {
    if cand_len <= 0.0 {
        return 1.0;
    }
    let shared: f64 = cand
        .iter()
        .filter_map(|(g, l)| other.get(g).map(|o| l.min(*o)))
        .sum();
    (shared / cand_len).min(1.0)
}

/// Top-K distinct paths by the penalty method, ranked by true duration.
/// Returns an empty vector when the target is unreachable.
pub fn alternatives(
    g: &Graph,
    w: &dyn Weighting,
    ws: &mut Workspace,
    src: &Endpoint,
    dst: &Endpoint,
    opts: &AltOptions,
    deadline: Option<Instant>,
) -> Result<Vec<Alternative>, SearchError> {
    alternatives_lm(g, w, ws, src, dst, opts, deadline, None)
}

/// [`alternatives`] with landmark bounds ([`shortest_path_lm`]). Penalties
/// only add time, so the bounds stay valid for every iteration.
#[allow(clippy::too_many_arguments)]
pub fn alternatives_lm(
    g: &Graph,
    w: &dyn Weighting,
    ws: &mut Workspace,
    src: &Endpoint,
    dst: &Endpoint,
    opts: &AltOptions,
    deadline: Option<Instant>,
    lm: Option<&Landmarks>,
) -> Result<Vec<Alternative>, SearchError> {
    let offroad = (src.offroad_s + dst.offroad_s) as f64;
    let mut penalties: HashMap<GeomId, f32> = HashMap::new();
    let mut accepted: Vec<(Alternative, HashMap<GeomId, f64>)> = Vec::new();

    // A road's penalty grows by `penalty` each time a found path uses it, up
    // to `penalty^2`. Any acceptable alternative then costs at most
    // max_penalty x max_stretch x best (penalised), which bounds every search
    // after the first: without the cap, roads no alternative can avoid (a
    // single access road) were penalised up to 1.4^12 and the searches grew
    // to millions of edges.
    let max_penalty = opts.penalty.max(1.0) * opts.penalty.max(1.0);
    let mut cap = f32::INFINITY;
    for _ in 0..opts.max_iterations.max(1) {
        if accepted.len() >= opts.max_paths {
            break;
        }
        let Some(path) = astar(g, w, ws, src, dst, &penalties, deadline, lm, cap)? else {
            break;
        };
        let stats = path_stats(g, w, &path, offroad);
        let cov = coverage(g, &path);
        let mut raised = false;
        for gid in cov.keys() {
            let p = penalties.entry(*gid).or_insert(1.0);
            if *p < max_penalty {
                *p = (*p * opts.penalty).min(max_penalty);
                raised = true;
            }
        }
        if accepted.is_empty() {
            cap = (max_penalty as f64 * opts.max_stretch * stats.duration_s * 1.001) as f32;
            accepted.push((
                Alternative {
                    path,
                    stats,
                    overlap_with_best: 1.0,
                },
                cov,
            ));
            continue;
        }
        let best_dur = accepted[0].0.stats.duration_s;
        if !raised {
            // Every road on it is at the highest penalty: later searches
            // would find this path again.
            break;
        }
        if stats.duration_s > opts.max_stretch * best_dur {
            continue;
        }
        let distinct = accepted
            .iter()
            .all(|(_, c)| overlap(&cov, stats.distance_m, c) <= opts.max_overlap);
        if !distinct {
            continue;
        }
        let ob = overlap(&cov, stats.distance_m, &accepted[0].1);
        accepted.push((
            Alternative {
                path,
                stats,
                overlap_with_best: ob,
            },
            cov,
        ));
    }

    let mut out: Vec<Alternative> = accepted.into_iter().map(|(a, _)| a).collect();
    out.sort_by(|a, b| a.stats.duration_s.total_cmp(&b.stats.duration_s));
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::super::testgraph::{grid, node_at, Flat};
    use super::*;
    use crate::snap::SnapIndex;
    use crate::types::{Mode, ACCESS_ALL};

    fn endpoint(g: &Graph, idx: &SnapIndex, p: crate::geo::LatLng, mode: Mode) -> Endpoint {
        endpoint_r(g, idx, p, mode, 500.0)
    }

    fn endpoint_r(
        g: &Graph,
        idx: &SnapIndex,
        p: crate::geo::LatLng,
        mode: Mode,
        r: f64,
    ) -> Endpoint {
        let s = idx.snap(g, p, mode, r).unwrap();
        Endpoint {
            edges: s.edges(g, mode),
            offroad_s: 0.0,
            point: s.point,
        }
    }

    #[test]
    fn fastest_path_on_grid() {
        let g = grid(5, |_, _, _, _, _| {});
        let idx = SnapIndex::new(&g);
        let w = Flat(Mode::Car);
        let mut ws = Workspace::new(g.num_edges());
        let a = endpoint(&g, &idx, g.node(node_at(5, 0, 0)), Mode::Car);
        let b = endpoint(&g, &idx, g.node(node_at(5, 4, 4)), Mode::Car);
        let p = shortest_path(&g, &w, &mut ws, &a, &b, &HashMap::new(), None)
            .unwrap()
            .unwrap();
        let s = path_stats(&g, &w, &p, 0.0);
        // Manhattan distance: 8 blocks of ~110 m.
        let block = crate::geo::haversine_m(g.node(0), g.node(1));
        let expect = 4.0 * block + 4.0 * crate::geo::haversine_m(g.node(0), g.node(5));
        assert!(
            (s.distance_m - expect).abs() < 1.0,
            "{} vs {}",
            s.distance_m,
            expect
        );
        assert!((s.duration_s - expect / 10.0).abs() < 0.5);
    }

    #[test]
    fn one_way_respected_per_mode() {
        // Make every road in row 0 one-way eastbound for cars, two-way for cycles.
        let g = grid(3, |r, _, r2, _, s| {
            if r == 0 && r2 == 0 {
                s.access_bwd = ACCESS_ALL & !Mode::Car.bit() & !Mode::Motorbike.bit();
            }
        });
        let idx = SnapIndex::new(&g);
        let mut ws = Workspace::new(g.num_edges());
        let from = g.node(node_at(3, 0, 2));
        let to = g.node(node_at(3, 0, 0));
        let car = Flat(Mode::Car);
        let cyc = Flat(Mode::Cycle);
        let pc = shortest_path(
            &g,
            &car,
            &mut ws,
            &endpoint(&g, &idx, from, Mode::Car),
            &endpoint(&g, &idx, to, Mode::Car),
            &HashMap::new(),
            None,
        )
        .unwrap()
        .unwrap();
        let pb = shortest_path(
            &g,
            &cyc,
            &mut ws,
            &endpoint(&g, &idx, from, Mode::Cycle),
            &endpoint(&g, &idx, to, Mode::Cycle),
            &HashMap::new(),
            None,
        )
        .unwrap()
        .unwrap();
        let dc = path_stats(&g, &car, &pc, 0.0).distance_m;
        let db = path_stats(&g, &cyc, &pb, 0.0).distance_m;
        assert!(dc > db * 1.5, "car must detour: car {dc} cycle {db}");
    }

    #[test]
    fn alternatives_are_distinct() {
        let g = grid(6, |_, _, _, _, _| {});
        let idx = SnapIndex::new(&g);
        let w = Flat(Mode::Car);
        let mut ws = Workspace::new(g.num_edges());
        let a = endpoint(&g, &idx, g.node(node_at(6, 0, 0)), Mode::Car);
        let b = endpoint(&g, &idx, g.node(node_at(6, 5, 5)), Mode::Car);
        let opts = AltOptions {
            max_paths: 3,
            ..Default::default()
        };
        let alts = alternatives(&g, &w, &mut ws, &a, &b, &opts, None).unwrap();
        assert!(alts.len() >= 2, "got {}", alts.len());
        for x in &alts[1..] {
            assert!(x.overlap_with_best <= 0.6 + 1e-9);
            assert!(x.stats.duration_s <= 1.3 * alts[0].stats.duration_s + 1e-6);
        }
        assert!(alts
            .windows(2)
            .all(|p| p[0].stats.duration_s <= p[1].stats.duration_s));
    }

    #[test]
    fn unreachable_returns_none() {
        // Cars banned everywhere except two disconnected stubs.
        let g = grid(3, |r, c, _, _, s| {
            if !(r == 0 && c == 0) && !(r == 2 && c == 1) {
                s.access_fwd &= !Mode::Car.bit();
                s.access_bwd &= !Mode::Car.bit();
            }
        });
        let idx = SnapIndex::new(&g);
        let mut ws = Workspace::new(g.num_edges());
        let w = Flat(Mode::Car);
        // A small radius keeps each end on its own stub (with 500 m the far
        // end would snap onto the main component, which is the point of it).
        let a = endpoint_r(&g, &idx, g.node(node_at(3, 0, 0)), Mode::Car, 50.0);
        let b = endpoint_r(&g, &idx, g.node(node_at(3, 2, 2)), Mode::Car, 50.0);
        assert!(
            shortest_path(&g, &w, &mut ws, &a, &b, &HashMap::new(), None)
                .unwrap()
                .is_none()
        );
    }
}
