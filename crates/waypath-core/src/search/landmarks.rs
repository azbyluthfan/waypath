//! Landmarks for A* (ALT): lower bounds on travel time between nodes from
//! precomputed times to and from a few landmark nodes and the triangle
//! inequality.
//!
//! The times are on a **lower-bound metric** given by the caller: a time per
//! directed edge that no search the landmarks serve can undercut. The server
//! uses each road's fastest car or motorbike time over every slot of the
//! loaded traffic data (and free-flow), so one set serves every motorized
//! request on that data; alternative penalties only add time. Access,
//! one-way and turn rules are not needed for validity: ignoring a rule only
//! lowers the bound, and an edge the metric gives no time is skipped.
//!
//! Times are whole seconds (`u16`, rounded down; `u16::MAX` = unreachable or
//! longer than 18 h), stored node-major so one node's times sit together.
//! Each bound subtracts one second for the rounding.

use crate::graph::{EdgeId, EdgeRecord, Graph, NodeId};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

const UNREACHABLE: u16 = u16::MAX;

pub struct Landmarks {
    k: usize,
    nodes: Vec<NodeId>,
    /// `from[v * k + i]`: time from landmark i to node v.
    from: Vec<u16>,
    /// `to[v * k + i]`: time from node v to landmark i.
    to: Vec<u16>,
}

/// One-to-all lower-bound times from `src` (forward along edges, or backward
/// when `reverse`), whole seconds rounded down.
fn dijkstra(g: &Graph, w: &[f32], src: NodeId, reverse: bool) -> Vec<u16> {
    let n = g.num_nodes();
    let mut dist = vec![f32::INFINITY; n];
    let mut heap = BinaryHeap::new();
    dist[src as usize] = 0.0;
    heap.push(Reverse((0u32, src)));
    while let Some(Reverse((dk, v))) = heap.pop() {
        let d = f32::from_bits(dk);
        if d > dist[v as usize] {
            continue;
        }
        let mut relax = |e: EdgeId, x: NodeId| {
            let c = w[e as usize];
            if !c.is_finite() {
                return;
            }
            let nd = d + c;
            if nd < dist[x as usize] {
                dist[x as usize] = nd;
                // Non-negative f32 bits order like the values.
                heap.push(Reverse((nd.to_bits(), x)));
            }
        };
        if reverse {
            for &e in g.in_edges(v) {
                relax(e, g.edge(e).tail);
            }
        } else {
            for e in g.out_edges(v) {
                relax(e, g.edge(e).head);
            }
        }
    }
    dist.into_iter()
        .map(|d| {
            if d.is_finite() {
                d.floor().min((UNREACHABLE - 1) as f32) as u16
            } else {
                UNREACHABLE
            }
        })
        .collect()
}

impl Landmarks {
    /// Picks up to `k` landmarks far apart (each the node farthest from those
    /// picked so far, starting from the node farthest from `seed`, within
    /// `seed`'s reach) and computes their times on the metric `lb` (seconds
    /// per edge; infinite = never usable).
    pub fn build(
        g: &Graph,
        k: usize,
        seed: NodeId,
        lb: impl Fn(EdgeId, &EdgeRecord) -> f32,
    ) -> Landmarks {
        let n = g.num_nodes();
        let w: Vec<f32> = (0..g.num_edges() as EdgeId)
            .map(|e| lb(e, g.edge(e)).max(0.0))
            .collect();
        let reach = dijkstra(g, &w, seed, false);
        let farthest = |score: &dyn Fn(usize) -> u16| -> Option<NodeId> {
            let mut best = None;
            let mut best_d = 0u16;
            for (v, &r) in reach.iter().enumerate() {
                let d = score(v);
                if r != UNREACHABLE && d != UNREACHABLE && d > best_d {
                    best_d = d;
                    best = Some(v as NodeId);
                }
            }
            best
        };
        let mut next = farthest(&|v| reach[v]).unwrap_or(seed);
        let mut nearest = vec![UNREACHABLE; n];
        let mut nodes = Vec::new();
        let mut cols: Vec<(Vec<u16>, Vec<u16>)> = Vec::new();
        for _ in 0..k {
            nodes.push(next);
            let f = dijkstra(g, &w, next, false);
            let t = dijkstra(g, &w, next, true);
            for v in 0..n {
                nearest[v] = nearest[v].min(f[v].min(t[v]));
            }
            cols.push((f, t));
            match farthest(&|v| nearest[v]) {
                Some(b) if !nodes.contains(&b) => next = b,
                _ => break,
            }
        }
        let k = nodes.len();
        let (mut from, mut to) = (vec![0u16; k * n], vec![0u16; k * n]);
        for (i, (f, t)) in cols.iter().enumerate() {
            for v in 0..n {
                from[v * k + i] = f[v];
                to[v * k + i] = t[v];
            }
        }
        Landmarks { k, nodes, from, to }
    }

    pub fn count(&self) -> usize {
        self.k
    }

    pub fn landmark_nodes(&self) -> &[NodeId] {
        &self.nodes
    }

    /// Memory held, bytes.
    pub fn bytes(&self) -> usize {
        (self.from.len() + self.to.len()) * 2
    }

    /// Prepares bounds towards a set of target nodes (minimum over them).
    pub fn towards(&self, targets: &[NodeId]) -> Bound<'_> {
        let k = self.k;
        let t = targets
            .iter()
            .map(|&t| {
                let o = t as usize * k;
                (self.from[o..o + k].to_vec(), self.to[o..o + k].to_vec())
            })
            .collect();
        Bound { lm: self, t }
    }
}

/// Lower bounds from any node to a fixed target set.
pub struct Bound<'a> {
    lm: &'a Landmarks,
    /// Per target: (from each landmark to it, from it to each landmark).
    t: Vec<(Vec<u16>, Vec<u16>)>,
}

impl Bound<'_> {
    /// Lower bound in seconds on the time from `v` to the nearest target.
    #[inline]
    pub fn seconds(&self, v: NodeId) -> f32 {
        let k = self.lm.k;
        let o = v as usize * k;
        let (fv, tv) = (&self.lm.from[o..o + k], &self.lm.to[o..o + k]);
        let mut best = i32::MAX;
        for (ft, tt) in &self.t {
            let mut lb = 0i32;
            for i in 0..k {
                // d(L,t) - d(L,v) <= d(v,t)
                if ft[i] != UNREACHABLE && fv[i] != UNREACHABLE {
                    lb = lb.max(ft[i] as i32 - fv[i] as i32 - 1);
                }
                // d(v,L) - d(t,L) <= d(v,t)
                if tv[i] != UNREACHABLE && tt[i] != UNREACHABLE {
                    lb = lb.max(tv[i] as i32 - tt[i] as i32 - 1);
                }
            }
            best = best.min(lb);
        }
        if best == i32::MAX {
            0.0
        } else {
            best.max(0) as f32
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::testgraph::grid;
    use super::super::{shortest_path, shortest_path_lm, Endpoint, Weighting, Workspace};
    use super::*;
    use crate::types::Mode;

    /// Car at each edge's own speed; the straight-line bound uses the
    /// fastest speed on the graph.
    struct Speeds;
    impl Weighting for Speeds {
        fn mode(&self) -> Mode {
            Mode::Car
        }
        fn edge_time(&self, e: EdgeId, rec: &EdgeRecord) -> f32 {
            metric(e, rec)
        }
        fn max_speed_mps(&self) -> f64 {
            80.0 / 3.6
        }
    }

    fn metric(_e: EdgeId, rec: &EdgeRecord) -> f32 {
        if rec.allows(Mode::Car) {
            rec.length_m / (rec.car_kmh as f32 / 3.6)
        } else {
            f32::INFINITY
        }
    }

    /// A grid with varied speeds and some one-way streets.
    fn varied(n: usize) -> Graph {
        let mut s: u64 = 0x1234_5678;
        grid(n, |r, c, _, _, spec| {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            spec.car_kmh = 20 + (s % 60) as u8;
            spec.moto_kmh = spec.car_kmh;
            if (r * 7 + c * 3) % 11 == 0 {
                spec.access_bwd = 0;
            }
        })
    }

    #[test]
    fn alt_finds_the_same_paths_with_fewer_edges_searched() {
        let g = varied(30);
        let lm = Landmarks::build(&g, 4, 0, metric);
        assert_eq!(lm.count(), 4);
        let w = Speeds;
        let mut ws = Workspace::new(g.num_edges());
        let (mut plain, mut alt) = (0usize, 0usize);
        let mut s: u64 = 99;
        let mut checked = 0;
        for _ in 0..60 {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            let a = (s % g.num_edges() as u64) as u32;
            let b = ((s >> 20) % g.num_edges() as u64) as u32;
            let ep = |e: u32| Endpoint {
                edges: vec![(e, 0.5)],
                offroad_s: 0.0,
                point: g.point_on_edge(e, 0.5),
            };
            let none = Default::default();
            let p1 = shortest_path(&g, &w, &mut ws, &ep(a), &ep(b), &none, None).unwrap();
            plain += ws.settled;
            let p2 =
                shortest_path_lm(&g, &w, &mut ws, &ep(a), &ep(b), &none, None, Some(&lm)).unwrap();
            alt += ws.settled;
            match (p1, p2) {
                (Some(x), Some(y)) => {
                    assert!((x.cost - y.cost).abs() < 1e-3, "{} vs {}", x.cost, y.cost);
                    checked += 1;
                }
                (None, None) => {}
                (x, y) => panic!("reachability differs: {:?} {:?}", x.is_some(), y.is_some()),
            }
        }
        assert!(checked > 40);
        // On the exact metric the bound is tight: far fewer edges searched.
        assert!(alt * 3 < plain, "alt settled {alt}, plain {plain}");
    }

    #[test]
    fn bounds_never_exceed_true_times() {
        let g = varied(15);
        let lm = Landmarks::build(&g, 3, 0, metric);
        let w: Vec<f32> = (0..g.num_edges() as EdgeId)
            .map(|e| metric(e, g.edge(e)))
            .collect();
        for t in [0u32, 37, 120, 224] {
            let b = lm.towards(&[t]);
            let exact = dijkstra(&g, &w, t, true);
            for v in 0..g.num_nodes() as u32 {
                if exact[v as usize] != UNREACHABLE {
                    assert!(b.seconds(v) <= exact[v as usize] as f32 + 1.0);
                }
            }
        }
    }
}
