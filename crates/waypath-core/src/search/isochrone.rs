//! Bounded Dijkstra for isochrones, outbound (forward) or inbound (backward).

use super::{Deadline, Endpoint, SearchError, Weighting, Workspace};
use crate::graph::{EdgeId, Graph, NONE};
use std::time::Instant;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Everywhere reachable from the center.
    Outbound,
    /// Everywhere that can reach the center.
    Inbound,
}

/// A reached part of a directed edge between positions `pos_a <= pos_b`.
/// Travel time varies linearly from `t_a` (at `pos_a`) to `t_b` (at `pos_b`):
/// increasing for outbound, decreasing for inbound.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReachedPiece {
    pub edge: EdgeId,
    pub pos_a: f64,
    pub pos_b: f64,
    pub t_a: f32,
    pub t_b: f32,
}

impl ReachedPiece {
    pub fn min_time(&self) -> f32 {
        self.t_a.min(self.t_b)
    }
    /// Time at absolute position `pos` within the piece.
    pub fn time_at(&self, pos: f64) -> f32 {
        let span = self.pos_b - self.pos_a;
        if span <= 0.0 {
            return self.t_a;
        }
        let f = ((pos - self.pos_a) / span) as f32;
        self.t_a + (self.t_b - self.t_a) * f
    }
}

/// Every edge piece reachable within `max_s` seconds. Pieces may extend past
/// `max_s` on their far end; callers cut them at each requested duration.
pub fn isochrone(
    g: &Graph,
    w: &dyn Weighting,
    ws: &mut Workspace,
    center: &Endpoint,
    dir: Direction,
    max_s: f32,
    deadline: Option<Instant>,
) -> Result<Vec<ReachedPiece>, SearchError> {
    let mode = w.mode();
    let deadline = Deadline(deadline);
    ws.start(g.num_edges());
    let mut pieces = Vec::new();
    let off = center.offroad_s;

    for &(e, pos) in &center.edges {
        let c = w.edge_time(e, g.edge(e));
        if !c.is_finite() || off >= max_s {
            continue;
        }
        let d = match dir {
            Direction::Outbound => {
                let d = off + ((1.0 - pos) as f32) * c;
                pieces.push(ReachedPiece {
                    edge: e,
                    pos_a: pos,
                    pos_b: 1.0,
                    t_a: off,
                    t_b: d,
                });
                d
            }
            Direction::Inbound => {
                let d = off + (pos as f32) * c;
                pieces.push(ReachedPiece {
                    edge: e,
                    pos_a: 0.0,
                    pos_b: pos,
                    t_a: d,
                    t_b: off,
                });
                d
            }
        };
        if d < ws.dist(e) {
            ws.set(e, d, NONE);
            ws.push(e, d, d);
        }
    }

    while let Some(item) = ws.heap.pop() {
        if item.dist > ws.dist(item.edge) {
            continue;
        }
        if item.dist > max_s {
            break;
        }
        ws.settled += 1;
        deadline.check(ws.settled)?;
        let e = item.edge;
        let d = item.dist;
        match dir {
            Direction::Outbound => {
                for o in g.out_edges(g.edge(e).head) {
                    let ro = g.edge(o);
                    if !ro.allows(mode) || !g.turn_allowed(e, o, mode) {
                        continue;
                    }
                    let nd = d + w.edge_time(o, ro);
                    if nd < ws.dist(o) {
                        ws.set(o, nd, e);
                        ws.push(o, nd, nd);
                    }
                }
            }
            Direction::Inbound => {
                for &q in g.in_edges(g.edge(e).tail) {
                    let rq = g.edge(q);
                    if !rq.allows(mode) || !g.turn_allowed(q, e, mode) {
                        continue;
                    }
                    let nd = d + w.edge_time(q, rq);
                    if nd < ws.dist(q) {
                        ws.set(q, nd, e);
                        ws.push(q, nd, nd);
                    }
                }
            }
        }
    }

    // Every relaxation into an edge whose near end is within max_s came from a
    // settled edge, so tentative labels of those edges are final.
    for i in 0..ws.touched.len() {
        let e = ws.touched[i];
        if ws.parent(e) == NONE {
            continue; // center edge, already emitted
        }
        let d = ws.dist(e);
        let near = d - w.edge_time(e, g.edge(e));
        if near >= max_s {
            continue;
        }
        pieces.push(match dir {
            Direction::Outbound => ReachedPiece {
                edge: e,
                pos_a: 0.0,
                pos_b: 1.0,
                t_a: near,
                t_b: d,
            },
            Direction::Inbound => ReachedPiece {
                edge: e,
                pos_a: 0.0,
                pos_b: 1.0,
                t_a: d,
                t_b: near,
            },
        });
    }
    Ok(pieces)
}

#[cfg(test)]
mod tests {
    use super::super::testgraph::{grid, node_at, Flat};
    use super::*;
    use crate::search::{path_stats, shortest_path};
    use crate::snap::SnapIndex;
    use crate::types::{Mode, ACCESS_ALL};
    use std::collections::HashMap;

    fn ep(g: &Graph, idx: &SnapIndex, n: u32) -> Endpoint {
        let s = idx.snap(g, g.node(n), Mode::Car, 100.0).unwrap();
        Endpoint {
            edges: s.edges(g, Mode::Car),
            offroad_s: 0.0,
            point: s.point,
        }
    }

    /// Time of a node = min over pieces touching it.
    fn node_time(g: &Graph, pieces: &[ReachedPiece], n: u32, dir: Direction) -> Option<f32> {
        pieces
            .iter()
            .filter_map(|p| {
                let r = g.edge(p.edge);
                match dir {
                    Direction::Outbound if r.head == n && p.pos_b >= 1.0 => Some(p.t_b),
                    Direction::Inbound if r.tail == n && p.pos_a <= 0.0 => Some(p.t_a),
                    _ => None,
                }
            })
            .reduce(f32::min)
    }

    #[test]
    fn inbound_matches_routing_with_one_ways() {
        // Column 1 is one-way southbound for cars.
        let g = grid(5, |_, c, _, c2, s| {
            if c == 1 && c2 == 1 {
                s.access_bwd = ACCESS_ALL & !Mode::Car.bit();
            }
        });
        let idx = SnapIndex::new(&g);
        let w = Flat(Mode::Car);
        let mut ws = Workspace::new(g.num_edges());
        let center = node_at(5, 2, 2);
        let inbound = isochrone(
            &g,
            &w,
            &mut ws,
            &ep(&g, &idx, center),
            Direction::Inbound,
            10_000.0,
            None,
        )
        .unwrap();
        let outbound = isochrone(
            &g,
            &w,
            &mut ws,
            &ep(&g, &idx, center),
            Direction::Outbound,
            10_000.0,
            None,
        )
        .unwrap();
        // Inbound correctness check from the design: time(A -> center) equals inbound label of A.
        for n in [
            node_at(5, 0, 1),
            node_at(5, 4, 1),
            node_at(5, 0, 0),
            node_at(5, 4, 4),
        ] {
            let p = shortest_path(
                &g,
                &w,
                &mut ws,
                &ep(&g, &idx, n),
                &ep(&g, &idx, center),
                &HashMap::new(),
                None,
            )
            .unwrap()
            .unwrap();
            let route_t = path_stats(&g, &w, &p, 0.0).duration_s as f32;
            let iso_t = node_time(&g, &inbound, n, Direction::Inbound).unwrap();
            assert!(
                (route_t - iso_t).abs() < 0.5,
                "node {n}: route {route_t} inbound {iso_t}"
            );
            let p = shortest_path(
                &g,
                &w,
                &mut ws,
                &ep(&g, &idx, center),
                &ep(&g, &idx, n),
                &HashMap::new(),
                None,
            )
            .unwrap()
            .unwrap();
            let route_t = path_stats(&g, &w, &p, 0.0).duration_s as f32;
            let iso_t = node_time(&g, &outbound, n, Direction::Outbound).unwrap();
            assert!(
                (route_t - iso_t).abs() < 0.5,
                "node {n}: route {route_t} outbound {iso_t}"
            );
        }
        // Center at the bottom of the one-way column: arriving from the top is
        // direct (4 blocks), leaving towards the top needs a detour (6 blocks).
        let c2 = ep(&g, &idx, node_at(5, 4, 1));
        let inb = isochrone(&g, &w, &mut ws, &c2, Direction::Inbound, 10_000.0, None).unwrap();
        let outb = isochrone(&g, &w, &mut ws, &c2, Direction::Outbound, 10_000.0, None).unwrap();
        let a = node_time(&g, &inb, node_at(5, 0, 1), Direction::Inbound).unwrap();
        let b = node_time(&g, &outb, node_at(5, 0, 1), Direction::Outbound).unwrap();
        assert!(b > a * 1.3, "inbound {a} outbound {b}");
    }

    #[test]
    fn bound_limits_reach() {
        let g = grid(9, |_, _, _, _, _| {});
        let idx = SnapIndex::new(&g);
        let w = Flat(Mode::Car);
        let mut ws = Workspace::new(g.num_edges());
        let pieces = isochrone(
            &g,
            &w,
            &mut ws,
            &ep(&g, &idx, node_at(9, 4, 4)),
            Direction::Outbound,
            25.0,
            None,
        )
        .unwrap();
        assert!(pieces.iter().all(|p| p.min_time() < 25.0));
        // ~11 s per block: corners (8 blocks away) must not be reached.
        assert!(node_time(&g, &pieces, node_at(9, 0, 0), Direction::Outbound).is_none());
        assert!(node_time(&g, &pieces, node_at(9, 4, 5), Direction::Outbound).is_some());
    }
}
