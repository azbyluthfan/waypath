//! Search algorithms over the directed edge graph.
//!
//! All searches are *edge-based*: a label belongs to a directed edge and
//! means "time at the head of this edge" (or, for backward searches, "time
//! from the tail of this edge to the target"). That is what makes turn
//! restrictions exact without building a separate expanded graph.

mod isochrone;
pub mod landmarks;
mod route;

pub use isochrone::{isochrone, Direction, ReachedPiece};
pub use route::{
    alternatives, alternatives_lm, path_stats, shortest_path, shortest_path_lm, AltOptions,
    Alternative, PathStats, RoutePath,
};

use crate::geo::LatLng;
use crate::graph::{EdgeId, EdgeRecord, NONE};
use crate::types::Mode;
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::time::Instant;

/// Where an edge's travel time came from (for reporting).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimeSource {
    /// No traffic model applies (free-flow on purpose, walk, cycle).
    Constant,
    /// A speed measured for this road (per-road speeds).
    RoadSpeed,
    /// The zone x class x slot factor table.
    Factor,
    /// Traffic was wanted but nothing applied: free-flow.
    Fallback,
}

/// Travel-time function used by every search.
pub trait Weighting: Sync {
    fn mode(&self) -> Mode;
    /// Seconds to traverse the whole edge `e` (whose record is `rec`);
    /// `f32::INFINITY` when the edge is not usable by this mode.
    fn edge_time(&self, e: EdgeId, rec: &EdgeRecord) -> f32;
    /// Upper bound on speed in m/s for this mode (A* heuristic).
    fn max_speed_mps(&self) -> f64;
    /// Where the edge's time came from.
    fn time_source(&self, _e: EdgeId, _rec: &EdgeRecord) -> TimeSource {
        TimeSource::Constant
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum SearchError {
    #[error("search deadline exceeded")]
    DeadlineExceeded,
}

/// One end of a search: candidate directed edges with positions, plus the
/// off-road time from the query point to the road.
#[derive(Clone, Debug)]
pub struct Endpoint {
    pub edges: Vec<(EdgeId, f64)>,
    pub offroad_s: f32,
    pub point: LatLng,
}

#[derive(Clone, Copy, Debug)]
struct Item {
    key: f32,
    dist: f32,
    edge: EdgeId,
}

impl PartialEq for Item {
    fn eq(&self, o: &Self) -> bool {
        self.cmp(o) == Ordering::Equal
    }
}
impl Eq for Item {}
impl PartialOrd for Item {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Item {
    // Reversed: BinaryHeap is a max-heap, we want the smallest key first.
    fn cmp(&self, o: &Self) -> Ordering {
        o.key
            .total_cmp(&self.key)
            .then_with(|| o.edge.cmp(&self.edge))
    }
}

/// Reusable per-thread search state. Labels are invalidated by bumping a
/// generation counter, so nothing is cleared or reallocated between searches.
pub struct Workspace {
    dist: Vec<f32>,
    parent: Vec<EdgeId>,
    generation: Vec<u32>,
    current: u32,
    heap: BinaryHeap<Item>,
    touched: Vec<EdgeId>,
    /// Edges settled by the last search (observability).
    pub settled: usize,
}

impl Workspace {
    pub fn new(num_edges: usize) -> Self {
        Workspace {
            dist: vec![f32::INFINITY; num_edges],
            parent: vec![NONE; num_edges],
            generation: vec![0; num_edges],
            current: 0,
            heap: BinaryHeap::new(),
            touched: Vec::new(),
            settled: 0,
        }
    }

    fn start(&mut self, num_edges: usize) {
        if self.dist.len() != num_edges {
            *self = Workspace::new(num_edges);
        }
        self.current = self.current.wrapping_add(1);
        if self.current == 0 {
            self.generation.fill(0);
            self.current = 1;
        }
        self.heap.clear();
        self.touched.clear();
        self.settled = 0;
    }

    #[inline]
    fn dist(&self, e: EdgeId) -> f32 {
        if self.generation[e as usize] == self.current {
            self.dist[e as usize]
        } else {
            f32::INFINITY
        }
    }

    #[inline]
    fn parent(&self, e: EdgeId) -> EdgeId {
        if self.generation[e as usize] == self.current {
            self.parent[e as usize]
        } else {
            NONE
        }
    }

    #[inline]
    fn set(&mut self, e: EdgeId, d: f32, parent: EdgeId) {
        let i = e as usize;
        if self.generation[i] != self.current {
            self.generation[i] = self.current;
            self.touched.push(e);
        }
        self.dist[i] = d;
        self.parent[i] = parent;
    }

    #[inline]
    fn push(&mut self, edge: EdgeId, dist: f32, key: f32) {
        self.heap.push(Item { key, dist, edge });
    }
}

/// Checks the deadline every 1024 settled edges.
struct Deadline(Option<Instant>);

impl Deadline {
    #[inline]
    fn check(&self, settled: usize) -> Result<(), SearchError> {
        if settled.is_multiple_of(1024) {
            if let Some(d) = self.0 {
                if Instant::now() >= d {
                    return Err(SearchError::DeadlineExceeded);
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
pub(crate) mod testgraph {
    //! A small grid graph for tests.
    use crate::geo::LatLng;
    use crate::graph::{Graph, GraphBuilder, RoadSpec};
    use crate::types::*;

    pub const SPACING_DEG: f64 = 0.001; // about 110 m

    /// `n x n` grid of two-way local roads; returns graph and node ids by (row, col).
    pub fn grid(
        n: usize,
        mut tweak: impl FnMut(usize, usize, usize, usize, &mut RoadSpec),
    ) -> Graph {
        let mut b = GraphBuilder::new();
        let at = |r: usize, c: usize| {
            LatLng::new(
                -6.2 - r as f64 * SPACING_DEG,
                106.8 + c as f64 * SPACING_DEG,
            )
        };
        let mut ids = vec![vec![0u32; n]; n];
        for (r, row) in ids.iter_mut().enumerate() {
            for (c, id) in row.iter_mut().enumerate() {
                *id = b.add_node(at(r, c));
            }
        }
        for r in 0..n {
            for c in 0..n {
                for (r2, c2) in [(r, c + 1), (r + 1, c)] {
                    if r2 >= n || c2 >= n {
                        continue;
                    }
                    let mut s = RoadSpec {
                        from: ids[r][c],
                        to: ids[r2][c2],
                        shape: vec![at(r, c), at(r2, c2)],
                        road_class: RoadClass::Local,
                        zone: ZoneType::MetroCore,
                        access_fwd: ACCESS_ALL,
                        access_bwd: ACCESS_ALL,
                        car_kmh: 36,
                        moto_kmh: 36,
                        width_dm: 60,
                        flags: 0,
                    };
                    tweak(r, c, r2, c2, &mut s);
                    b.add_road(&s);
                }
            }
        }
        b.finish("grid").unwrap()
    }

    pub fn node_at(n: usize, r: usize, c: usize) -> u32 {
        (r * n + c) as u32
    }

    /// Constant 10 m/s (36 km/h) for every mode, honouring access masks.
    pub struct Flat(pub Mode);
    impl super::Weighting for Flat {
        fn mode(&self) -> Mode {
            self.0
        }
        fn edge_time(&self, _e: crate::graph::EdgeId, rec: &crate::graph::EdgeRecord) -> f32 {
            if rec.allows(self.0) {
                rec.length_m / (rec.car_kmh as f32 / 3.6)
            } else {
                f32::INFINITY
            }
        }
        fn max_speed_mps(&self) -> f64 {
            10.0
        }
    }
}
