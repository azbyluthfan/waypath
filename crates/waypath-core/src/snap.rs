//! Snapping: find the nearest road usable by a mode, via a packed R-tree
//! over road geometries in a local metric projection.
//!
//! The index holds one bounding box per geometry (5.7 M for Java), not one
//! entry per segment (25 M): boxes order the search, and the exact distance
//! to a geometry is computed from its points in the memory-mapped graph.
//! Boxes are f32 metres rounded outward and packed 16 per node in Hilbert
//! order, in flat arrays (the layout of "flatbush"): about 120 MB for Java,
//! against 1.8 GB for an `rstar` tree of segments.

use crate::geo::{haversine_m, project_on_segment, LatLng, LocalProjection};
use crate::graph::{EdgeId, GeomId, Graph, NONE};
use crate::types::Mode;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

/// Children per node.
const NODE: usize = 16;
/// Boxes are widened by this much (metres) so f32 rounding never makes one
/// smaller than its geometry: f32 steps are 0.0625 m at 1,000 km.
const PAD_M: f64 = 0.5;

/// A point snapped onto a road geometry.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Snap {
    pub geom: GeomId,
    /// Fraction of the geometry length, in digitisation order.
    pub geom_pos: f64,
    /// The snapped point on the road.
    pub point: LatLng,
    /// Distance from the query point to the road, in metres.
    pub dist_m: f64,
}

impl Snap {
    /// Directed edges at this snap usable by `mode`, with the position along each
    /// edge (fraction in the edge's direction of travel).
    pub fn edges(&self, graph: &Graph, mode: Mode) -> Vec<(EdgeId, f64)> {
        graph
            .geom_edges(self.geom)
            .into_iter()
            .filter(|&e| e != NONE && graph.edge(e).allows(mode))
            .map(|e| {
                let pos = if graph.edge(e).geom_reversed() {
                    1.0 - self.geom_pos
                } else {
                    self.geom_pos
                };
                (e, pos)
            })
            .collect()
    }
}

/// Spatial index over all road geometries.
pub struct SnapIndex {
    proj: LocalProjection,
    /// `[min x, min y, max x, max y]` of every node: the leaves (one per
    /// geometry, in Hilbert order), then each level above.
    boxes: Vec<[f32; 4]>,
    /// Geometry of each leaf.
    ids: Vec<GeomId>,
    /// Start of each level in `boxes`, and its end as the last entry.
    levels: Vec<usize>,
    /// Per edge: modes for which it is in the largest strongly connected component.
    main: Vec<u8>,
}

/// A geometry at its exact distance from the query point.
struct Hit {
    geom: GeomId,
    /// Closest segment and the position on it.
    seg: usize,
    t: f64,
    d2: f64,
}

enum Item {
    Node { level: usize, pos: usize },
    Geom(GeomId),
    Hit(Hit),
}

struct Queued(f64, Item);
impl PartialEq for Queued {
    fn eq(&self, o: &Self) -> bool {
        self.0 == o.0
    }
}
impl Eq for Queued {}
impl PartialOrd for Queued {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Queued {
    /// Nearest first in a max-heap.
    fn cmp(&self, o: &Self) -> Ordering {
        o.0.total_cmp(&self.0)
    }
}

/// Geometries nearest first, each once, at their exact distance.
struct Nearest<'a> {
    idx: &'a SnapIndex,
    graph: &'a Graph,
    q: [f64; 2],
    heap: BinaryHeap<Queued>,
}

impl Iterator for Nearest<'_> {
    type Item = Hit;
    fn next(&mut self) -> Option<Hit> {
        while let Some(Queued(_, item)) = self.heap.pop() {
            match item {
                Item::Hit(h) => return Some(h),
                Item::Geom(g) => {
                    let h = self.idx.exact(self.graph, self.q, g);
                    self.heap.push(Queued(h.d2, Item::Hit(h)));
                }
                Item::Node { level, pos } => {
                    let start = self.idx.levels[level];
                    if level == 0 {
                        let g = self.idx.ids[pos - start];
                        let d = box_dist2(&self.idx.boxes[pos], self.q);
                        self.heap.push(Queued(d, Item::Geom(g)));
                        continue;
                    }
                    let below = self.idx.levels[level - 1];
                    let first = below + (pos - start) * NODE;
                    let last = (first + NODE).min(self.idx.levels[level]);
                    for c in first..last {
                        let d = box_dist2(&self.idx.boxes[c], self.q);
                        self.heap.push(Queued(
                            d,
                            Item::Node {
                                level: level - 1,
                                pos: c,
                            },
                        ));
                    }
                }
            }
        }
        None
    }
}

fn box_dist2(b: &[f32; 4], q: [f64; 2]) -> f64 {
    let dx = (b[0] as f64 - q[0]).max(q[0] - b[2] as f64).max(0.0);
    let dy = (b[1] as f64 - q[1]).max(q[1] - b[3] as f64).max(0.0);
    dx * dx + dy * dy
}

/// Position of (x, y) on a Hilbert curve over a 2^16 grid.
fn hilbert(mut x: u32, mut y: u32) -> u64 {
    let n: u32 = 1 << 16;
    let mut d: u64 = 0;
    let mut s = n / 2;
    while s > 0 {
        let rx = (x & s > 0) as u32;
        let ry = (y & s > 0) as u32;
        d += s as u64 * s as u64 * ((3 * rx) ^ ry) as u64;
        if ry == 0 {
            if rx == 1 {
                x = n - 1 - x;
                y = n - 1 - y;
            }
            std::mem::swap(&mut x, &mut y);
        }
        s /= 2;
    }
    d
}

impl SnapIndex {
    pub fn new(graph: &Graph) -> Self {
        let b = graph.bbox();
        let proj = LocalProjection::new(LatLng::new(
            (b.min.lat + b.max.lat) / 2.0,
            (b.min.lng + b.max.lng) / 2.0,
        ));
        let n = graph.num_geoms();
        let mut leaf: Vec<[f32; 4]> = Vec::with_capacity(n);
        let mut ext = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
        for g in 0..n as GeomId {
            let mut bb = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
            for c in graph.geom_points(g) {
                let p = proj.project(c.to_latlng());
                bb = [
                    bb[0].min(p[0]),
                    bb[1].min(p[1]),
                    bb[2].max(p[0]),
                    bb[3].max(p[1]),
                ];
            }
            ext = [
                ext[0].min(bb[0]),
                ext[1].min(bb[1]),
                ext[2].max(bb[2]),
                ext[3].max(bb[3]),
            ];
            leaf.push([
                (bb[0] - PAD_M) as f32,
                (bb[1] - PAD_M) as f32,
                (bb[2] + PAD_M) as f32,
                (bb[3] + PAD_M) as f32,
            ]);
        }
        // Hilbert order of box centres, so nearby geometries share nodes.
        let (w, h) = ((ext[2] - ext[0]).max(1.0), (ext[3] - ext[1]).max(1.0));
        let mut order: Vec<(u64, GeomId)> = leaf
            .iter()
            .enumerate()
            .map(|(g, b)| {
                let cx = ((b[0] as f64 + b[2] as f64) / 2.0 - ext[0]) / w;
                let cy = ((b[1] as f64 + b[3] as f64) / 2.0 - ext[1]) / h;
                let k = hilbert(
                    (cx.clamp(0.0, 1.0) * 65535.0) as u32,
                    (cy.clamp(0.0, 1.0) * 65535.0) as u32,
                );
                (k, g as GeomId)
            })
            .collect();
        order.sort_unstable();
        let ids: Vec<GeomId> = order.iter().map(|&(_, g)| g).collect();
        drop(order);
        let mut boxes: Vec<[f32; 4]> = Vec::with_capacity(n + n / (NODE - 1) + 2);
        boxes.extend(ids.iter().map(|&g| leaf[g as usize]));
        drop(leaf);
        // Levels up to a single root.
        let mut levels = vec![0, boxes.len()];
        while levels[levels.len() - 1] - levels[levels.len() - 2] > 1 {
            let (a, b) = (levels[levels.len() - 2], levels[levels.len() - 1]);
            for c in (a..b).step_by(NODE) {
                let mut u = [f32::MAX, f32::MAX, f32::MIN, f32::MIN];
                for x in &boxes[c..(c + NODE).min(b)] {
                    u = [
                        u[0].min(x[0]),
                        u[1].min(x[1]),
                        u[2].max(x[2]),
                        u[3].max(x[3]),
                    ];
                }
                boxes.push(u);
            }
            levels.push(boxes.len());
        }
        boxes.shrink_to_fit();
        SnapIndex {
            proj,
            boxes,
            ids,
            levels,
            main: crate::components::main_component_mask(graph),
        }
    }

    /// Heap memory held by the index, in bytes.
    pub fn bytes(&self) -> usize {
        self.boxes.len() * 16 + self.ids.len() * 4 + self.main.len()
    }

    fn nearest<'a>(&'a self, graph: &'a Graph, q: [f64; 2]) -> Nearest<'a> {
        let mut heap = BinaryHeap::new();
        if self.ids.is_empty() {
            return Nearest {
                idx: self,
                graph,
                q,
                heap,
            };
        }
        let top = self.levels.len() - 2;
        let root = self.levels[top];
        heap.push(Queued(
            box_dist2(&self.boxes[root], q),
            Item::Node {
                level: top,
                pos: root,
            },
        ));
        Nearest {
            idx: self,
            graph,
            q,
            heap,
        }
    }

    /// Closest point of geometry `g` to `q`.
    fn exact(&self, graph: &Graph, q: [f64; 2], g: GeomId) -> Hit {
        let pts = graph.geom_points(g);
        let mut best = Hit {
            geom: g,
            seg: 0,
            t: 0.0,
            d2: f64::MAX,
        };
        let mut a = self.proj.project(pts[0].to_latlng());
        if pts.len() == 1 {
            best.d2 = (a[0] - q[0]).powi(2) + (a[1] - q[1]).powi(2);
        }
        for (i, c) in pts.iter().enumerate().skip(1) {
            let b = self.proj.project(c.to_latlng());
            let (t, d2) = project_on_segment(q, a, b);
            if d2 < best.d2 {
                best = Hit {
                    geom: g,
                    seg: i - 1,
                    t,
                    d2,
                };
            }
            a = b;
        }
        best
    }

    /// Nearest road within `radius_m` that has at least one direction open to
    /// `mode`, preferring the mode's main network: a road in a disconnected
    /// fragment is used only when no main-network road is within the radius.
    pub fn snap(&self, graph: &Graph, p: LatLng, mode: Mode, radius_m: f64) -> Option<Snap> {
        let q = self.proj.project(p);
        let r2 = radius_m * radius_m;
        let mut fallback: Option<Hit> = None;
        for hit in self.nearest(graph, q) {
            if hit.d2 > r2 {
                break;
            }
            let mut usable = false;
            let mut main = false;
            for e in graph
                .geom_edges(hit.geom)
                .into_iter()
                .filter(|&e| e != NONE)
            {
                usable |= graph.edge(e).allows(mode);
                main |= self.main[e as usize] & mode.bit() != 0;
            }
            if main {
                return Some(self.snap_to(graph, p, &hit));
            }
            if usable && fallback.is_none() {
                fallback = Some(hit);
            }
        }
        fallback.map(|h| self.snap_to(graph, p, &h))
    }

    /// Every road geometry within `radius_m` of `p` that has a direction open
    /// to `mode`, each at its closest point, nearest first. Unlike
    /// [`Self::snap`] this does not prefer the main network.
    pub fn candidates(&self, graph: &Graph, p: LatLng, mode: Mode, radius_m: f64) -> Vec<Snap> {
        let q = self.proj.project(p);
        let r2 = radius_m * radius_m;
        let mut out = Vec::new();
        for hit in self.nearest(graph, q) {
            if hit.d2 > r2 {
                break;
            }
            let usable = graph
                .geom_edges(hit.geom)
                .into_iter()
                .any(|e| e != NONE && graph.edge(e).allows(mode));
            if usable {
                out.push(self.snap_to(graph, p, &hit));
            }
        }
        out
    }

    fn snap_to(&self, graph: &Graph, p: LatLng, hit: &Hit) -> Snap {
        let (g, i, t) = (hit.geom, hit.seg, hit.t);
        {
            let pts: Vec<LatLng> = graph.geom_points(g).iter().map(|c| c.to_latlng()).collect();
            if pts.len() < 2 {
                return Snap {
                    geom: g,
                    geom_pos: 0.0,
                    point: pts[0],
                    dist_m: haversine_m(p, pts[0]),
                };
            }
            let point = crate::geo::lerp(pts[i], pts[i + 1], t);
            let lens: Vec<f64> = pts.windows(2).map(|w| haversine_m(w[0], w[1])).collect();
            let total: f64 = lens.iter().sum();
            let before: f64 = lens[..i].iter().sum();
            let geom_pos = if total > 0.0 {
                ((before + t * lens[i]) / total).clamp(0.0, 1.0)
            } else {
                0.0
            };
            Snap {
                geom: g,
                geom_pos,
                point,
                dist_m: haversine_m(p, point),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::{GraphBuilder, RoadSpec};
    use crate::types::{RoadClass, ZoneType, ACCESS_ALL};

    /// xorshift
    fn rng(s: &mut u64) -> f64 {
        *s ^= *s << 13;
        *s ^= *s >> 7;
        *s ^= *s << 17;
        (*s >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Random roads of 2-12 points around Jakarta, some long, some
    /// car-closed.
    fn random_graph(seed: u64, roads: usize) -> Graph {
        let mut s = seed;
        let mut b = GraphBuilder::new();
        for k in 0..roads {
            let lat = -6.3 + rng(&mut s) * 0.2;
            let lng = 106.7 + rng(&mut s) * 0.2;
            let step = if k % 50 == 0 { 0.01 } else { 0.0005 };
            let n = 2 + (rng(&mut s) * 10.0) as usize;
            let shape: Vec<LatLng> = (0..n)
                .map(|i| {
                    LatLng::new(
                        lat + i as f64 * step * (rng(&mut s) - 0.3),
                        lng + i as f64 * step * (rng(&mut s) - 0.3),
                    )
                })
                .collect();
            let from = b.add_node(shape[0]);
            let to = b.add_node(shape[n - 1]);
            let car = if k % 7 == 0 {
                Mode::Walk.bit()
            } else {
                ACCESS_ALL
            };
            b.add_road(&RoadSpec {
                from,
                to,
                shape,
                road_class: RoadClass::Local,
                zone: ZoneType::Rural,
                access_fwd: car,
                access_bwd: car,
                car_kmh: 30,
                moto_kmh: 30,
                width_dm: 50,
                flags: 0,
            });
        }
        b.finish("t").unwrap()
    }

    /// Every geometry, distance to `q` by checking every segment.
    fn brute(idx: &SnapIndex, g: &Graph, q: [f64; 2]) -> Vec<(GeomId, f64)> {
        let mut v: Vec<(GeomId, f64)> = (0..g.num_geoms() as GeomId)
            .map(|id| (id, idx.exact(g, q, id).d2))
            .collect();
        v.sort_by(|a, b| a.1.total_cmp(&b.1));
        v
    }

    #[test]
    fn nearest_order_matches_a_full_scan() {
        let g = random_graph(7, 3000);
        let idx = SnapIndex::new(&g);
        let mut s = 99u64;
        for _ in 0..200 {
            let p = LatLng::new(-6.32 + rng(&mut s) * 0.24, 106.68 + rng(&mut s) * 0.24);
            let q = idx.proj.project(p);
            let want = brute(&idx, &g, q);
            let got: Vec<(GeomId, f64)> = idx
                .nearest(&g, q)
                .take(25)
                .map(|h| (h.geom, h.d2))
                .collect();
            assert_eq!(got.len(), 25);
            for (k, (a, b)) in got.iter().zip(&want).enumerate() {
                // Same distances in order; ids may differ only on exact ties.
                assert!((a.1 - b.1).abs() < 1e-6, "rank {k}: {a:?} vs {b:?}");
            }
        }
    }

    #[test]
    fn snap_and_candidates_follow_access_and_radius() {
        let g = random_graph(11, 2000);
        let idx = SnapIndex::new(&g);
        let mut s = 5u64;
        for _ in 0..200 {
            let p = LatLng::new(-6.3 + rng(&mut s) * 0.2, 106.7 + rng(&mut s) * 0.2);
            let q = idx.proj.project(p);
            let near: Vec<(GeomId, f64)> = brute(&idx, &g, q)
                .into_iter()
                .filter(|&(id, d2)| {
                    d2 <= 300.0 * 300.0
                        && g.geom_edges(id)
                            .into_iter()
                            .any(|e| e != NONE && g.edge(e).allows(Mode::Car))
                })
                .collect();
            let c = idx.candidates(&g, p, Mode::Car, 300.0);
            assert_eq!(c.len(), near.len());
            for (s, (_, d2)) in c.iter().zip(&near) {
                assert!(
                    (s.dist_m - d2.sqrt()).abs() < 0.5,
                    "{} vs {}",
                    s.dist_m,
                    d2.sqrt()
                );
            }
            match idx.snap(&g, p, Mode::Car, 300.0) {
                Some(sn) => assert!(near.iter().any(|&(id, _)| id == sn.geom)),
                None => assert!(near.is_empty()),
            }
        }
    }

    #[test]
    fn hilbert_visits_every_cell_once() {
        // On the full 2^16 grid only a corner fits a test; check a 4x4 corner
        // maps to distinct keys below 16.
        let mut keys: Vec<u64> = (0..4)
            .flat_map(|x| (0..4).map(move |y| hilbert(x, y)))
            .collect();
        keys.sort_unstable();
        keys.dedup();
        assert_eq!(keys.len(), 16);
        assert!(keys.iter().all(|&k| k < 16));
    }
}
