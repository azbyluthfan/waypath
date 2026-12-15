//! Turns classified OSM ways, nodes, barriers and restrictions into a graph.

use crate::config::BuildConfig;
use crate::osm_keys::OsmKey;
use crate::tags::WayAttrs;
use crate::zones::ZoneIndex;
use anyhow::Result;
use rayon::prelude::*;
use std::collections::HashMap;
use waypath_core::graph::{EdgeId, NodeId, FLAG_NARROW, FLAG_WIDTH_TAGGED};
use waypath_core::types::AccessMask;
use waypath_core::{
    geo::haversine_m, geo::lerp, Graph, GraphBuilder, LatLng, Mode, RoadSpec, ZoneType,
};

pub struct RawWay {
    pub id: i64,
    pub refs: Vec<i64>,
    pub attrs: WayAttrs,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RestrictionKind {
    No,
    Only,
}

/// Turn direction named by the restriction value (`no_left_turn`, ...), used
/// when the to-way continues through the via node in both directions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TurnDir {
    Left,
    Right,
    Straight,
    UTurn,
}

impl TurnDir {
    pub fn from_value(v: &str) -> Option<Self> {
        if v.ends_with("left_turn") {
            Some(TurnDir::Left)
        } else if v.ends_with("right_turn") {
            Some(TurnDir::Right)
        } else if v.ends_with("straight_on") {
            Some(TurnDir::Straight)
        } else if v.ends_with("u_turn") {
            Some(TurnDir::UTurn)
        } else {
            None
        }
    }

    /// `angle` in degrees, clockwise positive (a right turn is positive).
    fn matches(self, angle: f64) -> bool {
        match self {
            TurnDir::Left => (-160.0..=-20.0).contains(&angle),
            TurnDir::Right => (20.0..=160.0).contains(&angle),
            TurnDir::Straight => angle.abs() < 45.0,
            TurnDir::UTurn => angle.abs() > 150.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Restriction {
    pub id: i64,
    pub from_way: i64,
    pub via_node: i64,
    pub to_way: i64,
    pub kind: RestrictionKind,
    pub turn: Option<TurnDir>,
    /// Modes the restriction applies to (car and/or motorbike).
    pub modes: AccessMask,
}

/// OSM node coordinates, sorted by id (compact: 24 bytes per node).
#[derive(Default)]
pub struct NodeStore {
    ids: Vec<i64>,
    coords: Vec<LatLng>,
}

impl NodeStore {
    /// `items` need not be sorted.
    pub fn from_unsorted(mut items: Vec<(i64, LatLng)>) -> Self {
        items.sort_unstable_by_key(|x| x.0);
        items.dedup_by_key(|x| x.0);
        let (ids, coords) = items.into_iter().unzip();
        NodeStore { ids, coords }
    }
    pub fn get(&self, id: i64) -> Option<LatLng> {
        self.ids.binary_search(&id).ok().map(|i| self.coords[i])
    }
    pub fn len(&self) -> usize {
        self.ids.len()
    }
    pub fn is_empty(&self) -> bool {
        self.ids.is_empty()
    }
}

#[derive(Default)]
pub struct RawData {
    pub ways: Vec<RawWay>,
    pub nodes: NodeStore,
    /// Barrier node id -> modes blocked there.
    pub barriers: HashMap<i64, AccessMask>,
    pub restrictions: Vec<Restriction>,
}

#[derive(Debug, Default, Clone, serde::Serialize)]
pub struct BuildStats {
    pub ways: usize,
    pub segments: usize,
    pub nodes: usize,
    pub edges: usize,
    pub turn_bans: usize,
    pub restrictions_applied: usize,
    pub restrictions_skipped: usize,
    pub barrier_nodes: usize,
    pub segments_missing_nodes: usize,
    pub narrow_ways: usize,
    pub ways_without_car: usize,
}

#[derive(Clone, Copy)]
struct SegRef {
    from: i64,
    to: i64,
    fwd: Option<EdgeId>,
    bwd: Option<EdgeId>,
    /// Shape point after `from` and before `to` (for turn angles).
    from_next: LatLng,
    to_prev: LatLng,
    from_pt: LatLng,
    to_pt: LatLng,
}

/// Compass bearing in degrees from `a` to `b` (planar, fine at junction scale).
fn bearing(a: LatLng, b: LatLng) -> f64 {
    let dx = (b.lng - a.lng) * a.lat.to_radians().cos();
    let dy = b.lat - a.lat;
    dx.atan2(dy).to_degrees()
}

fn turn_angle(approach: f64, depart: f64) -> f64 {
    let mut a = depart - approach;
    while a > 180.0 {
        a -= 360.0;
    }
    while a <= -180.0 {
        a += 360.0;
    }
    a
}

pub fn assemble(
    raw: &RawData,
    zones: &ZoneIndex,
    cfg: &BuildConfig,
    version: &str,
) -> Result<(Graph, BuildStats)> {
    assemble_keyed(raw, zones, cfg, version).map(|(g, s, _)| (g, s))
}

/// Like [`assemble`], also returning the OSM key of every geometry, in
/// geometry-id order.
pub fn assemble_keyed(
    raw: &RawData,
    zones: &ZoneIndex,
    cfg: &BuildConfig,
    version: &str,
) -> Result<(Graph, BuildStats, Vec<OsmKey>)> {
    let mut stats = BuildStats {
        ways: raw.ways.len(),
        ..Default::default()
    };
    let mut usage: HashMap<i64, u32> = HashMap::new();
    for w in &raw.ways {
        for &r in &w.refs {
            *usage.entry(r).or_insert(0) += 1;
        }
    }

    let is_split = |w: &RawWay, i: usize| {
        i == 0
            || i == w.refs.len() - 1
            || usage.get(&w.refs[i]).copied().unwrap_or(0) > 1
            || raw.barriers.contains_key(&w.refs[i])
    };
    let midpoint = |shape: &[LatLng]| {
        if shape.len() == 2 {
            lerp(shape[0], shape[1], 0.5)
        } else {
            shape[shape.len() / 2]
        }
    };
    // Zone of every segment, in the order the loop below makes them. Done in
    // parallel first because point-in-polygon is the slow part of assembly.
    let way_zones: Vec<Vec<ZoneType>> = raw
        .ways
        .par_iter()
        .map(|w| {
            let mut out = Vec::new();
            let mut shape: Vec<LatLng> = Vec::new();
            for i in 0..w.refs.len() {
                let p = raw.nodes.get(w.refs[i]);
                shape.extend(p);
                if i == 0 || !is_split(w, i) {
                    continue;
                }
                out.push(if shape.len() >= 2 {
                    zones.zone_at(midpoint(&shape))
                } else {
                    ZoneType::Rural
                });
                shape.clear();
                shape.extend(p);
            }
            out
        })
        .collect();

    let mut b = GraphBuilder::new();
    let mut node_ids: HashMap<i64, NodeId> = HashMap::new();
    let mut way_segs: HashMap<i64, Vec<SegRef>> = HashMap::new();
    let mut keys: Vec<OsmKey> = Vec::new();
    let mut cum: Vec<f64> = Vec::new();

    for (w, seg_zones) in raw.ways.iter().zip(&way_zones) {
        let mut seg_zones = seg_zones.iter().copied();
        let a = &w.attrs;
        if a.narrow {
            stats.narrow_ways += 1;
        }
        if (a.fwd | a.bwd) & Mode::Car.bit() == 0 {
            stats.ways_without_car += 1;
        }
        let is_split = |i: usize| is_split(w, i);
        // Distance along the way at each node (missing nodes add nothing).
        cum.clear();
        let mut prev: Option<LatLng> = None;
        let mut acc = 0.0;
        for &r in &w.refs {
            let p = raw.nodes.get(r);
            if let (Some(a), Some(b)) = (prev, p) {
                acc += haversine_m(a, b);
            }
            prev = p.or(prev);
            cum.push(acc);
        }
        let way_len = acc.max(1e-9);
        let mut start = 0usize;
        let mut shape: Vec<LatLng> = Vec::new();
        let mut broken = false;
        for i in 0..w.refs.len() {
            match raw.nodes.get(w.refs[i]) {
                Some(p) => shape.push(p),
                None => broken = true,
            }
            if i == 0 || !is_split(i) {
                continue;
            }
            let zone = seg_zones.next().unwrap_or(ZoneType::Rural);
            if broken || shape.len() < 2 {
                stats.segments_missing_nodes += usize::from(broken);
            } else {
                let (from_osm, to_osm) = (w.refs[start], w.refs[i]);
                if !(from_osm == to_osm && shape.len() < 3) {
                    let mut id = |osm: i64, p: LatLng, b: &mut GraphBuilder| {
                        *node_ids.entry(osm).or_insert_with(|| b.add_node(p))
                    };
                    let from = id(from_osm, shape[0], &mut b);
                    let to = id(to_osm, *shape.last().unwrap(), &mut b);
                    let (from_pt, to_pt) = (shape[0], *shape.last().unwrap());
                    let (from_next, to_prev) = (shape[1], shape[shape.len() - 2]);
                    let spec = road_spec(a, cfg, zone, from, to, std::mem::take(&mut shape));
                    let (fwd, bwd) = b.add_road(&spec);
                    if fwd.is_some() || bwd.is_some() {
                        keys.push(OsmKey {
                            way_id: w.id,
                            from_node: from_osm,
                            to_node: to_osm,
                            way_from: (cum[start] / way_len) as f32,
                            way_to: (cum[i] / way_len) as f32,
                            way_length_m: acc as f32,
                        });
                    }
                    stats.segments += 1;
                    way_segs.entry(w.id).or_default().push(SegRef {
                        from: from_osm,
                        to: to_osm,
                        fwd,
                        bwd,
                        from_next,
                        to_prev,
                        from_pt,
                        to_pt,
                    });
                }
            }
            // Start the next segment at this split node.
            start = i;
            broken = raw.nodes.get(w.refs[i]).is_none();
            shape.clear();
            if let Some(p) = raw.nodes.get(w.refs[i]) {
                shape.push(p);
            }
        }
    }

    // Adjacency over provisional edges for barriers and only_* restrictions.
    let mut out_of: HashMap<NodeId, Vec<EdgeId>> = HashMap::new();
    let mut in_of: HashMap<NodeId, Vec<EdgeId>> = HashMap::new();
    for (e, r) in b.provisional_edges().iter().enumerate() {
        out_of.entry(r.tail).or_default().push(e as EdgeId);
        in_of.entry(r.head).or_default().push(e as EdgeId);
    }

    let mut bans: Vec<(EdgeId, EdgeId, AccessMask)> = Vec::new();
    for (&osm, &blocked) in &raw.barriers {
        let Some(&n) = node_ids.get(&osm) else {
            continue;
        };
        if blocked == 0 {
            continue;
        }
        stats.barrier_nodes += 1;
        for &i in in_of.get(&n).map(Vec::as_slice).unwrap_or(&[]) {
            for &o in out_of.get(&n).map(Vec::as_slice).unwrap_or(&[]) {
                bans.push((i, o, blocked));
            }
        }
    }

    for r in &raw.restrictions {
        let via = node_ids.get(&r.via_node).copied();
        // (edge, bearing approaching / leaving the via node)
        let from: Vec<(EdgeId, f64)> = way_segs
            .get(&r.from_way)
            .into_iter()
            .flatten()
            .filter_map(|s| {
                if s.to == r.via_node {
                    s.fwd.map(|e| (e, bearing(s.to_prev, s.to_pt)))
                } else if s.from == r.via_node {
                    s.bwd.map(|e| (e, bearing(s.from_next, s.from_pt)))
                } else {
                    None
                }
            })
            .collect();
        let to_all: Vec<(EdgeId, f64)> = way_segs
            .get(&r.to_way)
            .into_iter()
            .flatten()
            .filter_map(|s| {
                if s.from == r.via_node {
                    s.fwd.map(|e| (e, bearing(s.from_pt, s.from_next)))
                } else if s.to == r.via_node {
                    s.bwd.map(|e| (e, bearing(s.to_pt, s.to_prev)))
                } else {
                    None
                }
            })
            .collect();
        let (Some(via), false, false) = (via, from.is_empty(), to_all.is_empty()) else {
            stats.restrictions_skipped += 1;
            continue;
        };
        stats.restrictions_applied += 1;
        for &(f, approach) in &from {
            // When the to-way continues through the via node, keep only the
            // direction matching the named turn (if any matches).
            let mut to: Vec<EdgeId> = to_all
                .iter()
                .filter(|(_, dep)| r.turn.is_none_or(|t| t.matches(turn_angle(approach, *dep))))
                .map(|(e, _)| *e)
                .collect();
            if to.is_empty() {
                to = to_all.iter().map(|(e, _)| *e).collect();
            }
            match r.kind {
                RestrictionKind::No => bans.extend(to.iter().map(|&t| (f, t, r.modes))),
                RestrictionKind::Only => {
                    for &o in out_of.get(&via).map(Vec::as_slice).unwrap_or(&[]) {
                        if !to.contains(&o) {
                            bans.push((f, o, r.modes));
                        }
                    }
                }
            }
        }
    }
    for (f, t, m) in bans {
        b.add_turn_ban(f, t, m);
    }

    let g = b.finish(version)?;
    stats.nodes = g.num_nodes();
    stats.edges = g.num_edges();
    stats.turn_bans = g.num_turn_bans();
    anyhow::ensure!(
        keys.len() == g.num_geoms(),
        "osm keys out of step with geometries"
    );
    Ok((g, stats, keys))
}

fn road_spec(
    a: &WayAttrs,
    cfg: &BuildConfig,
    zone: waypath_core::ZoneType,
    from: NodeId,
    to: NodeId,
    shape: Vec<LatLng>,
) -> RoadSpec {
    let sp = &cfg.speeds;
    let from_limit = |default: u8, cap: f32| -> f32 {
        match a.maxspeed_kmh {
            Some(m) => (m * sp.maxspeed_factor).min(cap),
            None => default as f32,
        }
    };
    let mut car = from_limit(sp.car.get(a.class, zone), 120.0);
    if a.narrow {
        car *= cfg.width.narrow_car_speed_factor;
    }
    let moto = from_limit(sp.motorbike.get(a.class, zone), 90.0) * sp.motorbike_calibration;
    let mut flags = 0;
    if a.narrow {
        flags |= FLAG_NARROW;
    }
    if a.width_tagged {
        flags |= FLAG_WIDTH_TAGGED;
    }
    RoadSpec {
        from,
        to,
        shape,
        road_class: a.class,
        zone,
        access_fwd: a.fwd,
        access_bwd: a.bwd,
        car_kmh: car.round().clamp(5.0, 130.0) as u8,
        moto_kmh: moto.round().clamp(5.0, 130.0) as u8,
        width_dm: (a.width_m * 10.0).round().clamp(0.0, u16::MAX as f32) as u16,
        flags,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tags::{classify, Tags};
    use waypath_core::types::ACCESS_ALL;

    fn way(id: i64, refs: &[i64], tags: &[(&'static str, &'static str)]) -> RawWay {
        RawWay {
            id,
            refs: refs.to_vec(),
            attrs: classify(id, &Tags(tags.to_vec()), &BuildConfig::default()).unwrap(),
        }
    }

    /// Plus-shaped junction at node 5:
    ///        2
    ///        |
    ///   1 -- 5 -- 3
    ///        |
    ///        4
    fn plus() -> RawData {
        let c = LatLng::new(-6.2, 106.8);
        let d = 0.001;
        let nodes = NodeStore::from_unsorted(vec![
            (5, c),
            (1, LatLng::new(c.lat, c.lng - d)),
            (3, LatLng::new(c.lat, c.lng + d)),
            (2, LatLng::new(c.lat + d, c.lng)),
            (4, LatLng::new(c.lat - d, c.lng)),
        ]);
        RawData {
            ways: vec![
                way(10, &[1, 5, 3], &[("highway", "primary")]),
                way(20, &[2, 5, 4], &[("highway", "residential")]),
            ],
            nodes,
            ..Default::default()
        }
    }

    fn edge_between(g: &Graph, a: LatLng, b: LatLng) -> EdgeId {
        let near =
            |x: LatLng, y: LatLng| (x.lat - y.lat).abs() < 1e-7 && (x.lng - y.lng).abs() < 1e-7;
        (0..g.num_edges() as u32)
            .find(|&e| near(g.node(g.edge(e).tail), a) && near(g.node(g.edge(e).head), b))
            .unwrap()
    }

    #[test]
    fn osm_keys_follow_geometries() {
        let (g, _, keys) =
            assemble_keyed(&plus(), &ZoneIndex::empty(), &BuildConfig::default(), "t").unwrap();
        assert_eq!(keys.len(), g.num_geoms());
        for (gid, k) in keys.iter().enumerate() {
            // Forward direction runs from_node -> to_node, in way order.
            let pts = g.geom_points(gid as u32);
            let first = pts[0].to_latlng();
            let centre = LatLng::new(-6.2, 106.8);
            let at_centre =
                (first.lat - centre.lat).abs() < 1e-7 && (first.lng - centre.lng).abs() < 1e-7;
            assert_eq!(at_centre, k.from_node == 5, "{k:?}");
            assert!(k.way_to > k.way_from);
            assert!(((k.way_to - k.way_from) - 0.5).abs() < 1e-3, "{k:?}");
        }
        let w10: Vec<_> = keys.iter().filter(|k| k.way_id == 10).collect();
        assert_eq!(w10.len(), 2);
        assert_eq!(
            (w10[0].from_node, w10[0].to_node, w10[0].way_from),
            (1, 5, 0.0)
        );
        assert_eq!(
            (w10[1].from_node, w10[1].to_node, w10[1].way_to),
            (5, 3, 1.0)
        );

        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("k.parquet");
        crate::osm_keys::write(&keys, "t", &p).unwrap();
        assert_eq!(crate::osm_keys::read(&p, "t", keys.len()).unwrap(), keys);
        assert!(crate::osm_keys::read(&p, "other", keys.len()).is_err());
    }

    #[test]
    fn splits_ways_at_intersections() {
        let raw = plus();
        let (g, st) = assemble(&raw, &ZoneIndex::empty(), &BuildConfig::default(), "t").unwrap();
        assert_eq!(st.segments, 4);
        assert_eq!(g.num_nodes(), 5);
        assert_eq!(g.num_edges(), 8);
        assert!(g.edges().iter().all(|e| e.access == ACCESS_ALL));
    }

    #[test]
    fn no_left_turn_for_cars_only() {
        let mut raw = plus();
        // From 1 (west) via 5, no left turn onto 20 towards 2 (north) for cars.
        raw.restrictions.push(Restriction {
            id: 1,
            from_way: 10,
            via_node: 5,
            to_way: 20,
            kind: RestrictionKind::No,
            turn: Some(TurnDir::Left),
            modes: Mode::Car.bit(),
        });
        let (g, st) = assemble(&raw, &ZoneIndex::empty(), &BuildConfig::default(), "t").unwrap();
        assert_eq!(st.restrictions_applied, 1);
        let n = |id| raw.nodes.get(id).unwrap();
        let from = edge_between(&g, n(1), n(5));
        let north = edge_between(&g, n(5), n(2));
        let south = edge_between(&g, n(5), n(4));
        let east = edge_between(&g, n(5), n(3));
        // Heading east, a left turn goes north; the south arm stays open.
        assert!(!g.turn_allowed(from, north, Mode::Car));
        assert!(g.turn_allowed(from, south, Mode::Car));
        assert!(g.turn_allowed(from, east, Mode::Car));
        assert!(g.turn_allowed(from, north, Mode::Motorbike));
    }

    #[test]
    fn only_straight_and_bollard() {
        let mut raw = plus();
        raw.ways[1].refs = vec![2, 5]; // north arm ends at 5
        raw.ways
            .push(way(30, &[5, 4], &[("highway", "residential")]));
        raw.restrictions.push(Restriction {
            id: 2,
            from_way: 10,
            via_node: 5,
            to_way: 10,
            kind: RestrictionKind::Only,
            turn: Some(TurnDir::Straight),
            modes: Mode::Car.bit() | Mode::Motorbike.bit(),
        });
        let n = |id| raw.nodes.get(id).unwrap();
        let (g, _) = assemble(&raw, &ZoneIndex::empty(), &BuildConfig::default(), "t").unwrap();
        let from = edge_between(&g, n(1), n(5));
        assert!(g.turn_allowed(from, edge_between(&g, n(5), n(3)), Mode::Car));
        assert!(!g.turn_allowed(from, edge_between(&g, n(5), n(2)), Mode::Car));
        assert!(!g.turn_allowed(from, edge_between(&g, n(5), n(4)), Mode::Motorbike));

        let mut raw = plus();
        raw.barriers.insert(5, Mode::Car.bit());
        let (g, st) = assemble(&raw, &ZoneIndex::empty(), &BuildConfig::default(), "t").unwrap();
        assert_eq!(st.barrier_nodes, 1);
        let from = edge_between(&g, n(1), n(5));
        let east = edge_between(&g, n(5), n(3));
        assert!(!g.turn_allowed(from, east, Mode::Car));
        assert!(g.turn_allowed(from, east, Mode::Motorbike));
    }

    #[test]
    fn speeds_width_and_zone() {
        let mut raw = plus();
        raw.ways[1] = way(
            20,
            &[2, 5, 4],
            &[("highway", "residential"), ("width", "3")],
        );
        raw.ways[0] = way(
            10,
            &[1, 5, 3],
            &[("highway", "primary"), ("maxspeed", "60")],
        );
        let zones = ZoneIndex::new(vec![(
            waypath_core::ZoneType::MetroCore,
            crate::zones::tests::square(106.0, -7.0, 2.0),
        )]);
        let (g, _) = assemble(&raw, &zones, &BuildConfig::default(), "t").unwrap();
        let n = |id| raw.nodes.get(id).unwrap();
        let p = g.edge(edge_between(&g, n(1), n(5)));
        assert_eq!(p.car_kmh, 54); // 60 * 0.9
        assert_eq!(p.zone(), waypath_core::ZoneType::MetroCore);
        let r = g.edge(edge_between(&g, n(2), n(5)));
        assert_eq!(r.width_dm, 30);
        assert!(r.flags & FLAG_NARROW != 0);
        assert_eq!(r.car_kmh, 9); // 15 km/h metro_core local x 0.6
        assert_eq!(r.moto_kmh, 17); // 20 km/h metro_core local x 0.83 calibration
        assert_eq!(p.moto_kmh, 45); // maxspeed 60 x 0.9 x 0.83
    }

    #[test]
    fn missing_nodes_drop_segments_only() {
        let mut raw = plus();
        raw.ways
            .push(way(40, &[3, 99, 1], &[("highway", "residential")]));
        let (_, st) = assemble(&raw, &ZoneIndex::empty(), &BuildConfig::default(), "t").unwrap();
        assert_eq!(st.segments, 4);
        assert_eq!(st.segments_missing_nodes, 1);
    }
}
