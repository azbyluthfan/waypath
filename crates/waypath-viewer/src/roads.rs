//! Roads layer: the graph's road segments in a bounding box, as GeoJSON with
//! per-mode access, so the map can show motorbike-only gangs, one-way streets
//! and toll roads the way the router sees them.

use rstar::primitives::{GeomWithData, Rectangle};
use rstar::{RTree, AABB};
use serde_json::{json, Value};
use std::sync::Arc;
use waypath_core::graph::{EdgeRecord, FLAG_NARROW, FLAG_WIDTH_TAGGED, NONE};
use waypath_core::{Graph, Mode, RoadClass, ZoneType};

type Entry = GeomWithData<Rectangle<[f64; 2]>, u32>;

pub struct RoadIndex {
    graph: Arc<Graph>,
    tree: RTree<Entry>,
}

/// Which directions along the geometry a mode may use.
fn dirs(f: Option<&EdgeRecord>, b: Option<&EdgeRecord>, m: Mode) -> &'static str {
    match (
        f.is_some_and(|r| r.allows(m)),
        b.is_some_and(|r| r.allows(m)),
    ) {
        (true, true) => "both",
        (true, false) => "fwd",
        (false, true) => "bwd",
        (false, false) => "none",
    }
}

impl RoadIndex {
    pub fn new(graph: Arc<Graph>) -> Self {
        let entries = (0..graph.num_geoms() as u32)
            .filter_map(|g| {
                let pts = graph.geom_points(g);
                let first = pts.first()?.to_latlng();
                let (mut lo, mut hi) = ([first.lng, first.lat], [first.lng, first.lat]);
                for c in pts {
                    let p = c.to_latlng();
                    lo = [lo[0].min(p.lng), lo[1].min(p.lat)];
                    hi = [hi[0].max(p.lng), hi[1].max(p.lat)];
                }
                Some(Entry::new(Rectangle::from_corners(lo, hi), g))
            })
            .collect();
        RoadIndex {
            graph,
            tree: RTree::bulk_load(entries),
        }
    }

    /// Roads intersecting `bbox` = [min_lng, min_lat, max_lng, max_lat], at
    /// most `limit` of them. Returns the GeoJSON and whether it was cut.
    ///
    /// Feature properties: `class`, `zone`, `car` / `motorbike` / `cycle` /
    /// `walk` (`both`, `fwd`, `bwd` or `none`, relative to the line's
    /// direction), `narrow`, `width_m` (null when unknown), `width_tagged`,
    /// `car_kmh`, `moto_kmh`, `length_m`.
    pub fn query(&self, bbox: [f64; 4], limit: usize) -> (Value, bool) {
        let env = AABB::from_corners([bbox[0], bbox[1]], [bbox[2], bbox[3]]);
        let g = &self.graph;
        let mut features = Vec::new();
        let mut truncated = false;
        for e in self.tree.locate_in_envelope_intersecting(env) {
            if features.len() >= limit {
                truncated = true;
                break;
            }
            let [fe, be] = g.geom_edges(e.data);
            let f = (fe != NONE).then(|| g.edge(fe));
            let b = (be != NONE).then(|| g.edge(be));
            let Some(r) = f.or(b) else { continue };
            let coords: Vec<[f64; 2]> = g
                .geom_points(e.data)
                .iter()
                .map(|c| {
                    let p = c.to_latlng();
                    [p.lng, p.lat]
                })
                .collect();
            features.push(json!({
                "type": "Feature",
                "properties": {
                    "class": RoadClass::from_u8(r.road_class).map_or("?", |c| c.as_str()),
                    "zone": ZoneType::from_u8(r.zone).map_or("?", |z| z.as_str()),
                    "car": dirs(f, b, Mode::Car),
                    "motorbike": dirs(f, b, Mode::Motorbike),
                    "cycle": dirs(f, b, Mode::Cycle),
                    "walk": dirs(f, b, Mode::Walk),
                    "narrow": r.flags & FLAG_NARROW != 0,
                    "width_tagged": r.flags & FLAG_WIDTH_TAGGED != 0,
                    "width_m": (r.width_dm > 0).then(|| r.width_dm as f64 / 10.0),
                    "car_kmh": r.car_kmh,
                    "moto_kmh": r.moto_kmh,
                    "length_m": (r.length_m as f64).round(),
                },
                "geometry": { "type": "LineString", "coordinates": coords },
            }));
        }
        (
            json!({ "type": "FeatureCollection", "features": features }),
            truncated,
        )
    }
}
