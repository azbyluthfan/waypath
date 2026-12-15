//! Graph summary for QA: per road class, which modes may use it, in how many
//! directions, and how width affected cars; and road km per zone type and
//! class. Optionally limited to a bbox.

use serde_json::{json, Value};
use waypath_core::graph::{FLAG_NARROW, FLAG_WIDTH_TAGGED, NONE};
use waypath_core::{Graph, LatLng, Mode, RoadClass, ZoneType};

/// `bbox` = (min_lat, min_lng, max_lat, max_lng); a segment counts when its
/// first node is inside.
pub fn graph_stats(g: &Graph, bbox: Option<[f64; 4]>) -> Value {
    #[derive(Default, Clone)]
    struct C {
        segments: u64,
        km: f64,
        // per mode: [both directions, one direction only] in km
        mode_km: [[f64; 2]; 4],
        motorbike_only_km: f64,
        narrow_km: f64,
        width_tagged_km: f64,
    }
    let mut per = vec![C::default(); RoadClass::COUNT];
    let mut zone_km = vec![vec![0.0f64; RoadClass::COUNT]; ZoneType::COUNT];
    let inside = |p: LatLng| {
        bbox.is_none_or(|b| p.lat >= b[0] && p.lng >= b[1] && p.lat <= b[2] && p.lng <= b[3])
    };

    for gid in 0..g.num_geoms() as u32 {
        let [f, b] = g.geom_edges(gid);
        let any = if f != NONE { f } else { b };
        let rec = g.edge(any);
        if !inside(g.node(rec.tail)) {
            continue;
        }
        let km = rec.length_m as f64 / 1000.0;
        zone_km[rec.zone as usize][rec.road_class as usize] += km;
        let c = &mut per[rec.road_class as usize];
        c.segments += 1;
        c.km += km;
        let acc = |e: u32| if e == NONE { 0u8 } else { g.edge(e).access };
        let (af, ab) = (acc(f), acc(b));
        for m in Mode::ALL {
            let (x, y) = (af & m.bit() != 0, ab & m.bit() != 0);
            if x && y {
                c.mode_km[m as usize][0] += km;
            } else if x || y {
                c.mode_km[m as usize][1] += km;
            }
        }
        let all = af | ab;
        if all & Mode::Motorbike.bit() != 0 && all & Mode::Car.bit() == 0 {
            c.motorbike_only_km += km;
        }
        if rec.flags & FLAG_NARROW != 0 {
            c.narrow_km += km;
        }
        if rec.flags & FLAG_WIDTH_TAGGED != 0 {
            c.width_tagged_km += km;
        }
    }

    let r1 = |x: f64| (x * 10.0).round() / 10.0;
    let classes: serde_json::Map<String, Value> = RoadClass::ALL
        .iter()
        .map(|cl| {
            let c = &per[*cl as usize];
            let modes: serde_json::Map<String, Value> = Mode::ALL
                .iter()
                .map(|m| {
                    let [both, one] = c.mode_km[*m as usize];
                    (
                        m.as_str().to_string(),
                        json!({ "two_way_km": r1(both), "one_way_km": r1(one) }),
                    )
                })
                .collect();
            (
                cl.as_str().to_string(),
                json!({
                    "segments": c.segments,
                    "km": r1(c.km),
                    "modes": modes,
                    "motorbike_only_km": r1(c.motorbike_only_km),
                    "car_narrow_km": r1(c.narrow_km),
                    "width_tagged_km": r1(c.width_tagged_km),
                }),
            )
        })
        .collect();
    let zones: serde_json::Map<String, Value> = ZoneType::ALL
        .iter()
        .map(|z| {
            let row = &zone_km[*z as usize];
            let mut m: serde_json::Map<String, Value> = RoadClass::ALL
                .iter()
                .map(|c| (c.as_str().to_string(), json!(r1(row[*c as usize]))))
                .collect();
            m.insert("total".into(), json!(r1(row.iter().sum())));
            (z.as_str().to_string(), Value::Object(m))
        })
        .collect();
    json!({
        "graph_version": g.version(),
        "bbox": bbox,
        "turn_bans": g.num_turn_bans(),
        "classes": classes,
        "zones_km": zones,
    })
}
