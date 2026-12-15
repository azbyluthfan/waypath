//! Scratch: one shortest path per pair, with and without landmarks:
//! edges settled, time, and how tight each bound is at the origin.
//! alt_probe <server.toml> [n]
use std::collections::HashMap;
use std::time::Instant;
use waypath_core::search::landmarks::Landmarks;
use waypath_core::search::{shortest_path_lm, Endpoint, Workspace};
use waypath_core::snap::SnapIndex;
use waypath_core::{Graph, LatLng, Mode, Slot, ZoneType};
use waypath_server::config::ServerConfig;
use waypath_speeds::travel_time::{SpeedBounds, TrafficMode, TravelTime};
use waypath_speeds::FactorStore;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let cfg = ServerConfig::load(std::path::Path::new(&a[1])).unwrap();
    let g = Graph::open(&cfg.graph).unwrap();
    let n: usize = a.get(2).map(|s| s.parse().unwrap()).unwrap_or(20);
    let store = FactorStore::open(cfg.factors.as_deref());
    let snap = SnapIndex::new(&g);
    let bounds = SpeedBounds::from_graph(&g);
    let fac = store.current();
    let roads = cfg
        .road_speeds
        .as_ref()
        .map(|p| waypath_speeds::RoadSpeeds::load(p, &g).unwrap());
    let t = Instant::now();
    let ceil = waypath_speeds::SpeedCeiling::new(
        &[Mode::Car],
        &cfg.speeds,
        bounds,
        fac.as_deref(),
        roads.as_ref(),
    );
    let seed = g
        .edges()
        .iter()
        .find(|e| e.road_class() == waypath_core::RoadClass::Toll)
        .map_or(0, |e| e.tail);
    let lm = Landmarks::build(&g, 8, seed, |e, r| ceil.lower_bound_s(e, r));
    eprintln!(
        "landmarks {} in {:.1} s",
        lm.count(),
        t.elapsed().as_secs_f32()
    );
    let w = TravelTime {
        mode: Mode::Car,
        cfg: &cfg.speeds,
        bounds,
        traffic: TrafficMode::Slot {
            factors: fac.as_deref(),
            roads: roads.as_ref(),
            slot: Slot::new(waypath_core::DayType::MonThu, 14).unwrap(),
        },
    };
    let mut ws = Workspace::new(g.num_edges());
    let mut s: u64 = 0x5EED;
    let mut rnd = || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        s
    };
    println!("km,cost_s,euclid_lb,alt_lb,settled_plain,ms_plain,settled_alt,ms_alt");
    let mut done = 0;
    while done < n {
        let e = (rnd() % g.num_edges() as u64) as u32;
        let rec = g.edge(e);
        if !rec.allows(Mode::Car)
            || !matches!(rec.zone(), ZoneType::MetroCore | ZoneType::MetroPeriphery)
        {
            continue;
        }
        let o = g.node(rec.tail);
        let km = 10.0 + (rnd() % 1000) as f64 / 1000.0 * 140.0;
        let b = (rnd() % 6283) as f64 / 1000.0;
        let t = LatLng::new(
            o.lat + km * 1000.0 * b.cos() / 110_574.0,
            o.lng + km * 1000.0 * b.sin() / (111_320.0 * o.lat.to_radians().cos()),
        );
        let (Some(so), Some(sd)) = (
            snap.snap(&g, o, Mode::Car, 500.0),
            snap.snap(&g, t, Mode::Car, 1000.0),
        ) else {
            continue;
        };
        let ep = |s: &waypath_core::snap::Snap| Endpoint {
            edges: s.edges(&g, Mode::Car),
            offroad_s: 0.0,
            point: s.point,
        };
        let (src, dst) = (ep(&so), ep(&sd));
        let none = HashMap::new();
        let t0 = Instant::now();
        let p = shortest_path_lm(&g, &w, &mut ws, &src, &dst, &none, None, None).unwrap();
        let (sp, mp) = (ws.settled, t0.elapsed().as_secs_f64() * 1e3);
        let Some(p) = p else { continue };
        let t1 = Instant::now();
        let q = shortest_path_lm(&g, &w, &mut ws, &src, &dst, &none, None, Some(&lm))
            .unwrap()
            .unwrap();
        let (sa, ma) = (ws.settled, t1.elapsed().as_secs_f64() * 1e3);
        assert!((p.cost - q.cost).abs() < 0.5, "{} {}", p.cost, q.cost);
        let tails: Vec<_> = dst.edges.iter().map(|&(t, _)| g.edge(t).tail).collect();
        let lb = lm.towards(&tails).seconds(g.edge(src.edges[0].0).head);
        let eu = waypath_core::geo::haversine_m(so.point, sd.point)
            / (bounds.car_kmh * bounds.max_factor / 3.6);
        println!(
            "{km:.0},{:.0},{eu:.0},{lb:.0},{sp},{mp:.0},{sa},{ma:.0}",
            p.cost
        );
        done += 1;
    }
}
