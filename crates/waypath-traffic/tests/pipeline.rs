//! End to end on a small synthetic network: import -> match -> build speeds ->
//! travel times, then a graph rebuild where links must re-attach.
//!
//! ```text
//!   toll (way 200, one-way east, 3 m north of the arterial)
//!   ===========================================>
//!   arterial (way 100, two-way)          side street (way 400, one-way north)
//!   1 --- 2 --- 3 --- 4 --- 5 --- 6 --- 7 --- 8 --- 9 --- 10 --- 11
//!                                 ^ 401, 402 to the north
//! ```

use std::collections::HashMap;
use waypath_builder::assemble::{assemble_keyed, NodeStore, RawData, RawWay};
use waypath_builder::config::BuildConfig;
use waypath_builder::osm_keys::OsmKey;
use waypath_builder::tags::{classify, Tags};
use waypath_builder::zones::ZoneIndex;
use waypath_core::search::{TimeSource, Weighting};
use waypath_core::snap::SnapIndex;
use waypath_core::{DayType, Graph, LatLng, Mode, RoadClass, Slot};
use waypath_speeds::{RoadSpeeds, SpeedBounds, SpeedConfig, TrafficMode, TravelTime};
use waypath_traffic::aggregate::{aggregate, AggregateConfig};
use waypath_traffic::convert::{read_csv, ImportMeta};
use waypath_traffic::links::{Confidence, Link, Method, OsmIndex};
use waypath_traffic::matcher::{match_all, MatchConfig, Matcher, Unmatched};
use waypath_traffic::obs::{self, Dir};

const LAT: f64 = -6.2;
const LNG: f64 = 106.8;
const STEP: f64 = 0.001; // ~111 m

fn way(id: i64, refs: &[i64], tags: &[(&'static str, &'static str)]) -> RawWay {
    RawWay {
        id,
        refs: refs.to_vec(),
        attrs: classify(id, &Tags(tags.to_vec()), &BuildConfig::default()).unwrap(),
    }
}

/// The network; `extra_split` adds a crossing street at nodes 4 and 8, which
/// re-splits the arterial into more graph geometries (new ids everywhere).
fn raw(extra_split: bool) -> RawData {
    let mut nodes = Vec::new();
    for i in 0..11 {
        nodes.push((1 + i, LatLng::new(LAT, LNG + STEP * i as f64)));
        nodes.push((101 + i, LatLng::new(LAT + 0.00003, LNG + STEP * i as f64)));
    }
    nodes.push((401, LatLng::new(LAT + STEP, LNG + 5.0 * STEP)));
    nodes.push((402, LatLng::new(LAT + 2.0 * STEP, LNG + 5.0 * STEP)));
    nodes.push((501, LatLng::new(LAT - STEP, LNG + 3.0 * STEP)));
    nodes.push((502, LatLng::new(LAT - STEP, LNG + 7.0 * STEP)));
    let art: Vec<i64> = (1..=11).collect();
    let toll: Vec<i64> = (101..=111).collect();
    nodes.push((601, LatLng::new(LAT - 0.3 * STEP, LNG + 9.0 * STEP)));
    nodes.push((602, LatLng::new(LAT - 1.8 * STEP, LNG + 9.0 * STEP)));
    let mut ways = vec![
        way(100, &art, &[("highway", "primary")]),
        // A gang too narrow for cars, south off node 10.
        way(
            600,
            &[10, 601, 602],
            &[("highway", "living_street"), ("width", "1.5")],
        ),
        way(200, &toll, &[("highway", "motorway"), ("oneway", "yes")]),
        way(
            300,
            &[1, 101],
            &[("highway", "motorway_link"), ("oneway", "yes")],
        ),
        way(
            301,
            &[111, 11],
            &[("highway", "motorway_link"), ("oneway", "yes")],
        ),
        way(
            400,
            &[6, 401, 402],
            &[("highway", "residential"), ("oneway", "yes")],
        ),
    ];
    if extra_split {
        ways.push(way(500, &[501, 4], &[("highway", "residential")]));
        ways.push(way(501, &[502, 8], &[("highway", "residential")]));
    }
    RawData {
        ways,
        nodes: NodeStore::from_unsorted(nodes),
        ..Default::default()
    }
}

fn build(extra_split: bool, version: &str) -> (Graph, Vec<OsmKey>) {
    let (g, _, keys) = assemble_keyed(
        &raw(extra_split),
        &ZoneIndex::empty(),
        &BuildConfig::default(),
        version,
    )
    .unwrap();
    (g, keys)
}

fn wkt(lat: f64, from_i: f64, to_i: f64) -> String {
    format!(
        "\"LINESTRING({} {lat}, {} {lat}, {} {lat})\"",
        LNG + STEP * from_i,
        LNG + STEP * (from_i + to_i) / 2.0,
        LNG + STEP * to_i
    )
}

fn provider_csv(dir: &std::path::Path) -> std::path::PathBuf {
    let south = LAT - 0.00007; // ~8 m off the arterial
    let north = LAT + 0.00004;
    let rows = [
        // A: arterial, both ways, class hint.
        format!(
            "A,both,{},mon-thu,07:00,09:00,10,,all,arterial,",
            wkt(south, 1.5, 8.5)
        ),
        format!(
            "A,both,{},mon-thu,00:00,05:00,40,,all,arterial,",
            wkt(south, 1.5, 8.5)
        ),
        // T: toll, class hint -> the toll road although the arterial is right under it.
        format!(
            "T,both,{},mon-thu,07:00,09:00,60,,car,toll,",
            wkt(north, 1.0, 9.0)
        ),
        // U: same line, no class hint -> ambiguous.
        format!(
            "U,forward,{},mon-thu,07:00,09:00,99,,car,,",
            wkt(LAT, 1.0, 9.0)
        ),
        // O: one-way side street the provider has as two-way.
        format!(
            "O,both,\"LINESTRING({x} {a}, {x} {b})\",daily,07:00,08:00,20,,all,,",
            x = LNG + 5.0 * STEP + 0.00005,
            a = LAT + 0.1 * STEP,
            b = LAT + 1.9 * STEP
        ),
        // M: motorbike data on the arterial.
        format!(
            "M,forward,{},mon-thu,07:00,09:00,15,,motorbike,arterial,",
            wkt(south, 1.5, 8.5)
        ),
        // G: mixed traffic on the gang -> matched for motorbike.
        format!(
            "G,forward,\"LINESTRING({x} {a}, {x} {b})\",daily,07:00,08:00,12,,all,,",
            x = LNG + 9.0 * STEP + 0.00004,
            a = LAT - 0.35 * STEP,
            b = LAT - 1.75 * STEP
        ),
        // H: provider names the OSM way.
        format!(
            "H,backward,{},sat,10:00,11:00,25,,all,,100",
            wkt(south, 2.0, 6.0)
        ),
    ];
    let p = dir.join("acme.csv");
    let mut s = String::from(
        "segment_id,direction,geometry,days,start,end,speed_kmh,travel_time_s,vehicle_class,road_class,osm_way_ids\n",
    );
    for r in rows {
        s.push_str(&r);
        s.push('\n');
    }
    std::fs::write(&p, s).unwrap();
    p
}

fn find<'a>(links: &'a [Link], seg: &str, d: Dir) -> Vec<&'a Link> {
    links
        .iter()
        .filter(|l| l.segment_id == seg && l.direction == d)
        .collect()
}

/// Directed edge on `way` heading east (or west), covering lng index i..i+1.
fn edge_on(g: &Graph, keys: &[OsmKey], way: i64, i: usize, east: bool) -> u32 {
    let mid = LNG + STEP * (i as f64 + 0.5);
    for (gid, k) in keys.iter().enumerate() {
        if k.way_id != way {
            continue;
        }
        let pts = g.geom_points(gid as u32);
        let (a, b) = (pts[0].to_latlng().lng, pts[pts.len() - 1].to_latlng().lng);
        if a.min(b) <= mid && mid <= a.max(b) {
            let fwd_is_east = b > a;
            return g.geom_edges(gid as u32)[usize::from(fwd_is_east != east)];
        }
    }
    panic!("no edge on way {way} at {i}");
}

fn edge_on_way(keys: &[OsmKey], g: &Graph, way: i64) -> u32 {
    let gid = keys.iter().position(|k| k.way_id == way).unwrap() as u32;
    g.geom_edges(gid)[0]
}

#[test]
fn import_match_build_and_rebuild() {
    let dir = tempfile::tempdir().unwrap();
    let meta = ImportMeta {
        source: "acme".into(),
        release: "2026.09".into(),
        licence: "acme-eval".into(),
        utc_offset_min: 0,
    };
    let (rows, rep) = read_csv(&provider_csv(dir.path()), &meta).unwrap();
    assert!(rep.rejected.is_empty(), "{:?}", rep.rejected);
    let op = dir.path().join("obs.parquet");
    obs::write(&rows, &op).unwrap();
    let rows = obs::read(&op).unwrap();

    // --- match on graph 1 ---
    let (g, keys) = build(false, "g1");
    let osm = OsmIndex::new(keys.clone());
    let snap = SnapIndex::new(&g);
    let m = Matcher {
        graph: &g,
        snap: &snap,
        osm: &osm,
        cfg: MatchConfig::default(),
    };
    let (links, mrep) = match_all(&m, &rows, &[]);

    for d in [Dir::Forward, Dir::Backward] {
        let a = find(&links, "A", d);
        assert!(!a.is_empty(), "A {d:?} unmatched: {:?}", mrep.unmatched);
        assert!(a
            .iter()
            .all(|l| l.way_id == 100 && l.confidence == Confidence::High));
        assert!(a.iter().all(|l| l.way_forward == (d == Dir::Forward)));
        assert_eq!(a[0].method, Method::Geometry);
    }
    let t = find(&links, "T", Dir::Forward);
    assert!(
        t.iter()
            .all(|l| l.way_id == 200 && l.confidence == Confidence::High),
        "{t:?}"
    );
    // The toll is one-way: westbound the only road is the arterial, which a
    // toll hint must not accept.
    assert!(find(&links, "T", Dir::Backward).is_empty());
    assert!(mrep
        .unmatched
        .iter()
        .any(|(k, why)| k.2 == "T" && k.3 == Dir::Backward && *why == Unmatched::ClassMismatch));
    let u = find(&links, "U", Dir::Forward);
    assert!(
        !u.is_empty() && u.iter().all(|l| l.confidence == Confidence::Low),
        "{u:?}"
    );
    assert!(find(&links, "O", Dir::Forward)
        .iter()
        .all(|l| l.way_id == 400));
    assert!(find(&links, "O", Dir::Backward).is_empty());
    assert!(mrep
        .unmatched
        .iter()
        .any(|(k, why)| k.2 == "O" && k.3 == Dir::Backward && *why == Unmatched::NoEndCandidates));
    let mm = find(&links, "M", Dir::Forward);
    assert!(mm
        .iter()
        .all(|l| l.mode == Mode::Motorbike && l.way_id == 100));
    let gang = find(&links, "G", Dir::Forward);
    assert!(
        !gang.is_empty()
            && gang
                .iter()
                .all(|l| l.way_id == 600 && l.mode == Mode::Motorbike),
        "{gang:?} {:?}",
        mrep.unmatched
    );
    let h = find(&links, "H", Dir::Backward);
    assert!(!h.is_empty() && h[0].method == Method::OsmHint);
    // A covers lng 1.5 .. 8.5 of 10 steps of way 100.
    let a = find(&links, "A", Dir::Forward);
    assert!((a[0].way_from - 0.15).abs() < 0.01, "{:?}", a[0]);
    assert!((a.last().unwrap().way_to - 0.85).abs() < 0.01);

    let lp = dir.path().join("links.parquet");
    waypath_traffic::links::write(&links, &lp).unwrap();
    let links = waypath_traffic::links::read(&lp).unwrap();

    // --- build speeds on graph 1 ---
    let out = aggregate(&g, &osm, &rows, &links, &AggregateConfig::default());
    assert_eq!(
        out.report.rows_low_confidence_skipped, 1,
        "{:?}",
        out.report
    );
    let am = Slot::new(DayType::MonThu, 3).unwrap(); // 07:00-08:00
    let night = Slot::new(DayType::MonThu, 0).unwrap();
    let rs = RoadSpeeds::from_rows("t", &g, &out.rows, out.sources.clone());
    let p = dir.path().join("rs.bin");
    rs.write(&p).unwrap();
    let rs = RoadSpeeds::load(&p, &g).unwrap();

    let art_e = edge_on(&g, &keys, 100, 4, true);
    let art_w = edge_on(&g, &keys, 100, 4, false);
    let toll = edge_on(&g, &keys, 200, 4, true);
    let car_kmh = g.edge(art_e).car_kmh as f32;
    let close = |a: Option<f32>, b: f32| a.is_some_and(|a| (a / b - 1.0).abs() < 0.008);
    // Speeds averaged as times: A alone on the arterial (U was skipped).
    assert!(
        close(rs.car(art_e, am), 10.0 / car_kmh),
        "{:?} vs {}",
        rs.car(art_e, am),
        10.0 / car_kmh
    );
    assert!(close(rs.car(art_w, am), 10.0 / car_kmh));
    assert!(close(rs.car(art_e, night), 40.0 / car_kmh));
    assert!(close(rs.car(toll, am), 60.0 / g.edge(toll).car_kmh as f32));
    assert_eq!(rs.car(art_e, Slot::new(DayType::Sun, 3).unwrap()), None);
    let moto_kmh = g.edge(art_e).moto_kmh as f32;
    assert!(close(rs.moto(art_e, am), 15.0 / moto_kmh));
    // Way 100 is split only where other roads join (nodes 1, 6, 10, 11):
    // three geometries; A (lng 1.5..8.5) covers the first two partly.
    assert_eq!(keys.iter().filter(|k| k.way_id == 100).count(), 3);
    assert!(rs.car(edge_on(&g, &keys, 100, 0, true), am).is_some());
    assert!(rs.car(edge_on(&g, &keys, 100, 8, false), am).is_some());
    assert_eq!(rs.car(edge_on(&g, &keys, 100, 9, true), am), None);
    // The ramps are not covered.
    assert_eq!(rs.car(edge_on_way(&keys, &g, 300), am), None);

    // Mixed traffic on the gang became motorbike data there.
    let gang_e = g.geom_edges(keys.iter().position(|k| k.way_id == 600).unwrap() as u32)[0];
    let daily_am = Slot::new(DayType::Sat, 3).unwrap();
    assert!(
        close(
            rs.moto(gang_e, daily_am),
            12.0 / g.edge(gang_e).moto_kmh as f32
        ),
        "{:?} {:?} {}",
        rs.moto(gang_e, daily_am),
        rs.car(gang_e, daily_am),
        g.edge(gang_e).moto_kmh
    );
    assert_eq!(rs.car(gang_e, daily_am), None);

    // The weighting uses it, motorbike from its own data.
    let cfg = SpeedConfig::default();
    let w = |mode| TravelTime {
        mode,
        cfg: &cfg,
        bounds: SpeedBounds::from_graph(&g),
        traffic: TrafficMode::Slot {
            factors: None,
            roads: Some(&rs),
            slot: am,
        },
    };
    let rec = g.edge(art_e);
    let t_car = w(Mode::Car).edge_time(art_e, rec);
    assert!(
        (t_car - rec.length_m / (10.0 / 3.6)).abs() / t_car < 0.01,
        "{t_car}"
    );
    assert_eq!(w(Mode::Car).time_source(art_e, rec), TimeSource::RoadSpeed);

    // Refit table: arterial cell for the morning slot.
    let cell = out
        .factor_rows
        .iter()
        .find(|r| r.zone.is_none() && r.class == RoadClass::Arterial && r.slot == am)
        .unwrap();
    assert!(
        (cell.factor - (10.0 / car_kmh) as f64).abs() < 0.01,
        "{cell:?}"
    );

    // --- rebuild: arterial re-split, all geometry ids new ---
    let (g2, keys2) = build(true, "g2");
    assert!(g2.num_geoms() > g.num_geoms());
    let osm2 = OsmIndex::new(keys2.clone());
    let snap2 = SnapIndex::new(&g2);
    let m2 = Matcher {
        graph: &g2,
        snap: &snap2,
        osm: &osm2,
        cfg: MatchConfig::default(),
    };
    let (links2, rep2) = match_all(&m2, &rows, &links);
    assert_eq!(
        rep2.reused,
        rep2.segments - rep2.unmatched.len(),
        "{rep2:?}"
    );
    assert_eq!(links2.len(), links.len());
    let out2 = aggregate(&g2, &osm2, &rows, &links2, &AggregateConfig::default());
    let rows2 = RoadSpeeds::from_rows("t2", &g2, &out2.rows, vec![]);
    for i in [2usize, 4, 6] {
        let e = edge_on(&g2, &keys2, 100, i, true);
        assert!(close(rows2.car(e, am), 10.0 / car_kmh), "edge at {i}");
    }

    // --- a way disappears: its links stop resolving and are re-matched ---
    let mut r3 = raw(false);
    r3.ways.retain(|w| w.id != 400);
    let (g3, _, keys3) =
        assemble_keyed(&r3, &ZoneIndex::empty(), &BuildConfig::default(), "g3").unwrap();
    let osm3 = OsmIndex::new(keys3);
    let snap3 = SnapIndex::new(&g3);
    let m3 = Matcher {
        graph: &g3,
        snap: &snap3,
        osm: &osm3,
        cfg: MatchConfig::default(),
    };
    let (_, rep3) = match_all(&m3, &rows, &links);
    assert!(rep3
        .unmatched
        .iter()
        .any(|(k, _)| k.2 == "O" && k.3 == Dir::Forward));
    let by_seg: HashMap<_, _> = rep3
        .unmatched
        .iter()
        .map(|(k, w)| ((k.2.clone(), k.3), *w))
        .collect();
    assert!(!by_seg.contains_key(&("A".to_string(), Dir::Forward)));

    // --- purge a source ---
    let kept: Vec<_> = rows.iter().filter(|o| o.source != "acme").collect();
    assert!(kept.is_empty());
}
