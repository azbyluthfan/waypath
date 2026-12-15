//! Isochrone latency and throughput on a real graph, in process (no gRPC).
//!
//! cargo run --release -p waypath-server --example bench_iso -- <server.toml> [n]
//!
//! Centers are random road points in metro zones (seeded, repeatable).
//! FAST_ONLY=1 skips the slow sampled-H3 and polygon steps; TRAFFIC=1:17
//! searches with the config's factor table at Tuesday 17:00.
//! Prints per-phase latency (snap, search, H3 from the road index, H3 by
//! sampling, polygons), how many cells the two H3 methods disagree on, and
//! requests per second through the engine across thread counts.
//! FAST_ONLY=1 skips the slow methods and the throughput runs.

use rayon::prelude::*;
use std::sync::Arc;
use std::time::Instant;
use waypath_core::search::{self, Direction, Endpoint, Workspace};
use waypath_core::snap::SnapIndex;
use waypath_core::{Graph, LatLng, Mode, ZoneType};
use waypath_geometry::h3index::H3RoadIndex;
use waypath_geometry::isochrone::{h3_bands, polygon_bands, PolygonOptions};
use waypath_proto::v1 as pb;
use waypath_server::config::ServerConfig;
use waypath_server::engine::Engine;
use waypath_speeds::{FactorStore, SpeedBounds, TrafficMode, TravelTime};

fn centers(g: &Graph, n: usize) -> Vec<LatLng> {
    // xorshift, fixed seed
    let mut s: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut out = Vec::new();
    while out.len() < n {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        let e = (s % g.num_edges() as u64) as u32;
        let r = g.edge(e);
        if matches!(r.zone(), ZoneType::MetroCore | ZoneType::MetroPeriphery) && r.allows(Mode::Car)
        {
            out.push(g.node(r.tail));
        }
    }
    out
}

fn pct(v: &mut [f64], p: f64) -> f64 {
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * p).round() as usize]
}

fn summary(name: &str, v: &mut [f64]) {
    let mean = v.iter().sum::<f64>() / v.len() as f64;
    println!(
        "  {name:<10} mean {mean:7.1}  p50 {:7.1}  p90 {:7.1}  p99 {:7.1}  ms",
        pct(v, 0.5),
        pct(v, 0.9),
        pct(v, 0.99)
    );
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cfg = ServerConfig::load(std::path::Path::new(&args[1])).unwrap();
    let n: usize = args.get(2).map(|s| s.parse().unwrap()).unwrap_or(200);
    let t = Instant::now();
    let g = Arc::new(Graph::open(&cfg.graph).unwrap());
    let snap = SnapIndex::new(&g);
    let engine = Engine::new(
        g.clone(),
        Arc::new(FactorStore::open(cfg.factors.as_deref())),
        cfg.clone(),
    );
    eprintln!("loaded in {:.1} s", t.elapsed().as_secs_f32());
    let cs = centers(&g, n);
    let bounds = SpeedBounds::from_graph(&g);
    let t = Instant::now();
    let ci = H3RoadIndex::build(&g, cfg.isochrone.default_h3_resolution).unwrap();
    eprintln!(
        "H3 road index: {} cells, {} runs, {:.0} MB, built in {:.1} s",
        ci.num_cells(),
        ci.num_runs(),
        ci.bytes() as f64 / 1e6,
        t.elapsed().as_secs_f32()
    );
    let only_fast = std::env::var("FAST_ONLY").is_ok();
    // TRAFFIC=<weekday 0-6>:<hour>, e.g. 1:17 = Tuesday 17:00: search with the
    // config's factor table at that slot instead of free-flow.
    let table = cfg
        .factors
        .as_ref()
        .map(|f| waypath_speeds::FactorTable::load_parquet(f).unwrap());
    let traffic_at: Option<u32> = std::env::var("TRAFFIC").ok().map(|v| {
        v.split_once(':')
            .expect("TRAFFIC=<weekday>:<hour>")
            .1
            .parse()
            .unwrap()
    });
    let slot = std::env::var("TRAFFIC").ok().map(|v| {
        let (d, h) = v.split_once(':').expect("TRAFFIC=<weekday>:<hour>");
        waypath_core::Slot::from_local(d.parse().unwrap(), h.parse().unwrap())
    });
    if slot.is_some() && table.is_none() {
        panic!("TRAFFIC set but the config has no factors file");
    }
    eprintln!(
        "traffic: {}",
        match slot {
            Some(s) => format!("factors at slot {s:?}"),
            None => "free-flow".into(),
        }
    );

    for (mode, durations) in [
        (Mode::Car, vec![600u32, 1200, 1800]),
        (Mode::Motorbike, vec![600, 1200, 1800]),
        (Mode::Car, vec![900]),
        (Mode::Car, vec![1800, 3600]),
        (Mode::Walk, vec![600, 900]),
    ] {
        let max = *durations.iter().max().unwrap() as f32;
        let w = TravelTime {
            mode,
            cfg: &cfg.speeds,
            bounds,
            traffic: match slot {
                Some(slot) => TrafficMode::Slot {
                    factors: table.as_ref(),
                    roads: None,
                    slot,
                },
                None => TrafficMode::FreeFlow,
            },
        };
        let mut ws = Workspace::new(g.num_edges());
        let (mut ts, mut tq, mut th, mut tp, mut settled, mut cells) =
            (vec![], vec![], vec![], vec![], vec![], vec![]);
        let (mut tf, mut diff, mut pieces_n) = (vec![], vec![], vec![]);
        for &c in &cs {
            let t0 = Instant::now();
            let Some(s) = snap.snap(&g, c, mode, cfg.limits.snap_radius_m) else {
                continue;
            };
            let ep = Endpoint {
                edges: s.edges(&g, mode),
                offroad_s: 0.0,
                point: s.point,
            };
            let t1 = Instant::now();
            let pieces =
                search::isochrone(&g, &w, &mut ws, &ep, Direction::Outbound, max, None).unwrap();
            let t2 = Instant::now();
            let fast = ci.bands(&g, &pieces, &durations);
            let t2b = Instant::now();
            tf.push((t2b - t2).as_secs_f64() * 1e3);
            pieces_n.push(pieces.len() as f64);
            if only_fast {
                ts.push((t1 - t0).as_secs_f64() * 1e3);
                tq.push((t2 - t1).as_secs_f64() * 1e3);
                settled.push(ws.settled as f64);
                cells.push(fast.iter().map(Vec::len).sum::<usize>() as f64);
                continue;
            }
            let t2 = Instant::now();
            let h = h3_bands(&g, &pieces, &durations, cfg.isochrone.default_h3_resolution).unwrap();
            let t3 = Instant::now();
            // Cells that differ between the two methods, as a share of the old count.
            let (mut nd, mut nt) = (0usize, 0usize);
            for (a, b) in h.iter().zip(&fast) {
                let sa: std::collections::HashSet<_> = a.iter().collect();
                let sb: std::collections::HashSet<_> = b.iter().collect();
                nd += sa.symmetric_difference(&sb).count();
                nt += a.len();
            }
            diff.push(100.0 * nd as f64 / nt.max(1) as f64);
            let o = PolygonOptions {
                cell_m: cfg.isochrone.cell_m_metro,
                buffer_m: cfg.isochrone.buffer_m,
                walk_mps: cfg.speeds.offroad_kmh / 3.6,
                simplify_m: cfg.isochrone.default_simplify_m,
                max_cells: cfg.isochrone.max_raster_cells,
            };
            let _p = polygon_bands(&g, &pieces, s.point, &durations, &o);
            let t4 = Instant::now();
            let ms = |a: Instant, b: Instant| (b - a).as_secs_f64() * 1e3;
            ts.push(ms(t0, t1));
            tq.push(ms(t1, t2));
            th.push(ms(t2, t3));
            tp.push(ms(t3, t4));
            settled.push(ws.settled as f64);
            cells.push(h.iter().map(Vec::len).sum::<usize>() as f64);
        }
        println!(
            "{mode} {:?} min, {} centers, settled p50 {:.0}k, H3 res {} cells p50 {:.0}",
            durations.iter().map(|d| d / 60).collect::<Vec<_>>(),
            tq.len(),
            pct(&mut settled, 0.5) / 1e3,
            cfg.isochrone.default_h3_resolution,
            pct(&mut cells, 0.5)
        );
        summary("snap", &mut ts);
        summary("search", &mut tq);
        summary("h3 index", &mut tf);
        println!("  pieces p50 {:.0}k", pct(&mut pieces_n, 0.5) / 1e3);
        if !only_fast {
            summary("h3 sampled", &mut th);
            summary("polygons", &mut tp);
            summary("diff %", &mut diff);
        }
    }

    // Throughput through the engine (validation, snap, search, H3), car 10/20/30.
    let reqs: Vec<pb::IsochroneRequest> = cs
        .iter()
        .map(|c| pb::IsochroneRequest {
            center: Some(pb::LatLng {
                lat: c.lat,
                lng: c.lng,
            }),
            mode: pb::Mode::Car as i32,
            direction: pb::Direction::Outbound as i32,
            durations_s: vec![600, 1200, 1800],
            format: pb::GeometryFormat::H3 as i32,
            time: Some(pb::TimeSpec {
                spec: Some(match &traffic_at {
                    // Tuesday 2027-01-12 at the TRAFFIC hour, WIB.
                    Some(h) => pb::time_spec::Spec::Departure(prost_types::Timestamp {
                        seconds: 1_799_686_800 + *h as i64 * 3600,
                        nanos: 0,
                    }),
                    None => pb::time_spec::Spec::FreeFlow(true),
                }),
                require_traffic: traffic_at.is_some(),
            }),
            ..Default::default()
        })
        .collect();
    for threads in [1usize, 4, 8] {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap();
        let t = Instant::now();
        let ok: usize = pool.install(|| {
            reqs.par_iter()
                .map(|r| usize::from(engine.isochrone(r, None).is_ok()))
                .sum()
        });
        let s = t.elapsed().as_secs_f64();
        println!(
            "engine, car 10/20/30 min H3, {}, {threads} threads: {:.1} req/s ({ok}/{} ok, {:.1} s)",
            if traffic_at.is_some() {
                "traffic"
            } else {
                "free-flow"
            },
            reqs.len() as f64 / s,
            reqs.len(),
            s
        );
    }
}
