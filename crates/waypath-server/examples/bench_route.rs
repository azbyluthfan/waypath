//! Route latency on a real graph, in process (no gRPC), by distance band.
//!
//! cargo run --release -p waypath-server --example bench_route -- <server.toml> [n per band]
//!
//! Origins are random car-road points in city zones (metro core, metro
//! periphery, secondary city); destinations at a random bearing and
//! straight-line distance in each band, snapped to a car road. Car and
//! motorbike, Tuesday 17:30 WIB with traffic, default alternatives (up to
//! 3). Seeded, so runs are comparable. Prints p50/p90/p95/max latency and
//! the mean number of paths returned per band and mode.

use std::sync::Arc;
use std::time::Instant;
use waypath_core::snap::SnapIndex;
use waypath_core::{Graph, LatLng, Mode, ZoneType};
use waypath_proto::v1 as pb;
use waypath_server::config::ServerConfig;
use waypath_server::engine::Engine;
use waypath_speeds::FactorStore;

struct Rng(u64);
impl Rng {
    fn u64(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn f64(&mut self) -> f64 {
        (self.u64() >> 11) as f64 / (1u64 << 53) as f64
    }
}

fn pairs(
    g: &Graph,
    snap: &SnapIndex,
    n: usize,
    lo_km: f64,
    hi_km: f64,
    seed: u64,
) -> Vec<(LatLng, LatLng)> {
    let mut r = Rng(seed);
    let mut out = Vec::new();
    let mut tries = 0;
    while out.len() < n && tries < n * 2000 {
        tries += 1;
        let e = (r.u64() % g.num_edges() as u64) as u32;
        let rec = g.edge(e);
        if !rec.allows(Mode::Car)
            || !matches!(
                rec.zone(),
                ZoneType::MetroCore | ZoneType::MetroPeriphery | ZoneType::SecondaryCity
            )
        {
            continue;
        }
        let o = g.node(rec.tail);
        let km = lo_km + r.f64() * (hi_km - lo_km);
        let b = r.f64() * std::f64::consts::TAU;
        let t = LatLng::new(
            o.lat + km * 1000.0 * b.cos() / 110_574.0,
            o.lng + km * 1000.0 * b.sin() / (111_320.0 * o.lat.to_radians().cos()),
        );
        if let Some(s) = snap.snap(g, t, Mode::Car, 1000.0) {
            out.push((o, s.point));
        }
    }
    out
}

fn pct(v: &mut [f64], p: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * p).round() as usize]
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cfg = ServerConfig::load(std::path::Path::new(&args[1])).unwrap();
    let n: usize = args.get(2).map(|s| s.parse().unwrap()).unwrap_or(40);
    let t = Instant::now();
    let g = Arc::new(Graph::open(&cfg.graph).unwrap());
    let engine = Engine::new(
        g.clone(),
        Arc::new(FactorStore::open(cfg.factors.as_deref())),
        cfg.clone(),
    );
    let snap = SnapIndex::new(&g);
    if cfg.landmarks > 0 {
        while !engine.landmarks_ready() {
            std::thread::sleep(std::time::Duration::from_millis(200));
        }
    }
    eprintln!("loaded in {:.1} s", t.elapsed().as_secs_f32());
    // PATHS=1 measures single fastest paths; default up to 3 alternatives.
    let max_paths: u32 = std::env::var("PATHS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    // Tuesday 2027-01-12 17:30 WIB.
    let dep = prost_types::Timestamp {
        seconds: 1_799_749_800,
        nanos: 0,
    };
    println!("band,mode,n,errors,p50_ms,p90_ms,p95_ms,max_ms,mean_paths");
    for (i, (lo, hi)) in [(5.0, 20.0), (20.0, 80.0), (80.0, 250.0)]
        .into_iter()
        .enumerate()
    {
        let ps = pairs(&g, &snap, n, lo, hi, 0x5EED + i as u64);
        for (mode, name) in [(pb::Mode::Car, "car"), (pb::Mode::Motorbike, "motorbike")] {
            let (mut ms, mut errs, mut paths) = (Vec::new(), 0, 0usize);
            for (o, d) in &ps {
                let req = pb::RouteRequest {
                    origin: Some(pb::LatLng {
                        lat: o.lat,
                        lng: o.lng,
                    }),
                    destination: Some(pb::LatLng {
                        lat: d.lat,
                        lng: d.lng,
                    }),
                    mode: mode as i32,
                    time: Some(pb::TimeSpec {
                        spec: Some(pb::time_spec::Spec::Departure(dep)),
                        ..Default::default()
                    }),
                    alternatives: (max_paths > 0).then(|| pb::AlternativeOptions {
                        max_paths,
                        ..Default::default()
                    }),
                    include_geometry: false,
                };
                let t = Instant::now();
                match engine.route(&req, None) {
                    Ok(r) => {
                        ms.push(t.elapsed().as_secs_f64() * 1000.0);
                        paths += r.paths.len();
                    }
                    Err(_) => errs += 1,
                }
            }
            let ok = ms.len();
            println!(
                "{lo}-{hi}km,{name},{ok},{errs},{:.0},{:.0},{:.0},{:.0},{:.2}",
                pct(&mut ms, 0.5),
                pct(&mut ms, 0.9),
                pct(&mut ms, 0.95),
                pct(&mut ms, 1.0),
                paths as f64 / ok.max(1) as f64
            );
        }
    }
}
