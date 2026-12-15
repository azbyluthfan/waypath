//! Scratch: how small can stored isochrone results get? Runs real requests
//! and compares encodings of the IsochroneResponse.
use prost::Message;
use std::sync::Arc;
use std::time::Instant;
use waypath_core::Graph;
use waypath_proto::v1 as pb;
use waypath_server::config::ServerConfig;
use waypath_server::engine::Engine;
use waypath_speeds::FactorStore;

fn varint(mut v: u64, out: &mut Vec<u8>) {
    while v >= 0x80 {
        out.push((v as u8) | 0x80);
        v >>= 7;
    }
    out.push(v as u8);
}

/// Sorted delta varints of each ring (band minus inner band).
fn rings_delta(r: &pb::IsochroneResponse, compact: bool) -> Vec<u8> {
    let mut out = Vec::new();
    let mut inner: std::collections::HashSet<u64> = Default::default();
    for c in &r.contours {
        let mut ring: Vec<u64> = c
            .h3_cells
            .iter()
            .copied()
            .filter(|x| !inner.contains(x))
            .collect();
        inner.extend(c.h3_cells.iter().copied());
        if compact {
            let mut cells: Vec<h3o::CellIndex> = ring
                .iter()
                .map(|&x| h3o::CellIndex::try_from(x).unwrap())
                .collect();
            h3o::CellIndex::compact(&mut cells).unwrap();
            ring = cells.into_iter().map(u64::from).collect();
        }
        ring.sort_unstable();
        varint(ring.len() as u64, &mut out);
        let mut prev = 0u64;
        for x in ring {
            varint(x - prev, &mut out);
            prev = x;
        }
    }
    out
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cfg = ServerConfig::load(std::path::Path::new(&args[1])).unwrap();
    let centers: Vec<(f64, f64)> = std::fs::read_to_string(&args[2])
        .unwrap()
        .lines()
        .skip(1)
        .filter_map(|l| {
            let f: Vec<&str> = l.split(',').collect();
            Some((f.first()?.parse().ok()?, f.get(1)?.parse().ok()?))
        })
        .take(args.get(3).map(|s| s.parse().unwrap()).unwrap_or(100))
        .collect();
    let g = Arc::new(Graph::open(&cfg.graph).unwrap());
    let engine = Engine::new(
        g,
        Arc::new(FactorStore::open(cfg.factors.as_deref())),
        cfg.clone(),
    );
    let cases: &[(&str, pb::Mode, &[u32], pb::GeometryFormat, bool)] = &[
        (
            "car 10/20/30 h3 peak",
            pb::Mode::Car,
            &[600, 1200, 1800],
            pb::GeometryFormat::H3,
            true,
        ),
        (
            "car 10/20/30 h3 free",
            pb::Mode::Car,
            &[600, 1200, 1800],
            pb::GeometryFormat::H3,
            false,
        ),
        (
            "moto 10/20/30 h3 peak",
            pb::Mode::Motorbike,
            &[600, 1200, 1800],
            pb::GeometryFormat::H3,
            true,
        ),
        (
            "car 30/60 h3 peak",
            pb::Mode::Car,
            &[1800, 3600],
            pb::GeometryFormat::H3,
            true,
        ),
        (
            "car 10/20/30 geojson",
            pb::Mode::Car,
            &[600, 1200, 1800],
            pb::GeometryFormat::Geojson,
            true,
        ),
    ];
    println!(
        "{:<24} {:>9} {:>9} {:>9} {:>9} {:>9} {:>8} {:>8}",
        "case", "proto", "zstd3", "rings", "rings+cmp", "r+c+zstd", "enc us", "dec us"
    );
    for (name, mode, durs, fmt, peak) in cases {
        let (mut a, mut b, mut c, mut d, mut e, mut enc_us, mut dec_us, mut n) =
            (0, 0, 0, 0, 0, 0.0, 0.0, 0);
        for &(lat, lng) in &centers {
            let req = pb::IsochroneRequest {
                center: Some(pb::LatLng { lat, lng }),
                mode: *mode as i32,
                durations_s: durs.to_vec(),
                format: *fmt as i32,
                time: peak.then(|| pb::TimeSpec {
                    spec: Some(pb::time_spec::Spec::Departure(prost_types::Timestamp {
                        seconds: 1_799_749_800,
                        nanos: 0,
                    })),
                    ..Default::default()
                }),
                ..Default::default()
            };
            let Ok(r) = engine.isochrone(&req, None) else {
                continue;
            };
            n += 1;
            let raw = r.encode_to_vec();
            a += raw.len();
            b += zstd::bulk::compress(&raw, 3).unwrap().len();
            if *fmt == pb::GeometryFormat::H3 {
                c += rings_delta(&r, false).len();
                let t = Instant::now();
                let rc = rings_delta(&r, true);
                let z = zstd::bulk::compress(&rc, 3).unwrap();
                enc_us += t.elapsed().as_secs_f64() * 1e6;
                d += rc.len();
                e += z.len();
                // decode cost: decompress + uncompact every ring
                let t = Instant::now();
                let back = zstd::bulk::decompress(&z, 1 << 26).unwrap();
                let _ = back.len();
                let mut cells: Vec<h3o::CellIndex> = r
                    .contours
                    .last()
                    .unwrap()
                    .h3_cells
                    .iter()
                    .map(|&x| h3o::CellIndex::try_from(x).unwrap())
                    .collect();
                h3o::CellIndex::compact(&mut cells).unwrap();
                let res = h3o::CellIndex::try_from(r.contours[0].h3_cells[0])
                    .unwrap()
                    .resolution();
                let un: Vec<_> = h3o::CellIndex::uncompact(cells, res).collect();
                std::hint::black_box(un);
                dec_us += t.elapsed().as_secs_f64() * 1e6;
            }
        }
        let k = |x: usize| x as f64 / n as f64 / 1024.0;
        println!(
            "{name:<24} {:>8.1}K {:>8.1}K {:>8.1}K {:>8.1}K {:>8.1}K {:>8.0} {:>8.0}",
            k(a),
            k(b),
            k(c),
            k(d),
            k(e),
            enc_us / n as f64,
            dec_us / n as f64
        );
    }
}
