//! Sends a few real requests to a running server and prints a summary.
//! Usage: cargo run --release -p waypath-server --example probe -- http://127.0.0.1:50051

use std::time::Instant;
use waypath_proto::v1 as pb;
use waypath_proto::v1::waypath_client::WaypathClient;

fn ll(lat: f64, lng: f64) -> Option<pb::LatLng> {
    Some(pb::LatLng { lat, lng })
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let addr = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "http://127.0.0.1:50051".into());
    let mut c = WaypathClient::connect(addr).await?;
    let info = c.info(pb::InfoRequest {}).await?.into_inner();
    println!(
        "graph {} traffic={} status='{}'",
        info.versions.unwrap().graph_version,
        info.traffic_available,
        info.factor_status
    );

    let trips = [
        ("Monas -> Blok M", (-6.1754, 106.8272), (-6.2443, 106.7982)),
        (
            "Tanah Abang -> Kemayoran (gang-dense)",
            (-6.1857, 106.8106),
            (-6.1622, 106.8457),
        ),
        (
            "Jakarta -> Bandung",
            (-6.2088, 106.8456),
            (-6.9175, 107.6191),
        ),
        (
            "Surabaya -> Malang",
            (-7.2575, 112.7521),
            (-7.9666, 112.6326),
        ),
    ];
    for (name, a, b) in trips {
        for mode in [pb::Mode::Car, pb::Mode::Motorbike] {
            let t = Instant::now();
            let r = c
                .route(pb::RouteRequest {
                    origin: ll(a.0, a.1),
                    destination: ll(b.0, b.1),
                    mode: mode as i32,
                    time: None,
                    alternatives: Some(pb::AlternativeOptions {
                        max_paths: 3,
                        ..Default::default()
                    }),
                    include_geometry: true,
                })
                .await;
            match r {
                Ok(r) => {
                    let r = r.into_inner();
                    let paths: Vec<String> = r
                        .paths
                        .iter()
                        .map(|p| {
                            let top: Vec<String> = p
                                .road_class_shares
                                .iter()
                                .filter(|s| s.share > 0.05)
                                .map(|s| format!("{} {:.0}%", s.road_class, s.share * 100.0))
                                .collect();
                            format!(
                                "#{} {:.1} km {:.0} min ovl {:.2} [{}]",
                                p.rank,
                                p.distance_m / 1000.0,
                                p.duration_s / 60.0,
                                p.overlap_with_best,
                                top.join(", ")
                            )
                        })
                        .collect();
                    println!(
                        "{name} {:?} ({} ms):\n    {}",
                        mode,
                        t.elapsed().as_millis(),
                        paths.join("\n    ")
                    );
                }
                Err(e) => println!("{name} {:?}: {} {}", mode, e.code(), e.message()),
            }
        }
    }

    for (mode, dir, secs) in [
        (
            pb::Mode::Car,
            pb::Direction::Outbound,
            vec![600, 1200, 1800],
        ),
        (pb::Mode::Car, pb::Direction::Inbound, vec![600, 1200, 1800]),
        (
            pb::Mode::Motorbike,
            pb::Direction::Outbound,
            vec![600, 1200, 1800],
        ),
        (pb::Mode::Walk, pb::Direction::Outbound, vec![900]),
    ] {
        for format in [pb::GeometryFormat::H3, pb::GeometryFormat::Geojson] {
            let t = Instant::now();
            let r = c
                .isochrone(pb::IsochroneRequest {
                    request_id: "monas".into(),
                    center: ll(-6.1754, 106.8272),
                    mode: mode as i32,
                    direction: dir as i32,
                    durations_s: secs.clone(),
                    time: None,
                    format: format as i32,
                    h3_resolution: 9,
                    simplify_tolerance_m: 0.0,
                })
                .await?
                .into_inner();
            let sizes: Vec<String> = r
                .contours
                .iter()
                .map(|k| {
                    if format == pb::GeometryFormat::H3 {
                        format!("{}s:{} cells", k.duration_s, k.h3_cells.len())
                    } else {
                        format!("{}s:{} bytes", k.duration_s, k.geometry.len())
                    }
                })
                .collect();
            println!(
                "isochrone Monas {:?} {:?} {:?} ({} ms): {}",
                mode,
                dir,
                format,
                t.elapsed().as_millis(),
                sizes.join(", ")
            );
        }
    }
    Ok(())
}
