//! A minimal Waypath gRPC client: every call a client typically makes.
//! The code shown in docs/guides/grpc-client.md.
//!
//! cargo run --release -p waypath-perf --example client -- [http://127.0.0.1:50051]

use std::time::Duration;
use tonic::Code;
use waypath_proto::v1 as pb;
use waypath_proto::v1::waypath_client::WaypathClient;

fn ll(lat: f64, lng: f64) -> Option<pb::LatLng> {
    Some(pb::LatLng { lat, lng })
}

/// Departure at a local WIB time (UTC+7).
fn depart_wib(y: i32, m: u32, d: u32, h: u32, min: u32) -> Option<pb::TimeSpec> {
    let t = chrono::NaiveDate::from_ymd_opt(y, m, d)?
        .and_hms_opt(h, min, 0)?
        .and_local_timezone(chrono::FixedOffset::east_opt(7 * 3600)?)
        .single()?;
    Some(pb::TimeSpec {
        spec: Some(pb::time_spec::Spec::Departure(prost_types::Timestamp {
            seconds: t.timestamp(),
            nanos: 0,
        })),
        require_traffic: false,
    })
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let addr = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "http://127.0.0.1:50051".into());
    let mut client = WaypathClient::connect(addr).await?;

    // 1. Info: versions, traffic availability, limits.
    let info = client.info(pb::InfoRequest {}).await?.into_inner();
    let v = info.versions.unwrap_or_default();
    println!(
        "graph {} · factors {:?} · road speeds {:?} · traffic available: {}",
        v.graph_version, v.factor_version, v.road_speeds_version, info.traffic_available
    );

    // 2. Route: Monas -> Blok M by car, Tuesday 17:30 WIB, up to 3 paths.
    let mut req = tonic::Request::new(pb::RouteRequest {
        origin: ll(-6.1754, 106.8272),
        destination: ll(-6.2443, 106.7985),
        mode: pb::Mode::Car as i32,
        time: depart_wib(2027, 1, 12, 17, 30),
        alternatives: Some(pb::AlternativeOptions {
            max_paths: 3,
            ..Default::default()
        }),
        include_geometry: true,
    });
    req.set_timeout(Duration::from_secs(10)); // a gRPC deadline on every call
    let route = client.route(req).await?.into_inner();
    let traffic = route.traffic.unwrap_or_default();
    println!(
        "route: {} path(s), traffic {:?}",
        route.paths.len(),
        pb::TrafficStatus::try_from(traffic.status).unwrap_or_default()
    );
    for p in &route.paths {
        println!(
            "  #{} {:.1} km, {:.1} min, overlap {:.0}%, polyline6 {} chars",
            p.rank,
            p.distance_m / 1000.0,
            p.duration_s / 60.0,
            p.overlap_with_best * 100.0,
            p.polyline6.len()
        );
    }

    // 3. Isochrone: 10/20/30 minutes by motorbike from Bundaran HI, H3 cells.
    let iso = client
        .isochrone(pb::IsochroneRequest {
            request_id: "hi-moto".into(),
            center: ll(-6.1950, 106.8230),
            mode: pb::Mode::Motorbike as i32,
            durations_s: vec![600, 1200, 1800],
            time: depart_wib(2027, 1, 12, 8, 0),
            format: pb::GeometryFormat::H3 as i32,
            h3_resolution: 9,
            ..Default::default()
        })
        .await?
        .into_inner();
    for c in &iso.contours {
        println!(
            "isochrone {} min: {} H3 cells",
            c.duration_s / 60,
            c.h3_cells.len()
        );
    }

    // 4. Errors are gRPC status codes: a point in the sea has no road.
    let err = client
        .isochrone(pb::IsochroneRequest {
            center: ll(-5.9, 106.9),
            mode: pb::Mode::Car as i32,
            durations_s: vec![600],
            ..Default::default()
        })
        .await
        .unwrap_err();
    println!("in the sea: {:?}: {}", err.code(), err.message());

    // 5. BatchIsochrone: stream requests in, results come back as they finish.
    let centers = [(-6.2, 106.82), (-6.25, 106.85), (-7.25, 112.75)];
    let reqs: Vec<_> = centers
        .iter()
        .enumerate()
        .map(|(i, &(lat, lng))| pb::IsochroneRequest {
            request_id: format!("batch-{i}"),
            center: ll(lat, lng),
            mode: pb::Mode::Car as i32,
            durations_s: vec![900],
            ..Default::default()
        })
        .collect();
    let mut stream = client
        .batch_isochrone(tokio_stream::iter(reqs))
        .await?
        .into_inner();
    while let Some(item) = stream.message().await? {
        match item.error {
            Some(e) => println!("batch {}: error {}", item.request_id, e.message),
            None => println!(
                "batch {}: {} cells",
                item.request_id,
                item.contours.first().map_or(0, |c| c.h3_cells.len())
            ),
        }
    }

    // 6. Job queue (servers with [jobs]): submit, then watch until done.
    // x-client-id names the calling application; clients take turns.
    let mut sub = tonic::Request::new(pb::SubmitIsochroneRequest {
        requests: vec![pb::IsochroneRequest {
            request_id: "queued-1".into(),
            center: ll(-6.2297, 106.8295),
            mode: pb::Mode::Car as i32,
            durations_s: vec![600, 1200],
            ..Default::default()
        }],
    });
    sub.metadata_mut()
        .insert("x-client-id", "example-app".parse().unwrap());
    let sub = client.submit_isochrone(sub).await;
    match sub {
        Err(s) if s.code() == Code::Unimplemented => {
            println!("job queue: not enabled on this server")
        }
        Err(s) => return Err(s.into()),
        Ok(r) => {
            let t = &r.into_inner().tickets[0];
            if let Some(e) = &t.error {
                println!("job refused: {}", e.message); // RESOURCE_EXHAUSTED: retry later
            } else {
                println!(
                    "job {}: position {}, about {} s",
                    t.job_id, t.position, t.estimated_wait_s
                );
                let mut watch = client
                    .watch_job(pb::GetJobRequest {
                        job_id: t.job_id.clone(),
                    })
                    .await?
                    .into_inner();
                while let Some(st) = watch.message().await? {
                    let state = pb::JobState::try_from(st.state).unwrap_or_default();
                    println!("  {state:?}, position {}", st.position);
                    if let Some(res) = st.result {
                        println!("  done: {} contours", res.contours.len());
                    }
                }
            }
        }
    }
    Ok(())
}
