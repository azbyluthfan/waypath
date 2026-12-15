//! End-to-end tests over real gRPC on the synthetic 10x10 street grid of
//! [`waypath_server::testgrid`] (gang in row 5, one-way column 3, toll row 9).

use std::sync::Arc;
use tokio_stream::wrappers::TcpListenerStream;
use tonic::Code;
use waypath_core::types::*;
use waypath_core::{Graph, LatLng};
use waypath_proto::v1 as pb;
use waypath_proto::v1::waypath_client::WaypathClient;
use waypath_proto::v1::waypath_server::WaypathServer;
use waypath_server::engine::Engine;
use waypath_server::service::WaypathService;
use waypath_speeds::factors::{write_parquet, FactorRow};
use waypath_speeds::FactorStore;

use waypath_server::testgrid::{at, config, graph};

struct Fixture {
    _dir: tempfile::TempDir,
    client: WaypathClient<tonic::transport::Channel>,
    engine_no_traffic: Engine,
}

async fn start() -> Fixture {
    let dir = tempfile::tempdir().unwrap();
    let gpath = dir.path().join("graph.bin");
    graph().write_to(&gpath).unwrap();
    let fpath = dir.path().join("factors_test1.parquet");
    // Local roads in metro_core run at half speed on weekday 08:00-09:00 (slot 4).
    let rows = vec![FactorRow {
        zone: Some(ZoneType::MetroCore),
        class: RoadClass::Local,
        slot: Slot {
            day_type: DayType::MonThu,
            index: 4,
        },
        factor: 0.5,
        n_obs: Some(40),
        high_confidence: true,
    }];
    write_parquet(&fpath, "test1", &rows).unwrap();

    let g = Arc::new(Graph::open(&gpath).unwrap());
    let mut cfg = config(&gpath);
    cfg.factors = Some(fpath.clone());
    let store = Arc::new(FactorStore::open(Some(&fpath)));
    let engine = Arc::new(Engine::new(g.clone(), store, cfg.clone()));
    let engine_no_traffic = Engine::new(g, Arc::new(FactorStore::empty()), config(&gpath));

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(WaypathServer::new(WaypathService::new(engine, 2)))
            .serve_with_incoming(TcpListenerStream::new(listener)),
    );
    let client = WaypathClient::connect(format!("http://{addr}"))
        .await
        .unwrap();
    Fixture {
        _dir: dir,
        client,
        engine_no_traffic,
    }
}

fn ll(p: LatLng) -> Option<pb::LatLng> {
    Some(pb::LatLng {
        lat: p.lat,
        lng: p.lng,
    })
}

fn slot_time() -> Option<pb::TimeSpec> {
    Some(pb::TimeSpec {
        spec: Some(pb::time_spec::Spec::Slot(pb::Slot {
            day_type: pb::DayType::MonThu as i32,
            slot_index: 4,
        })),
        require_traffic: false,
    })
}

fn route_req(
    from: LatLng,
    to: LatLng,
    mode: pb::Mode,
    time: Option<pb::TimeSpec>,
) -> pb::RouteRequest {
    pb::RouteRequest {
        origin: ll(from),
        destination: ll(to),
        mode: mode as i32,
        time,
        alternatives: Some(pb::AlternativeOptions {
            max_paths: 3,
            ..Default::default()
        }),
        include_geometry: true,
    }
}

#[tokio::test]
async fn info_reports_versions_and_traffic() {
    let mut f = start().await;
    let info = f
        .client
        .info(pb::InfoRequest {})
        .await
        .unwrap()
        .into_inner();
    let v = info.versions.unwrap();
    assert_eq!(v.graph_version, "grid-test");
    assert_eq!(v.factor_version, "test1");
    assert!(info.traffic_available);
    assert_eq!(info.modes.len(), 4);
}

#[tokio::test]
async fn motorbike_takes_the_gang_car_goes_around() {
    let mut f = start().await;
    let (a, b) = (at(5, 0), at(5, 9));
    let car = f
        .client
        .route(route_req(a, b, pb::Mode::Car, None))
        .await
        .unwrap()
        .into_inner();
    let moto = f
        .client
        .route(route_req(a, b, pb::Mode::Motorbike, None))
        .await
        .unwrap()
        .into_inner();
    let (dc, dm) = (car.paths[0].distance_m, moto.paths[0].distance_m);
    assert!(
        (dm - 9.0 * 110.6).abs() < 20.0,
        "motorbike goes straight through the gang: {dm}"
    );
    assert!(
        dc > dm + 150.0,
        "car must leave the gang row: car {dc} motorbike {dm}"
    );
    assert!(!car.paths[0].polyline6.is_empty());
    assert_eq!(
        car.traffic.unwrap().status,
        pb::TrafficStatus::FreeFlowRequested as i32
    );
}

#[tokio::test]
async fn one_way_column_forces_detour_northbound() {
    let mut f = start().await;
    let south = f
        .client
        .route(route_req(at(1, 3), at(8, 3), pb::Mode::Car, None))
        .await
        .unwrap()
        .into_inner();
    let north = f
        .client
        .route(route_req(at(8, 3), at(1, 3), pb::Mode::Car, None))
        .await
        .unwrap()
        .into_inner();
    assert!(north.paths[0].distance_m > south.paths[0].distance_m + 150.0);
    let walk = f
        .client
        .route(route_req(at(8, 3), at(1, 3), pb::Mode::Walk, None))
        .await
        .unwrap()
        .into_inner();
    assert!(
        (walk.paths[0].distance_m - south.paths[0].distance_m).abs() < 5.0,
        "walking ignores one-way"
    );
}

#[tokio::test]
async fn toll_is_car_only() {
    let mut f = start().await;
    let car = f
        .client
        .route(route_req(at(9, 0), at(9, 9), pb::Mode::Car, None))
        .await
        .unwrap()
        .into_inner();
    let shares = &car.paths[0].road_class_shares;
    assert!(
        shares
            .iter()
            .any(|s| s.road_class == "toll" && s.share > 0.9),
        "{shares:?}"
    );
    let moto = f
        .client
        .route(route_req(at(9, 0), at(9, 9), pb::Mode::Motorbike, None))
        .await
        .unwrap()
        .into_inner();
    assert!(moto.paths[0]
        .road_class_shares
        .iter()
        .all(|s| s.road_class != "toll"));
}

#[tokio::test]
async fn traffic_slows_local_roads_and_reports_status() {
    let mut f = start().await;
    let (a, b) = (at(1, 1), at(4, 7));
    let free = f
        .client
        .route(route_req(a, b, pb::Mode::Car, None))
        .await
        .unwrap()
        .into_inner();
    let peak = f
        .client
        .route(route_req(a, b, pb::Mode::Car, slot_time()))
        .await
        .unwrap()
        .into_inner();
    let ratio = peak.paths[0].duration_s / free.paths[0].duration_s;
    assert!(
        ratio > 1.8 && ratio < 2.05,
        "factor 0.5 on local roads: ratio {ratio}"
    );
    let t = peak.traffic.unwrap();
    assert_eq!(t.status, pb::TrafficStatus::TrafficApplied as i32);
    assert_eq!(t.slot_used.unwrap().slot_index, 4);
    assert_eq!(peak.versions.unwrap().factor_version, "test1");

    // Toll edges have no factor cell: partial.
    let toll = f
        .client
        .route(route_req(at(9, 0), at(9, 9), pb::Mode::Car, slot_time()))
        .await
        .unwrap()
        .into_inner();
    let t = toll.traffic.unwrap();
    assert_eq!(t.status, pb::TrafficStatus::TrafficPartial as i32);
    assert!(t.free_flow_share > 0.5);

    // Motorbike factor: 1 - 0.6 * 0.5 = 0.7.
    let mf = f
        .client
        .route(route_req(a, b, pb::Mode::Motorbike, None))
        .await
        .unwrap()
        .into_inner();
    let mp = f
        .client
        .route(route_req(a, b, pb::Mode::Motorbike, slot_time()))
        .await
        .unwrap()
        .into_inner();
    let ratio = mp.paths[0].duration_s / mf.paths[0].duration_s;
    assert!(ratio > 1.3 && ratio < 1.45, "motorbike ratio {ratio}");

    let walk = f
        .client
        .route(route_req(a, b, pb::Mode::Walk, slot_time()))
        .await
        .unwrap()
        .into_inner();
    assert_eq!(
        walk.traffic.unwrap().status,
        pb::TrafficStatus::TrafficNotApplicable as i32
    );
}

#[tokio::test]
async fn alternatives_are_ranked_and_distinct() {
    let mut f = start().await;
    let r = f
        .client
        .route(route_req(at(0, 0), at(4, 4), pb::Mode::Cycle, None))
        .await
        .unwrap()
        .into_inner();
    assert!(r.paths.len() >= 2);
    for (i, p) in r.paths.iter().enumerate() {
        assert_eq!(p.rank, i as u32 + 1);
        assert!(p.duration_s <= 1.3 * r.paths[0].duration_s + 1e-6);
    }
    assert!(r.paths[1..]
        .iter()
        .all(|p| p.overlap_with_best <= 0.6 + 1e-9));
}

fn iso_req(
    id: &str,
    center: LatLng,
    dir: pb::Direction,
    format: pb::GeometryFormat,
    durations: Vec<u32>,
) -> pb::IsochroneRequest {
    pb::IsochroneRequest {
        request_id: id.into(),
        center: ll(center),
        mode: pb::Mode::Car as i32,
        direction: dir as i32,
        durations_s: durations,
        time: None,
        format: format as i32,
        h3_resolution: 10,
        simplify_tolerance_m: 0.0,
    }
}

#[tokio::test]
async fn isochrones_h3_polygons_inbound_outbound() {
    let mut f = start().await;
    let c = at(4, 3);
    let out = f
        .client
        .isochrone(iso_req(
            "o",
            c,
            pb::Direction::Outbound,
            pb::GeometryFormat::H3,
            vec![120, 60],
        ))
        .await
        .unwrap()
        .into_inner();
    assert_eq!(out.request_id, "o");
    assert_eq!(out.contours.len(), 2);
    assert_eq!(out.contours[0].duration_s, 60, "sorted ascending");
    let (small, big) = (&out.contours[0].h3_cells, &out.contours[1].h3_cells);
    assert!(!small.is_empty() && big.len() > small.len());
    assert!(small.iter().all(|c| big.contains(c)));

    // Two blocks north of the center on the one-way (southbound) column:
    // arriving takes ~27 s straight down; leaving needs a 4-block detour (~53 s).
    let north = at(2, 3);
    let cell = u64::from(
        h3o::LatLng::new(north.lat, north.lng)
            .unwrap()
            .to_cell(h3o::Resolution::Ten),
    );
    let get = |dir| iso_req("d", c, dir, pb::GeometryFormat::H3, vec![35]);
    let inb = f
        .client
        .isochrone(get(pb::Direction::Inbound))
        .await
        .unwrap()
        .into_inner();
    let outb = f
        .client
        .isochrone(get(pb::Direction::Outbound))
        .await
        .unwrap()
        .into_inner();
    assert!(
        inb.contours[0].h3_cells.contains(&cell),
        "inbound reaches the cell"
    );
    assert!(
        !outb.contours[0].h3_cells.contains(&cell),
        "outbound must not"
    );

    let gj = f
        .client
        .isochrone(iso_req(
            "g",
            c,
            pb::Direction::Outbound,
            pb::GeometryFormat::Geojson,
            vec![60],
        ))
        .await
        .unwrap()
        .into_inner();
    let v: serde_json::Value = serde_json::from_slice(&gj.contours[0].geometry).unwrap();
    assert_eq!(v["type"], "MultiPolygon");
    assert!(!v["coordinates"].as_array().unwrap().is_empty());

    let wkb = f
        .client
        .isochrone(iso_req(
            "w",
            c,
            pb::Direction::Outbound,
            pb::GeometryFormat::Wkb,
            vec![60],
        ))
        .await
        .unwrap()
        .into_inner();
    let mp = waypath_geometry::wkb::read_multipolygon(&wkb.contours[0].geometry).unwrap();
    assert!(!mp.0.is_empty());
}

#[tokio::test]
async fn errors_map_to_status_codes() {
    let mut f = start().await;
    let far = LatLng::new(-7.9, 112.6);
    let e = f
        .client
        .route(route_req(far, at(1, 1), pb::Mode::Car, None))
        .await
        .unwrap_err();
    assert_eq!(e.code(), Code::OutOfRange);
    let e = f
        .client
        .route(route_req(at(1, 1), at(2, 2), pb::Mode::Unspecified, None))
        .await
        .unwrap_err();
    assert_eq!(e.code(), Code::InvalidArgument);
    let e = f
        .client
        .isochrone(iso_req(
            "x",
            at(1, 1),
            pb::Direction::Outbound,
            pb::GeometryFormat::H3,
            vec![1, 2, 3, 4, 5, 6, 7],
        ))
        .await
        .unwrap_err();
    assert_eq!(e.code(), Code::ResourceExhausted);
    let e = f
        .client
        .isochrone(iso_req(
            "x",
            at(1, 1),
            pb::Direction::Outbound,
            pb::GeometryFormat::H3,
            vec![99_999],
        ))
        .await
        .unwrap_err();
    assert_eq!(e.code(), Code::ResourceExhausted);
    let e = f
        .client
        .isochrone(iso_req(
            "x",
            at(1, 1),
            pb::Direction::Outbound,
            pb::GeometryFormat::H3,
            vec![],
        ))
        .await
        .unwrap_err();
    assert_eq!(e.code(), Code::InvalidArgument);

    // No traffic table loaded.
    let mut req = route_req(at(1, 1), at(4, 4), pb::Mode::Car, slot_time());
    let r = f.engine_no_traffic.route(&req, None).unwrap();
    assert_eq!(
        r.traffic.unwrap().status,
        pb::TrafficStatus::FreeFlowNoData as i32
    );
    assert_eq!(r.versions.unwrap().factor_version, "");
    req.time.as_mut().unwrap().require_traffic = true;
    assert_eq!(
        f.engine_no_traffic.route(&req, None).unwrap_err().code(),
        Code::FailedPrecondition
    );
}

#[tokio::test]
async fn batch_isochrone_streams_all_items() {
    let mut f = start().await;
    let mut reqs: Vec<pb::IsochroneRequest> = (0..6)
        .map(|i| {
            iso_req(
                &format!("r{i}"),
                at(i + 1, i + 1),
                pb::Direction::Outbound,
                pb::GeometryFormat::H3,
                vec![60],
            )
        })
        .collect();
    reqs[3].durations_s = vec![]; // bad item
    let mut stream = f
        .client
        .batch_isochrone(tokio_stream::iter(reqs))
        .await
        .unwrap()
        .into_inner();
    let mut seen = Vec::new();
    while let Some(item) = stream.message().await.unwrap() {
        if item.request_id == "r3" {
            assert_eq!(item.error.unwrap().code, Code::InvalidArgument as i32);
        } else {
            assert!(item.error.is_none());
            assert!(!item.contours[0].h3_cells.is_empty());
        }
        seen.push(item.request_id);
    }
    seen.sort();
    assert_eq!(seen, vec!["r0", "r1", "r2", "r3", "r4", "r5"]);
}

#[test]
fn per_road_speeds_come_first_and_are_reported() {
    use std::collections::BTreeMap;
    use waypath_speeds::road_speeds::{encode, EdgeFactors};
    use waypath_speeds::RoadSpeeds;

    let dir = tempfile::tempdir().unwrap();
    let gpath = dir.path().join("graph.bin");
    graph().write_to(&gpath).unwrap();
    let g = Arc::new(Graph::open(&gpath).unwrap());
    // Every edge at half speed for cars on weekday slot 4.
    let slot = Slot {
        day_type: DayType::MonThu,
        index: 4,
    };
    let mut rows = BTreeMap::new();
    for e in 0..g.num_edges() as u32 {
        let mut f = EdgeFactors::default();
        f.car[slot.ordinal()] = encode(0.5);
        rows.insert(e, f);
    }
    let rpath = dir.path().join("road_speeds.bin");
    RoadSpeeds::from_rows("rs1", &g, &rows, vec![])
        .write(&rpath)
        .unwrap();

    let mut cfg = config(&gpath);
    cfg.road_speeds = Some(rpath.clone());
    let with = Engine::new(g.clone(), Arc::new(FactorStore::empty()), cfg);
    let without = Engine::new(g.clone(), Arc::new(FactorStore::empty()), config(&gpath));
    let req = route_req(at(1, 1), at(1, 8), pb::Mode::Car, slot_time());
    let a = with.route(&req, None).unwrap();
    let b = without.route(&req, None).unwrap();
    let t = a.traffic.unwrap();
    assert_eq!(t.status, pb::TrafficStatus::TrafficApplied as i32);
    assert!(t.road_speed_share > 0.99, "{t:?}");
    assert_eq!(a.versions.unwrap().road_speeds_version, "rs1");
    let (da, db) = (a.paths[0].duration_s, b.paths[0].duration_s);
    assert!((da / db - 2.0).abs() < 0.05, "{da} vs {db}");
    assert!(with.info().traffic_available);

    // Another slot: no road speeds, no table -> free-flow, reported as such.
    let mut other = req;
    other.time = Some(pb::TimeSpec {
        spec: Some(pb::time_spec::Spec::Slot(pb::Slot {
            day_type: pb::DayType::Sun as i32,
            slot_index: 4,
        })),
        require_traffic: false,
    });
    let c = with.route(&other, None).unwrap().traffic.unwrap();
    assert_eq!(c.status, pb::TrafficStatus::FreeFlowNoData as i32);
    assert_eq!(c.road_speed_share, 0.0);

    // A file built for another graph is refused, and info says why.
    let mut g2 = waypath_core::GraphBuilder::new();
    let n1 = g2.add_node(LatLng::new(0.0, 0.0));
    let n2 = g2.add_node(LatLng::new(0.0, 0.001));
    g2.add_road(&waypath_core::RoadSpec {
        from: n1,
        to: n2,
        shape: vec![LatLng::new(0.0, 0.0), LatLng::new(0.0, 0.001)],
        road_class: RoadClass::Local,
        zone: ZoneType::Rural,
        access_fwd: ACCESS_ALL,
        access_bwd: ACCESS_ALL,
        car_kmh: 30,
        moto_kmh: 30,
        width_dm: 50,
        flags: 0,
    });
    let other_graph = g2.finish("other").unwrap();
    let wrong = dir.path().join("wrong.bin");
    RoadSpeeds::from_rows("rs-other", &other_graph, &BTreeMap::new(), vec![])
        .write(&wrong)
        .unwrap();
    let mut cfg = config(&gpath);
    cfg.road_speeds = Some(wrong);
    let e = Engine::new(g, Arc::new(FactorStore::empty()), cfg);
    assert!(e.road_speeds.is_none());
    let info = e.info();
    assert!(!info.traffic_available);
    assert!(
        info.factor_status.contains("road speeds"),
        "{}",
        info.factor_status
    );
}
