//! A small synthetic street grid and an in-process server on it, for tests
//! in this crate and in tools built on the API (the viewer's case runner).
//!
//! 10x10 grid, rows numbered from the north, about 110 m apart, metro_core,
//! local roads at 30 km/h:
//! - Row 5 is a narrow gang: motorbike, cycle and walk only.
//! - Column 3 is one-way southbound for cars and motorbikes.
//! - Row 9 is a toll road: car only, 80 km/h.

use crate::config::{IsochroneConfig, Limits, ServerConfig};
use crate::engine::Engine;
use crate::service::WaypathService;
use std::path::Path;
use std::sync::Arc;
use waypath_core::types::{RoadClass, ZoneType, ACCESS_ALL};
use waypath_core::{Graph, GraphBuilder, LatLng, Mode, RoadSpec};
use waypath_proto::v1::waypath_server::WaypathServer;
use waypath_speeds::{FactorStore, SpeedConfig};

pub const N: usize = 10;
const D: f64 = 0.001;

/// Grid node at row `r`, column `c`.
pub fn at(r: usize, c: usize) -> LatLng {
    LatLng::new(-6.2 - r as f64 * D, 106.8 + c as f64 * D)
}

pub fn graph() -> Graph {
    let mut b = GraphBuilder::new();
    for r in 0..N {
        for c in 0..N {
            b.add_node(at(r, c));
        }
    }
    let id = |r: usize, c: usize| (r * N + c) as u32;
    let motor = Mode::Car.bit() | Mode::Motorbike.bit();
    for r in 0..N {
        for c in 0..N {
            for (r2, c2) in [(r, c + 1), (r + 1, c)] {
                if r2 >= N || c2 >= N {
                    continue;
                }
                let mut s = RoadSpec {
                    from: id(r, c),
                    to: id(r2, c2),
                    shape: vec![at(r, c), at(r2, c2)],
                    road_class: RoadClass::Local,
                    zone: ZoneType::MetroCore,
                    access_fwd: ACCESS_ALL,
                    access_bwd: ACCESS_ALL,
                    car_kmh: 30,
                    moto_kmh: 30,
                    width_dm: 50,
                    flags: 0,
                };
                if r == 5 && r2 == 5 {
                    s.access_fwd &= !Mode::Car.bit();
                    s.access_bwd &= !Mode::Car.bit();
                    s.width_dm = 15;
                }
                if c == 3 && c2 == 3 {
                    s.access_bwd &= !motor;
                }
                if r == 9 && r2 == 9 {
                    s.road_class = RoadClass::Toll;
                    s.access_fwd = Mode::Car.bit();
                    s.access_bwd = Mode::Car.bit();
                    s.car_kmh = 80;
                }
                b.add_road(&s);
            }
        }
    }
    b.finish("grid-test").unwrap()
}

/// Free-flow config for a graph file, listening anywhere.
pub fn config(graph: &Path) -> ServerConfig {
    ServerConfig {
        listen: "127.0.0.1:0".into(),
        graph: graph.to_path_buf(),
        factors: None,
        road_speeds: None,
        landmarks: 0,
        factor_poll_secs: 0,
        search_threads: 2,
        limits: Limits::default(),
        speeds: SpeedConfig::default(),
        isochrone: IsochroneConfig {
            cell_m_metro: 25.0,
            ..Default::default()
        },
        jobs: None,
    }
}

/// Writes the grid into `dir`, serves it over gRPC on a free local port
/// (free-flow, no factors) and returns the URL. Needs a tokio runtime.
pub async fn spawn_grid_server(dir: &Path) -> String {
    spawn_grid_server_with(dir, None).await
}

/// As [`spawn_grid_server`], with an optional job queue (Redis).
pub async fn spawn_grid_server_with(dir: &Path, jobs: Option<crate::config::JobsConfig>) -> String {
    let gpath = dir.join("graph.bin");
    graph().write_to(&gpath).unwrap();
    let g = Arc::new(Graph::open(&gpath).unwrap());
    let engine = Arc::new(Engine::new(
        g,
        Arc::new(FactorStore::empty()),
        config(&gpath),
    ));
    let mut service = WaypathService::new(engine, 2);
    if let Some(jc) = jobs {
        let worker = jc.worker;
        let j = crate::jobs::Jobs::connect(jc, 2).await.unwrap();
        service = service.with_jobs(j, worker);
    }
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(WaypathServer::new(service))
            .serve_with_incoming(tokio_stream::wrappers::TcpListenerStream::new(listener)),
    );
    format!("http://{addr}")
}
