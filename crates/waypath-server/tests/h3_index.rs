//! H3 isochrones from the precomputed road index match the sampling path.

use std::collections::HashSet;
use std::sync::Arc;
use waypath_core::Graph;
use waypath_proto::v1 as pb;
use waypath_server::engine::Engine;
use waypath_server::testgrid::{at, config, graph};
use waypath_speeds::FactorStore;

fn engine(dir: &std::path::Path, index: Vec<u8>) -> Engine {
    let gpath = dir.join("graph.bin");
    if !gpath.exists() {
        graph().write_to(&gpath).unwrap();
    }
    let mut cfg = config(&gpath);
    cfg.isochrone.h3_index_resolutions = Some(index);
    Engine::new(
        Arc::new(Graph::open(&gpath).unwrap()),
        Arc::new(FactorStore::empty()),
        cfg,
    )
}

fn cells(e: &Engine, mode: pb::Mode, dir: pb::Direction, res: u32) -> Vec<Vec<u64>> {
    let c = at(4, 3);
    let r = e
        .isochrone(
            &pb::IsochroneRequest {
                center: Some(pb::LatLng {
                    lat: c.lat,
                    lng: c.lng,
                }),
                mode: mode as i32,
                direction: dir as i32,
                durations_s: vec![60, 120, 300],
                format: pb::GeometryFormat::H3 as i32,
                h3_resolution: res,
                ..Default::default()
            },
            None,
        )
        .unwrap();
    r.contours.into_iter().map(|c| c.h3_cells).collect()
}

#[test]
fn indexed_matches_sampled() {
    let dir = tempfile::tempdir().unwrap();
    let fast = engine(dir.path(), vec![9, 10]);
    let slow = engine(dir.path(), vec![]);
    for res in [9, 10] {
        for mode in [pb::Mode::Car, pb::Mode::Walk] {
            for d in [pb::Direction::Outbound, pb::Direction::Inbound] {
                let (a, b) = (cells(&fast, mode, d, res), cells(&slow, mode, d, res));
                for (x, y) in a.iter().zip(&b) {
                    let (sx, sy): (HashSet<_>, HashSet<_>) =
                        (x.iter().collect(), y.iter().collect());
                    let diff = sx.symmetric_difference(&sy).count();
                    assert!(!x.is_empty());
                    assert!(
                        diff as f64 <= 0.05 * x.len().max(y.len()) as f64 + 1.0,
                        "res {res} {mode:?} {d:?}: {} vs {} cells, {diff} differ",
                        x.len(),
                        y.len()
                    );
                }
                for w in a.windows(2) {
                    assert!(w[0].iter().all(|c| w[1].binary_search(c).is_ok()));
                }
            }
        }
    }
}
