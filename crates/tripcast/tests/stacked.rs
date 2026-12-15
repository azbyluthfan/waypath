//! A toll road 4 m from an arterial (as an elevated road above one), joined
//! by ramps near both ends; the arterial bends away once. A piece of route
//! where they run together cannot tell the two apart; the whole route, or the
//! piece started where the previous one ended, can.

use std::sync::Arc;
use tripcast::decompose::{decompose, Context};
use waypath_core::types::*;
use waypath_core::{GraphBuilder, LatLng, Mode, RoadSpec};
use waypath_speeds::SpeedConfig;
use waypath_traffic::links::{Confidence, OsmIndex};
use waypath_traffic::matcher::{MatchConfig, Matcher};

const K: f64 = 1.0 / 110_574.0;

fn p(x_m: f64, y_m: f64) -> LatLng {
    LatLng::new(
        -6.2 + y_m * K,
        106.8 + x_m / (111_320.0 * 6.2f64.to_radians().cos()),
    )
}

#[test]
fn stacked_roads_need_continuity() {
    let mut b = GraphBuilder::new();
    // Arterial at y = 0 from x = 0 to 6000, nodes every 500 m; toll at
    // y = 4 from x = 500 to 5500; ramps at both ends.
    let art: Vec<_> = (0..=12)
        .map(|i| b.add_node(p(i as f64 * 500.0, 0.0)))
        .collect();
    let toll: Vec<_> = (1..=11)
        .map(|i| b.add_node(p(i as f64 * 500.0 + 30.0, 4.0)))
        .collect();
    let bend = b.add_node(p(1750.0, -80.0));
    // A gang west of the arterial, closed to cars (too narrow).
    let gang = b.add_node(p(-400.0, 0.0));
    b.add_road(&RoadSpec {
        from: gang,
        to: art[0],
        shape: vec![p(-400.0, 0.0), p(0.0, 0.0)],
        road_class: RoadClass::Local,
        zone: ZoneType::MetroCore,
        access_fwd: Mode::Motorbike.bit(),
        access_bwd: Mode::Motorbike.bit(),
        car_kmh: 20,
        moto_kmh: 20,
        width_dm: 20,
        flags: 0,
    });
    let mut road = |a: u32, z: u32, pa: LatLng, pz: LatLng, class: RoadClass, kmh: u8| {
        b.add_road(&RoadSpec {
            from: a,
            to: z,
            shape: vec![pa, pz],
            road_class: class,
            zone: ZoneType::MetroCore,
            access_fwd: ACCESS_MOTORIZED,
            access_bwd: ACCESS_MOTORIZED,
            car_kmh: kmh,
            moto_kmh: kmh,
            width_dm: 70,
            flags: 0,
        });
    };
    // The arterial bends 80 m away between x = 1500 and 2000; elsewhere it
    // runs right under the toll road.
    for i in 0..12 {
        if i == 3 {
            road(
                art[3],
                bend,
                p(1500.0, 0.0),
                p(1750.0, -80.0),
                RoadClass::Arterial,
                40,
            );
            road(
                bend,
                art[4],
                p(1750.0, -80.0),
                p(2000.0, 0.0),
                RoadClass::Arterial,
                40,
            );
            continue;
        }
        road(
            art[i],
            art[i + 1],
            p(i as f64 * 500.0, 0.0),
            p((i + 1) as f64 * 500.0, 0.0),
            RoadClass::Arterial,
            40,
        );
    }
    for i in 0..10 {
        let (x0, x1) = ((i + 1) as f64 * 500.0 + 30.0, (i + 2) as f64 * 500.0 + 30.0);
        road(
            toll[i],
            toll[i + 1],
            p(x0, 4.0),
            p(x1, 4.0),
            RoadClass::Toll,
            80,
        );
    }
    road(
        art[1],
        toll[0],
        p(500.0, 0.0),
        p(530.0, 4.0),
        RoadClass::Toll,
        60,
    );
    road(
        toll[10],
        art[11],
        p(5530.0, 4.0),
        p(5500.0, 0.0),
        RoadClass::Toll,
        60,
    );
    let g = Arc::new(b.finish("stacked").unwrap());
    let ctx = Context::new(g.clone(), SpeedConfig::default());
    let osm = OsmIndex::new(vec![]);
    let m = Matcher {
        graph: &g,
        snap: &ctx.snap,
        osm: &osm,
        cfg: MatchConfig::default(),
    };

    // A whole route over the toll road: the arterial leaves the corridor at
    // its bend, so the route is unambiguous.
    let route: Vec<LatLng> = std::iter::once(p(100.0, 0.0))
        .chain(std::iter::once(p(500.0, 0.0)))
        .chain((0..=10).map(|i| p(i as f64 * 500.0 + 530.0, 4.0)))
        .chain([p(5500.0, 0.0), p(5900.0, 0.0)])
        .collect();
    let (_, conf) = m.match_line(&route, waypath_core::Mode::Car).unwrap();
    assert_eq!(conf, Confidence::High);
    let d = decompose(&ctx, &route, 200.0);
    assert!((d.matched_m - d.line_m).abs() < 1e-6);
    let toll_m: f64 = d
        .cells
        .iter()
        .filter(|c| c.class == RoadClass::Toll)
        .map(|c| c.length_m)
        .sum();
    assert!(toll_m > 5000.0, "{:?}", d.cells);

    // A piece in the middle, on its own: ambiguous.
    let mid: Vec<LatLng> = (6..=10).map(|i| p(i as f64 * 500.0 + 30.0, 4.0)).collect();
    let free = m.match_line(&mid, waypath_core::Mode::Car);
    assert!(
        !matches!(free, Ok((_, Confidence::High))),
        "{:?}",
        free.map(|x| x.1)
    );

    // Starting on the toll edge where the previous piece ended: resolved.
    let toll_edge = (0..g.num_edges() as u32)
        .find(|&e| {
            let r = g.edge(e);
            r.road_class() == RoadClass::Toll && r.tail == toll[4] && r.head == toll[5]
        })
        .unwrap();
    let (path, conf) = m
        .match_line_from(&mid, waypath_core::Mode::Car, Some((toll_edge, 1.0)))
        .unwrap();
    assert_eq!(conf, Confidence::High);
    assert!(path
        .edges
        .iter()
        .all(|&e| g.edge(e).road_class() == RoadClass::Toll));

    // A provider that drives a car down the gang first: the whole route
    // fails; the longest run after the gang still matches, toll included.
    let via_gang: Vec<LatLng> = std::iter::once(p(-380.0, 0.0))
        .chain(route.iter().copied())
        .collect();
    assert!(m.match_line(&via_gang, waypath_core::Mode::Car).is_err());
    let d = decompose(&ctx, &via_gang, 200.0);
    assert!(
        d.matched_m > 0.9 * d.line_m,
        "{} of {}",
        d.matched_m,
        d.line_m
    );
    let toll_m: f64 = d
        .cells
        .iter()
        .filter(|c| c.class == RoadClass::Toll)
        .map(|c| c.length_m)
        .sum();
    assert!(toll_m > 5000.0, "{:?}", d.cells);
}
