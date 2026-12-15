//! A synthetic city for Tripcast tests: a 31 x 31 street grid, 300 m apart.
//! West half metro_core, east half rural. Every 10th line is arterial, every
//! 5th collector, the rest local; the middle row is a car-only toll road.

#![allow(dead_code)]

use std::sync::Arc;
use waypath_core::types::*;
use waypath_core::{Graph, GraphBuilder, LatLng, RoadSpec};

pub const N: usize = 31;
pub const STEP_M: f64 = 300.0;

pub fn at(r: usize, c: usize) -> LatLng {
    let lat0 = -6.3;
    LatLng::new(
        lat0 + r as f64 * STEP_M / 110_574.0,
        106.7 + c as f64 * STEP_M / (111_320.0 * lat0.to_radians().cos()),
    )
}

fn class_of(line: usize, horizontal: bool) -> RoadClass {
    if horizontal && line == N / 2 {
        RoadClass::Toll
    } else if line.is_multiple_of(10) {
        RoadClass::Arterial
    } else if line.is_multiple_of(5) {
        RoadClass::Collector
    } else {
        RoadClass::Local
    }
}

pub fn grid() -> Arc<Graph> {
    let mut b = GraphBuilder::new();
    let mut ids = vec![vec![0; N]; N];
    for (r, row) in ids.iter_mut().enumerate() {
        for (c, id) in row.iter_mut().enumerate() {
            *id = b.add_node(at(r, c));
        }
    }
    let mut road = |a: (usize, usize), z: (usize, usize), class: RoadClass| {
        let zone = if a.1 + z.1 < N - 1 {
            ZoneType::MetroCore
        } else {
            ZoneType::Rural
        };
        let kmh = match class {
            RoadClass::Toll => 80,
            RoadClass::Arterial => 50,
            RoadClass::Collector => 40,
            _ => 30,
        };
        let access = if class == RoadClass::Toll {
            Mode::Car.bit()
        } else {
            ACCESS_ALL
        };
        b.add_road(&RoadSpec {
            from: ids[a.0][a.1],
            to: ids[z.0][z.1],
            shape: vec![at(a.0, a.1), at(z.0, z.1)],
            road_class: class,
            zone,
            access_fwd: access,
            access_bwd: access,
            car_kmh: kmh,
            moto_kmh: kmh,
            width_dm: 70,
            flags: 0,
        });
    };
    for r in 0..N {
        for c in 0..N {
            if c + 1 < N {
                road((r, c), (r, c + 1), class_of(r, true));
            }
            if r + 1 < N {
                road((r, c), (r + 1, c), class_of(c, false));
            }
        }
    }
    Arc::new(b.finish("grid").unwrap())
}
