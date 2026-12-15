//! OD sampler (design A5, A6 [2]).
//!
//! For each origin zone type and length stratum, `counts` pairs:
//! 1. Origin: a random point on a car road (not `minor`) of that zone type,
//!    chosen with probability proportional to road length (road density).
//! 2. Destination: at a random bearing, at a straight-line distance aimed at
//!    the stratum's band (band / `detour`), snapped to a car road.
//! 3. Kept if our free-flow car route length falls inside the band;
//!    otherwise another destination is tried (up to `max_tries`).
//!
//! Each pair has its own seed derived from (seed, zone, stratum, index), so a
//! sample repeats exactly and does not depend on thread scheduling.

use rayon::prelude::*;
use std::collections::BTreeMap;
use waypath_core::geo::haversine_m;
use waypath_core::graph::NONE;
use waypath_core::search::{shortest_path, Endpoint, Weighting};
use waypath_core::snap::{Snap, SnapIndex};
use waypath_core::{Graph, LatLng, Mode, RoadClass, ZoneType};
use waypath_speeds::{SpeedBounds, SpeedConfig, TrafficMode, TravelTime};

use crate::config::{SampleConfig, Stratum};
use crate::provider::rand_free::Rng;
use crate::provider::with_workspace;
use crate::store::Pair;

#[derive(Debug, Default, serde::Serialize)]
pub struct SampleReport {
    /// Pairs wanted and found per origin zone and stratum.
    pub wanted: BTreeMap<String, u32>,
    pub found: BTreeMap<String, u32>,
    /// Kilometres of free-flow route per zone type and road class over all
    /// pairs: how well each factor cell is covered.
    pub km_by_cell: BTreeMap<String, f64>,
}

fn in_areas(p: LatLng, areas: &[[f64; 4]]) -> bool {
    areas.is_empty()
        || areas
            .iter()
            .any(|a| p.lng >= a[0] && p.lat >= a[1] && p.lng <= a[2] && p.lat <= a[3])
}

/// Point at fraction `f` of a geometry.
fn point_on(g: &Graph, gid: u32, f: f64) -> LatLng {
    let pts: Vec<LatLng> = g.geom_points(gid).iter().map(|c| c.to_latlng()).collect();
    let total: f64 = pts.windows(2).map(|w| haversine_m(w[0], w[1])).sum();
    let mut d = f * total;
    for w in pts.windows(2) {
        let l = haversine_m(w[0], w[1]);
        if d <= l && l > 0.0 {
            return waypath_core::geo::lerp(w[0], w[1], d / l);
        }
        d -= l;
    }
    *pts.last().expect("geometry has points")
}

/// Car roads (not minor) of one zone type, with cumulative length.
struct Origins {
    geoms: Vec<u32>,
    cum: Vec<f64>,
}

impl Origins {
    fn pick(&self, rng: &mut Rng) -> Option<u32> {
        let total = *self.cum.last()?;
        let x = rng.f64() * total;
        let i = self
            .cum
            .partition_point(|&c| c <= x)
            .min(self.geoms.len() - 1);
        Some(self.geoms[i])
    }
}

/// Zone and length of a geometry if a car may use it in some direction and
/// it is not a minor road. A direction with no edge is `NONE`.
fn usable(g: &Graph, gid: u32) -> Option<(ZoneType, f64)> {
    let edges: Vec<u32> = g
        .geom_edges(gid)
        .into_iter()
        .filter(|&e| e != NONE)
        .collect();
    let first = g.edge(*edges.first()?);
    if !edges.iter().any(|&e| g.edge(e).allows(Mode::Car)) || first.road_class() == RoadClass::Minor
    {
        return None;
    }
    Some((first.zone(), first.length_m as f64))
}

pub fn sample(
    g: &Graph,
    snap: &SnapIndex,
    speeds: &SpeedConfig,
    cfg: &SampleConfig,
) -> (Vec<Pair>, SampleReport) {
    let mut origins: BTreeMap<ZoneType, Origins> = BTreeMap::new();
    for gid in 0..g.num_geoms() as u32 {
        let Some((zone, len)) = usable(g, gid) else {
            continue;
        };
        if !cfg.areas.is_empty() && !in_areas(point_on(g, gid, 0.5), &cfg.areas) {
            continue;
        }
        let o = origins.entry(zone).or_insert(Origins {
            geoms: Vec::new(),
            cum: Vec::new(),
        });
        let prev = o.cum.last().copied().unwrap_or(0.0);
        o.geoms.push(gid);
        o.cum.push(prev + len);
    }

    let mut tasks: Vec<(ZoneType, &Stratum, u32)> = Vec::new();
    let mut report = SampleReport::default();
    for (zone, per) in &cfg.counts {
        let zone: ZoneType = zone.parse().expect("validated");
        for s in &cfg.strata {
            let n = per.get(&s.name).copied().unwrap_or(0);
            if n > 0 {
                report.wanted.insert(format!("{zone}/{}", s.name), n);
            }
            for k in 0..n {
                tasks.push((zone, s, k));
            }
        }
    }

    let bounds = SpeedBounds::from_graph(g);
    let ff = TravelTime {
        mode: Mode::Car,
        cfg: speeds,
        bounds,
        traffic: TrafficMode::FreeFlow,
    };
    let found: Vec<Option<(Pair, CellKm)>> = tasks
        .par_iter()
        .enumerate()
        .map(|(id, &(zone, stratum, k))| {
            let o = origins.get(&zone)?;
            let seed = cfg.seed
                ^ (zone as u64).wrapping_mul(0x100_0000_01B3)
                ^ hash_str(&stratum.name).rotate_left(13)
                ^ (k as u64).wrapping_mul(0x9E37_79B9);
            let mut rng = Rng::new(seed);
            for _ in 0..cfg.max_tries {
                if let Some(found) = try_pair(g, snap, &ff, cfg, o, stratum, &mut rng) {
                    let (origin, dest, dest_zone, km, min, cells) = found;
                    return Some((
                        Pair {
                            pair_id: id as u32,
                            stratum: stratum.name.clone(),
                            origin,
                            destination: dest,
                            origin_zone: zone,
                            dest_zone,
                            route_km: km,
                            free_flow_min: min,
                            sample_seed: seed,
                            graph_version: g.version().to_string(),
                        },
                        cells,
                    ));
                }
            }
            None
        })
        .collect();

    let mut pairs = Vec::new();
    for (p, cells) in found.into_iter().flatten() {
        *report
            .found
            .entry(format!("{}/{}", p.origin_zone, p.stratum))
            .or_default() += 1;
        for ((z, c), km) in cells {
            *report.km_by_cell.entry(format!("{z}/{c}")).or_default() += km;
        }
        pairs.push(p);
    }
    (pairs, report)
}

/// Route kilometres per (zone type, road class).
type CellKm = Vec<((ZoneType, RoadClass), f64)>;

type Found = (LatLng, LatLng, ZoneType, f64, f64, CellKm);

fn try_pair(
    g: &Graph,
    snap: &SnapIndex,
    ff: &TravelTime,
    cfg: &SampleConfig,
    origins: &Origins,
    stratum: &Stratum,
    rng: &mut Rng,
) -> Option<Found> {
    let gid = origins.pick(rng)?;
    let origin = point_on(g, gid, rng.f64());
    let bearing = rng.f64() * std::f64::consts::TAU;
    let km = (stratum.min_km + rng.f64() * (stratum.max_km - stratum.min_km)) / cfg.detour;
    let dlat = km * 1000.0 * bearing.cos() / 110_574.0;
    let dlng = km * 1000.0 * bearing.sin() / (111_320.0 * origin.lat.to_radians().cos());
    let target = LatLng::new(origin.lat + dlat, origin.lng + dlng);
    if !in_areas(target, &cfg.areas) {
        return None;
    }
    let snap_car = |p: LatLng| -> Option<Snap> {
        let s = snap.snap(g, p, Mode::Car, 500.0)?;
        usable(g, s.geom)?;
        Some(s)
    };
    let (so, sd) = (snap_car(origin)?, snap_car(target)?);
    let end = |s: &Snap| Endpoint {
        edges: s.edges(g, Mode::Car),
        offroad_s: 0.0,
        point: s.point,
    };
    let path = with_workspace(g.num_edges(), |ws| {
        shortest_path(g, ff, ws, &end(&so), &end(&sd), &Default::default(), None)
    })
    .ok()??;
    let (mut len, mut secs) = (0.0, 0.0);
    let mut cells: BTreeMap<(ZoneType, RoadClass), f64> = BTreeMap::new();
    for (e, a, b) in path.pieces() {
        let r = g.edge(e);
        let f = (b - a).max(0.0);
        len += r.length_m as f64 * f;
        secs += ff.edge_time(e, r) as f64 * f;
        *cells.entry((r.zone(), r.road_class())).or_default() += r.length_m as f64 * f / 1000.0;
    }
    let route_km = len / 1000.0;
    if !(stratum.min_km..=stratum.max_km).contains(&route_km) {
        return None;
    }
    let (dest_zone, _) = usable(g, sd.geom)?;
    Some((
        so.point,
        sd.point,
        dest_zone,
        route_km,
        secs / 60.0,
        cells.into_iter().collect(),
    ))
}

fn hash_str(s: &str) -> u64 {
    s.bytes().fold(0xCBF2_9CE4_8422_2325u64, |h, b| {
        (h ^ b as u64).wrapping_mul(0x100_0000_01B3)
    })
}
