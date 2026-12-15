//! Per-mode travel time: `length / speed`, with traffic for car and
//! motorbike. For each edge the speed factor comes from, in order: a
//! per-road speed for the slot ([`RoadSpeeds`]), the zone x class x slot
//! factor table ([`FactorTable`]), then free-flow.

use crate::factors::{FactorSource, FactorTable};
use crate::road_speeds::RoadSpeeds;
use chrono::{DateTime, Datelike, FixedOffset, TimeZone, Timelike};
use serde::Deserialize;
use std::collections::HashMap;
use waypath_core::graph::{EdgeId, EdgeRecord};
use waypath_core::search::{TimeSource, Weighting};
use waypath_core::{DayType, Graph, Mode, RoadClass, Slot, ZoneType};

/// Speed settings that are not baked into the graph.
#[derive(Clone, Debug, Deserialize)]
#[serde(default)]
pub struct SpeedConfig {
    pub walk_kmh: f64,
    pub cycle_kmh: f64,
    /// Motorbike sensitivity `a` in `1 - a * (1 - car_factor)`.
    pub motorbike_sensitivity: f64,
    /// Walking speed for the off-road leg to and from the road.
    pub offroad_kmh: f64,
}

impl Default for SpeedConfig {
    fn default() -> Self {
        SpeedConfig {
            walk_kmh: 4.4,
            cycle_kmh: 13.0,
            motorbike_sensitivity: 0.6,
            offroad_kmh: 4.4,
        }
    }
}

/// Highest speed-up over the graph's fastest free-flow speed any edge may
/// get; the A* straight-line bound relies on it.
pub const MAX_CAP_FACTOR: f64 = 1.2;

/// Upper bounds used by the A* heuristic.
#[derive(Clone, Copy, Debug)]
pub struct SpeedBounds {
    pub car_kmh: f64,
    pub moto_kmh: f64,
    pub max_factor: f64,
}

impl SpeedBounds {
    pub fn from_graph(g: &Graph) -> Self {
        let (mut car, mut moto) = (1u8, 1u8);
        for e in g.edges() {
            car = car.max(e.car_kmh);
            moto = moto.max(e.moto_kmh);
        }
        SpeedBounds {
            car_kmh: car as f64,
            moto_kmh: moto as f64,
            max_factor: MAX_CAP_FACTOR,
        }
    }
}

/// WIB, UTC+7.
pub fn wib() -> FixedOffset {
    FixedOffset::east_opt(7 * 3600).expect("valid offset")
}

/// The weekly slot for an instant, in local WIB time.
pub fn slot_at<Tz: TimeZone>(t: &DateTime<Tz>) -> Slot {
    let local = t.with_timezone(&wib());
    Slot::from_local(local.weekday().num_days_from_monday(), local.hour())
}

/// How traffic is applied for one request.
#[derive(Clone, Copy, Debug)]
pub enum TrafficMode<'a> {
    /// Free-flow on purpose (requested, or walk/cycle).
    FreeFlow,
    /// Traffic wanted but neither a factor table nor road speeds loaded.
    NoData,
    /// Traffic for a slot, from whatever is loaded.
    Slot {
        factors: Option<&'a FactorTable>,
        roads: Option<&'a RoadSpeeds>,
        slot: Slot,
    },
}

/// The weighting used by searches.
pub struct TravelTime<'a> {
    pub mode: Mode,
    pub cfg: &'a SpeedConfig,
    pub bounds: SpeedBounds,
    pub traffic: TrafficMode<'a>,
}

impl TravelTime<'_> {
    /// Car factor to motorbike factor: `1 - a * (1 - f)`.
    #[inline]
    fn moto_from_car(&self, car: f64) -> f64 {
        1.0 - self.cfg.motorbike_sensitivity * (1.0 - car)
    }

    #[inline]
    fn factor(&self, e: EdgeId, rec: &EdgeRecord) -> (f64, TimeSource) {
        let TrafficMode::Slot {
            factors,
            roads,
            slot,
        } = self.traffic
        else {
            return match self.traffic {
                TrafficMode::NoData if self.mode.is_motorized() => (1.0, TimeSource::Fallback),
                _ => (1.0, TimeSource::Constant),
            };
        };
        if !self.mode.is_motorized() {
            return (1.0, TimeSource::Constant);
        }
        let moto = self.mode == Mode::Motorbike;
        if let Some(r) = roads {
            if moto {
                if let Some(f) = r.moto(e, slot) {
                    return (f as f64, TimeSource::RoadSpeed);
                }
            }
            if let Some(f) = r.car(e, slot) {
                let f = f as f64;
                return (
                    if moto { self.moto_from_car(f) } else { f },
                    TimeSource::RoadSpeed,
                );
            }
        }
        match factors {
            Some(t) => {
                let r = t.lookup(rec.zone(), rec.road_class(), slot);
                if r.source == FactorSource::Missing {
                    return (1.0, TimeSource::Fallback);
                }
                let car = r.factor as f64;
                (
                    if moto { self.moto_from_car(car) } else { car },
                    TimeSource::Factor,
                )
            }
            None => (1.0, TimeSource::Fallback),
        }
    }

    /// Speed with a factor, capped at the mode's fastest free-flow speed x
    /// `max_factor` so the A* straight-line bound holds (per-road speeds may
    /// store speed-ups up to 2.55x).
    fn capped_kmh(&self, rec: &EdgeRecord, factor: f64) -> f64 {
        let (base, mode_max) = match self.mode {
            Mode::Walk => return self.cfg.walk_kmh,
            Mode::Cycle => return self.cfg.cycle_kmh,
            Mode::Motorbike => (rec.moto_kmh as f64, self.bounds.moto_kmh),
            Mode::Car => (rec.car_kmh as f64, self.bounds.car_kmh),
        };
        (base * factor).min(mode_max * self.bounds.max_factor)
    }

    fn speed_kmh(&self, e: EdgeId, rec: &EdgeRecord) -> f64 {
        if !self.mode.is_motorized() {
            return self.capped_kmh(rec, 1.0);
        }
        self.capped_kmh(rec, self.factor(e, rec).0)
    }
}

impl Weighting for TravelTime<'_> {
    fn mode(&self) -> Mode {
        self.mode
    }

    #[inline]
    fn edge_time(&self, e: EdgeId, rec: &EdgeRecord) -> f32 {
        if !rec.allows(self.mode) {
            return f32::INFINITY;
        }
        let kmh = self.speed_kmh(e, rec);
        if kmh <= 0.0 {
            return f32::INFINITY;
        }
        (rec.length_m as f64 / (kmh / 3.6)) as f32
    }

    fn max_speed_mps(&self) -> f64 {
        let f = match self.traffic {
            TrafficMode::Slot { .. } => self.bounds.max_factor.max(1.0),
            _ => 1.0,
        };
        let kmh = match self.mode {
            Mode::Walk => self.cfg.walk_kmh,
            Mode::Cycle => self.cfg.cycle_kmh,
            Mode::Motorbike => self.bounds.moto_kmh * f,
            Mode::Car => self.bounds.car_kmh * f,
        };
        kmh / 3.6
    }

    fn time_source(&self, e: EdgeId, rec: &EdgeRecord) -> TimeSource {
        self.factor(e, rec).1
    }
}

/// The fastest speed each edge can get, for the given modes, from one set of
/// traffic data, over every slot and at free-flow: what
/// [`TravelTime::edge_time`] never undercuts for these data and modes. The
/// landmark metric for ALT.
pub struct SpeedCeiling<'a> {
    modes: Vec<Mode>,
    cfg: &'a SpeedConfig,
    bounds: SpeedBounds,
    factors: Option<&'a FactorTable>,
    roads: Option<&'a RoadSpeeds>,
    /// Highest table factor per (zone, class), car and motorbike, at least 1.
    table_max: HashMap<(ZoneType, RoadClass), (f64, f64)>,
}

fn all_slots() -> impl Iterator<Item = Slot> {
    DayType::ALL
        .into_iter()
        .flat_map(|d| (0..Slot::PER_DAY as u8).filter_map(move |i| Slot::new(d, i)))
}

impl<'a> SpeedCeiling<'a> {
    pub fn new(
        modes: &[Mode],
        cfg: &'a SpeedConfig,
        bounds: SpeedBounds,
        factors: Option<&'a FactorTable>,
        roads: Option<&'a RoadSpeeds>,
    ) -> Self {
        let mut table_max = HashMap::new();
        for z in ZoneType::ALL {
            for c in RoadClass::ALL {
                let (mut car, mut moto) = (1.0f64, 1.0f64);
                if let Some(t) = factors {
                    let tt = TravelTime {
                        mode: Mode::Car,
                        cfg,
                        bounds,
                        traffic: TrafficMode::FreeFlow,
                    };
                    for s in all_slots() {
                        let r = t.lookup(z, c, s);
                        if r.source != FactorSource::Missing {
                            car = car.max(r.factor as f64);
                            moto = moto.max(tt.moto_from_car(r.factor as f64));
                        }
                    }
                }
                table_max.insert((z, c), (car, moto));
            }
        }
        SpeedCeiling {
            modes: modes.iter().copied().filter(|m| m.is_motorized()).collect(),
            cfg,
            bounds,
            factors,
            roads,
            table_max,
        }
    }

    /// Fastest speed on edge `e` over the modes (0 when none may use it).
    pub fn kmh(&self, e: EdgeId, rec: &EdgeRecord) -> f64 {
        let mut best = 0.0f64;
        for &mode in &self.modes {
            if !rec.allows(mode) {
                continue;
            }
            let free = TravelTime {
                mode,
                cfg: self.cfg,
                bounds: self.bounds,
                traffic: TrafficMode::FreeFlow,
            };
            let (tc, tm) = self.table_max[&(rec.zone(), rec.road_class())];
            let mut f: f64 = if mode == Mode::Car { tc } else { tm };
            if let Some(r) = self.roads.filter(|r| r.has(e)) {
                // This road's own values override the table, slot by slot.
                f = 1.0;
                for slot in all_slots() {
                    let t = TravelTime {
                        mode,
                        cfg: self.cfg,
                        bounds: self.bounds,
                        traffic: TrafficMode::Slot {
                            factors: self.factors,
                            roads: Some(r),
                            slot,
                        },
                    };
                    f = f.max(t.factor(e, rec).0);
                }
            }
            best = best.max(free.capped_kmh(rec, f));
        }
        best
    }

    /// Lower bound on any time over the edge for the modes, seconds.
    pub fn lower_bound_s(&self, e: EdgeId, rec: &EdgeRecord) -> f32 {
        let v = self.kmh(e, rec);
        if v <= 0.0 {
            f32::INFINITY
        } else {
            (rec.length_m as f64 / (v / 3.6)) as f32
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::factors::FactorRow;
    use chrono::Utc;
    use waypath_core::{DayType, RoadClass, ZoneType};

    #[test]
    fn slot_in_wib() {
        // 2026-12-11 is a Friday. 01:30 UTC = 08:30 WIB -> slot 4.
        let t = Utc.with_ymd_and_hms(2026, 12, 11, 1, 30, 0).unwrap();
        assert_eq!(
            slot_at(&t),
            Slot {
                day_type: DayType::Fri,
                index: 4
            }
        );
        // Thursday 20:00 UTC = Friday 03:00 WIB -> slot 0 of Friday.
        let t = Utc.with_ymd_and_hms(2026, 12, 10, 20, 0, 0).unwrap();
        assert_eq!(
            slot_at(&t),
            Slot {
                day_type: DayType::Fri,
                index: 0
            }
        );
    }

    #[test]
    fn car_and_motorbike_factors() {
        let slot = Slot {
            day_type: DayType::MonThu,
            index: 4,
        };
        let table = FactorTable::from_rows(
            "v",
            &[FactorRow {
                zone: Some(ZoneType::MetroCore),
                class: RoadClass::Arterial,
                slot,
                factor: 0.5,
                n_obs: None,
                high_confidence: true,
            }],
        )
        .unwrap();
        let cfg = SpeedConfig::default();
        let bounds = SpeedBounds {
            car_kmh: 100.0,
            moto_kmh: 80.0,
            max_factor: 1.2,
        };
        let rec = EdgeRecord {
            length_m: 1000.0,
            road_class: RoadClass::Arterial as u8,
            zone: ZoneType::MetroCore as u8,
            access: 0b1111,
            car_kmh: 36,
            moto_kmh: 36,
            ..Default::default()
        };
        let car = TravelTime {
            mode: Mode::Car,
            cfg: &cfg,
            bounds,
            traffic: TrafficMode::Slot {
                factors: Some(&table),
                roads: None,
                slot,
            },
        };
        assert!((car.edge_time(0, &rec) - 200.0).abs() < 1e-3); // 1 km at 18 km/h
        let moto = TravelTime {
            mode: Mode::Motorbike,
            cfg: &cfg,
            bounds,
            traffic: TrafficMode::Slot {
                factors: Some(&table),
                roads: None,
                slot,
            },
        };
        // factor 1 - 0.6 * 0.5 = 0.7 -> 25.2 km/h
        assert!((moto.edge_time(0, &rec) - 1000.0 / (25.2 / 3.6)).abs() < 1e-2);
        let free = TravelTime {
            mode: Mode::Car,
            cfg: &cfg,
            bounds,
            traffic: TrafficMode::FreeFlow,
        };
        assert!((free.edge_time(0, &rec) - 100.0).abs() < 1e-3);
        let walk = TravelTime {
            mode: Mode::Walk,
            cfg: &cfg,
            bounds,
            traffic: TrafficMode::Slot {
                factors: Some(&table),
                roads: None,
                slot,
            },
        };
        assert!((walk.edge_time(0, &rec) as f64 - 1000.0 / (cfg.walk_kmh / 3.6)).abs() < 1e-2);
        // Other class: missing -> fallback flagged.
        let toll = EdgeRecord {
            road_class: RoadClass::Toll as u8,
            ..rec
        };
        assert_eq!(car.time_source(0, &toll), TimeSource::Fallback);
        assert_eq!(car.time_source(0, &rec), TimeSource::Factor);
    }
}
