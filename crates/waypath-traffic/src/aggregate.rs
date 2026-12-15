//! Observations + links -> per-road speed factors for one graph, and a factor
//! table refit from them.
//!
//! For each observation row:
//!
//! - its links are placed on the graph ([`OsmIndex::resolve`]);
//! - the segment factor is `Waypath free-flow seconds per metre over the
//!   matched roads / observed seconds per metre`, so a length difference
//!   between the provider's segment and the matched roads does not bias it;
//! - every edge it covers gets that factor, weighted by
//!   `samples x share of the edge covered x hours of the slot covered`.
//!
//! Per edge and slot the factors are combined as a weighted harmonic mean,
//! which is the same as averaging travel times rather than speeds. Edges whose
//! covered share is below `min_edge_coverage`, or with less evidence than
//! `min_samples`, keep no value.

use crate::links::{Confidence, Link, OsmIndex, Placed};
use crate::matcher::SegKey;
use crate::obs::{Observation, Vehicle};
use std::collections::{BTreeMap, HashMap};
use waypath_core::graph::EdgeId;
use waypath_core::{DayType, Graph, Mode, RoadClass, Slot, ZoneType};
use waypath_speeds::road_speeds::{
    decode, encode, EdgeFactors, SourceInfo, MAX_FACTOR, MIN_FACTOR,
};
use waypath_speeds::FactorRow;

#[derive(Clone, Debug)]
pub struct AggregateConfig {
    /// Use low-confidence matches too.
    pub include_low_confidence: bool,
    /// Share of an edge that matched segments must cover before it gets a value.
    pub min_edge_coverage: f64,
    /// Samples a row counts for when it has none.
    pub default_samples: f64,
    /// Least samples behind an edge-slot value (summed over the rows that
    /// cover it).
    pub min_samples: f64,
    /// Edges a factor-table cell needs to be marked high-confidence.
    pub min_edges_per_cell: usize,
    /// Fill each road's unsampled slots from its sampled ones
    /// ([`fill_slots`]). For sources that sample a few slots per week.
    pub fill_slots: bool,
}

impl Default for AggregateConfig {
    fn default() -> Self {
        AggregateConfig {
            include_low_confidence: false,
            min_edge_coverage: 0.5,
            default_samples: 1.0,
            min_samples: 1.0,
            min_edges_per_cell: 10,
            fill_slots: false,
        }
    }
}

#[derive(Debug, Default, serde::Serialize)]
pub struct AggregateReport {
    pub rows: usize,
    pub rows_used: usize,
    pub rows_unlinked: usize,
    pub rows_low_confidence_skipped: usize,
    pub rows_unresolved: usize,
    pub edges_with_car: usize,
    pub edges_with_motorbike: usize,
    pub edges_below_coverage: usize,
    pub values_clamped: usize,
    /// Slot values filled by interpolation (`fill_slots`).
    pub values_filled: usize,
    pub factor_cells: usize,
}

/// Start and end minute of a slot within its day.
fn slot_window(index: u8) -> (u16, u16) {
    if index == 0 {
        (0, 300)
    } else {
        let s = (index as u16 + 4) * 60;
        (s, s + 60)
    }
}

/// Hours of each slot an observation's window covers, summed over its days.
fn slot_hours(o: &Observation) -> Vec<(Slot, f64)> {
    let mut acc = [0.0f64; Slot::COUNT];
    for day in 0..7u32 {
        if o.days & (1 << day) == 0 {
            continue;
        }
        let dt = DayType::from_weekday(day);
        for i in 0..Slot::PER_DAY as u8 {
            let (s, e) = slot_window(i);
            let ov = o.end_min.min(e) as f64 - o.start_min.max(s) as f64;
            if ov > 0.0 {
                acc[Slot::new(dt, i).unwrap().ordinal()] += ov / 60.0;
            }
        }
    }
    DayType::ALL
        .iter()
        .flat_map(|&d| (0..Slot::PER_DAY as u8).map(move |i| Slot::new(d, i).unwrap()))
        .filter(|s| acc[s.ordinal()] > 0.0)
        .map(|s| (s, acc[s.ordinal()]))
        .collect()
}

#[derive(Default, Clone, Copy)]
struct Acc {
    /// Weight: samples x covered share of the edge x hours of the slot.
    w: f64,
    w_over_f: f64,
    /// Samples, unweighted (for the evidence threshold).
    samples: f64,
}

pub struct Output {
    pub rows: BTreeMap<EdgeId, EdgeFactors>,
    pub factor_rows: Vec<FactorRow>,
    pub sources: Vec<SourceInfo>,
    pub report: AggregateReport,
}

fn free_flow_s(g: &Graph, mode: Mode, placed: &[Placed]) -> (f64, f64) {
    let (mut t, mut len) = (0.0, 0.0);
    for p in placed {
        let r = g.edge(p.edge);
        let kmh = match mode {
            Mode::Motorbike => r.moto_kmh,
            _ => r.car_kmh,
        } as f64;
        let l = r.length_m as f64 * (p.to - p.from).max(0.0);
        len += l;
        t += l / (kmh.max(1.0) / 3.6);
    }
    (t, len)
}

pub fn aggregate(
    g: &Graph,
    osm: &OsmIndex,
    obs: &[Observation],
    links: &[Link],
    cfg: &AggregateConfig,
) -> Output {
    let mut rep = AggregateReport {
        rows: obs.len(),
        ..Default::default()
    };
    let mut by_key: HashMap<SegKey, Vec<&Link>> = HashMap::new();
    for l in links {
        by_key.entry(l.key()).or_default().push(l);
    }
    // Placement of each segment direction, resolved once.
    // (pieces, confidence, mode the match followed)
    type Placement = (Vec<Placed>, Confidence, Mode);
    let mut placed: HashMap<SegKey, Option<Placement>> = HashMap::new();
    for (k, ls) in &by_key {
        let mut ls = ls.clone();
        ls.sort_by_key(|l| l.seq);
        let conf = if ls.iter().any(|l| l.confidence == Confidence::Low) {
            Confidence::Low
        } else {
            Confidence::High
        };
        let mut v = Vec::new();
        let mut ok = true;
        for l in &ls {
            match osm.resolve(g, l) {
                Some(p) => v.extend(p),
                None => {
                    ok = false;
                    break;
                }
            }
        }
        let mode = ls.first().map_or(Mode::Car, |l| l.mode);
        placed.insert(k.clone(), ok.then_some((v, conf, mode)));
    }

    // Covered share of every edge, over distinct segment directions.
    let mut coverage: HashMap<EdgeId, f64> = HashMap::new();
    for (v, conf, _) in placed.values().flatten() {
        if *conf == Confidence::Low && !cfg.include_low_confidence {
            continue;
        }
        for p in v {
            *coverage.entry(p.edge).or_default() += (p.to - p.from).max(0.0);
        }
    }

    let mut car: HashMap<EdgeId, [Acc; Slot::COUNT]> = HashMap::new();
    let mut moto: HashMap<EdgeId, [Acc; Slot::COUNT]> = HashMap::new();
    let mut sources: Vec<SourceInfo> = Vec::new();
    for o in obs {
        let hours = slot_hours(o);
        let Some(obs_t) = o.observed_time_s() else {
            continue;
        };
        let obs_spm = obs_t / o.length().max(1e-6);
        let mut used = false;
        for &d in o.direction.split() {
            let key = (o.source.clone(), o.release.clone(), o.segment_id.clone(), d);
            let Some(entry) = placed.get(&key) else {
                rep.rows_unlinked += 1;
                continue;
            };
            let Some((v, conf, link_mode)) = entry else {
                rep.rows_unresolved += 1;
                continue;
            };
            if *conf == Confidence::Low && !cfg.include_low_confidence {
                rep.rows_low_confidence_skipped += 1;
                continue;
            }
            // Mixed traffic matched on roads closed to cars counts as motorbike data.
            let mode = if o.vehicle == Vehicle::Motorbike || *link_mode == Mode::Motorbike {
                Mode::Motorbike
            } else {
                Mode::Car
            };
            let (ff_t, len) = free_flow_s(g, mode, v);
            if len <= 0.0 {
                continue;
            }
            let factor = (ff_t / len) / obs_spm;
            let samples = o.samples.map(f64::from).unwrap_or(cfg.default_samples);
            let target = if mode == Mode::Motorbike {
                &mut moto
            } else {
                &mut car
            };
            for p in v {
                let cov = (p.to - p.from).max(0.0);
                let a = target
                    .entry(p.edge)
                    .or_insert([Acc::default(); Slot::COUNT]);
                for (s, h) in &hours {
                    let w = samples * cov * h;
                    let c = &mut a[s.ordinal()];
                    c.w += w;
                    c.w_over_f += w / factor;
                    c.samples += samples;
                }
            }
            used = true;
        }
        if used {
            rep.rows_used += 1;
            let si = SourceInfo {
                source: o.source.clone(),
                release: o.release.clone(),
                licence: o.licence.clone(),
            };
            if !sources.contains(&si) {
                sources.push(si);
            }
        }
    }

    let mut rows: BTreeMap<EdgeId, EdgeFactors> = BTreeMap::new();
    let mut clamped = 0usize;
    let mut below = 0usize;
    let mut filled = 0usize;
    let mut fill = |src: &HashMap<EdgeId, [Acc; Slot::COUNT]>, is_moto: bool, n: &mut usize| {
        for (e, accs) in src {
            if coverage.get(e).copied().unwrap_or(0.0) < cfg.min_edge_coverage {
                below += 1;
                continue;
            }
            let mut any = false;
            let mut vals = [0u8; Slot::COUNT];
            for (i, a) in accs.iter().enumerate() {
                if a.samples < cfg.min_samples || a.w <= 0.0 || a.w_over_f <= 0.0 {
                    continue;
                }
                let f = a.w / a.w_over_f;
                if !(MIN_FACTOR..=MAX_FACTOR).contains(&f) {
                    clamped += 1;
                }
                vals[i] = encode(f);
                any = true;
            }
            if any {
                *n += 1;
                let r = rows.entry(*e).or_default();
                if is_moto {
                    r.moto = vals;
                } else {
                    r.car = vals;
                }
            }
        }
    };
    let (mut nc, mut nm) = (0, 0);
    fill(&car, false, &mut nc);
    fill(&moto, true, &mut nm);
    rep.edges_with_car = nc;
    rep.edges_with_motorbike = nm;
    rep.edges_below_coverage = below;
    rep.values_clamped = clamped;
    if cfg.fill_slots {
        for moto in [false, true] {
            let pick = |f: &EdgeFactors| if moto { f.moto } else { f.car };
            let sampled: BTreeMap<EdgeId, [u8; Slot::COUNT]> = rows
                .iter()
                .map(|(e, f)| (*e, pick(f)))
                .filter(|(_, v)| v.iter().any(|&x| x != 0))
                .collect();
            let curves = Curves::new(g, &sampled);
            for (e, f) in rows.iter_mut() {
                let r = g.edge(*e);
                let v = if moto { &mut f.moto } else { &mut f.car };
                if v.iter().all(|&x| x == 0) {
                    continue;
                }
                if let Some(c) = curves.for_edge(r.zone(), r.road_class()) {
                    filled += fill_road(v, c);
                }
            }
        }
    }
    rep.values_filled = filled;

    let factor_rows = refit_factor_table(g, &rows, cfg.min_edges_per_cell);
    rep.factor_cells = factor_rows.len();
    Output {
        rows,
        factor_rows,
        sources,
        report: rep,
    }
}

/// Hour of a slot's middle (the night slot 00-05 counts as 02:30).
fn slot_hour(index: usize) -> f64 {
    if index == 0 {
        2.5
    } else {
        index as f64 + 4.5
    }
}

/// Fills the empty slots (`None`) of a weekly curve and returns how many
/// it filled. Within a day type: linear between sampled slots by hour, the
/// nearest sampled value beyond them. A day type with no sample takes
/// another's whole curve: Fri and Mon-Thu from each other, Sat and Sun
/// from each other, then Mon-Thu, Fri.
pub fn fill_curve(vals: &mut [Option<f64>; Slot::COUNT]) -> usize {
    let per = Slot::PER_DAY;
    let mut filled = 0;
    let mut has = [false; DayType::COUNT];
    for (d, h) in has.iter_mut().enumerate() {
        let day = &mut vals[d * per..(d + 1) * per];
        let pts: Vec<(f64, f64)> = (0..per)
            .filter_map(|i| day[i].map(|v| (slot_hour(i), v)))
            .collect();
        if pts.is_empty() {
            continue;
        }
        *h = true;
        for (i, v) in day.iter_mut().enumerate() {
            if v.is_some() {
                continue;
            }
            let x = slot_hour(i);
            *v = Some(match pts.iter().position(|p| p.0 > x) {
                Some(0) => pts[0].1,
                None => pts[pts.len() - 1].1,
                Some(k) => {
                    let (a, b) = (pts[k - 1], pts[k]);
                    a.1 + (b.1 - a.1) * (x - a.0) / (b.0 - a.0)
                }
            });
            filled += 1;
        }
    }
    const BORROW: [[DayType; 3]; DayType::COUNT] = [
        [DayType::Fri, DayType::Sat, DayType::Sun],
        [DayType::MonThu, DayType::Sat, DayType::Sun],
        [DayType::Sun, DayType::MonThu, DayType::Fri],
        [DayType::Sat, DayType::MonThu, DayType::Fri],
    ];
    for d in 0..DayType::COUNT {
        if has[d] {
            continue;
        }
        if let Some(&src) = BORROW[d].iter().find(|s| has[**s as usize]) {
            let s0 = src as usize * per;
            for i in 0..per {
                vals[d * per + i] = vals[s0 + i];
            }
            filled += per;
        }
    }
    filled
}

/// [`fill_curve`] on encoded factors (0 = empty).
pub fn fill_slots(vals: &mut [u8; Slot::COUNT]) -> usize {
    let mut c: [Option<f64>; Slot::COUNT] = [None; Slot::COUNT];
    for (o, &v) in c.iter_mut().zip(vals.iter()) {
        *o = (v != 0).then(|| decode(v));
    }
    let n = fill_curve(&mut c);
    for (v, o) in vals.iter_mut().zip(c) {
        if *v == 0 {
            if let Some(f) = o {
                *v = encode(f);
            }
        }
    }
    n
}

/// Typical weekly curves of the sampled roads, per (zone, class), per
/// class over all zones, and over everything: length-weighted harmonic
/// means of the sampled values, empty slots filled with [`fill_curve`].
struct Curves {
    by_cell: HashMap<(ZoneType, RoadClass), [f64; Slot::COUNT]>,
    by_class: HashMap<RoadClass, [f64; Slot::COUNT]>,
    all: Option<[f64; Slot::COUNT]>,
}

impl Curves {
    fn new(g: &Graph, rows: &BTreeMap<EdgeId, [u8; Slot::COUNT]>) -> Curves {
        type Sums = [(f64, f64); Slot::COUNT];
        let mut cell: HashMap<(ZoneType, RoadClass), Sums> = HashMap::new();
        let mut class: HashMap<RoadClass, Sums> = HashMap::new();
        let mut all: Sums = [(0.0, 0.0); Slot::COUNT];
        for (e, vals) in rows {
            let r = g.edge(*e);
            let l = r.length_m as f64;
            let c = cell
                .entry((r.zone(), r.road_class()))
                .or_insert([(0.0, 0.0); Slot::COUNT]);
            let k = class
                .entry(r.road_class())
                .or_insert([(0.0, 0.0); Slot::COUNT]);
            for (i, &v) in vals.iter().enumerate() {
                if v == 0 {
                    continue;
                }
                let f = decode(v);
                for s in [&mut c[i], &mut k[i], &mut all[i]] {
                    s.0 += l;
                    s.1 += l / f;
                }
            }
        }
        let finish = |s: &Sums| -> Option<[f64; Slot::COUNT]> {
            let mut c: [Option<f64>; Slot::COUNT] = [None; Slot::COUNT];
            for (o, (l, lf)) in c.iter_mut().zip(s) {
                *o = (*lf > 0.0).then(|| l / lf);
            }
            if c.iter().all(Option::is_none) {
                return None;
            }
            fill_curve(&mut c);
            // Day types nobody sampled stay empty: hold 1.0 there.
            Some(c.map(|v| v.unwrap_or(1.0)))
        };
        Curves {
            by_cell: cell
                .iter()
                .filter_map(|(k, s)| Some((*k, finish(s)?)))
                .collect(),
            by_class: class
                .iter()
                .filter_map(|(k, s)| Some((*k, finish(s)?)))
                .collect(),
            all: finish(&all),
        }
    }

    fn for_edge(&self, zone: ZoneType, class: RoadClass) -> Option<&[f64; Slot::COUNT]> {
        self.by_cell
            .get(&(zone, class))
            .or_else(|| self.by_class.get(&class))
            .or(self.all.as_ref())
    }
}

/// Fills a road's empty slots from its sampled ones, keeping the shape of
/// the typical curve: the road's ratio to the curve is interpolated
/// ([`fill_curve`]) and multiplied back. A road sampled only at night then
/// still slows at the peak like the roads around it.
fn fill_road(vals: &mut [u8; Slot::COUNT], curve: &[f64; Slot::COUNT]) -> usize {
    let mut ratio: [Option<f64>; Slot::COUNT] = [None; Slot::COUNT];
    for i in 0..Slot::COUNT {
        if vals[i] != 0 && curve[i] > 0.0 {
            ratio[i] = Some(decode(vals[i]) / curve[i]);
        }
    }
    let n = fill_curve(&mut ratio);
    for i in 0..Slot::COUNT {
        if vals[i] == 0 {
            if let Some(r) = ratio[i] {
                vals[i] = encode(r * curve[i]);
            }
        }
    }
    n
}

/// Zone x class x slot factors from the per-edge car factors (length-weighted
/// harmonic mean), plus all-zone (`*`) rows per class and slot. Cells with
/// fewer than `min_edges` edges are kept but marked low-confidence, so the
/// server falls back to a parent cell for them.
pub fn refit_factor_table(
    g: &Graph,
    rows: &BTreeMap<EdgeId, EdgeFactors>,
    min_edges: usize,
) -> Vec<FactorRow> {
    type Cell = (Option<ZoneType>, RoadClass, usize);
    let mut acc: BTreeMap<Cell, (f64, f64, i64)> = BTreeMap::new();
    for (e, f) in rows {
        let r = g.edge(*e);
        let l = r.length_m as f64;
        for (i, &v) in f.car.iter().enumerate() {
            if v == 0 {
                continue;
            }
            let fac = decode(v);
            for zone in [Some(r.zone()), None] {
                let c = acc.entry((zone, r.road_class(), i)).or_default();
                c.0 += l;
                c.1 += l / fac;
                c.2 += 1;
            }
        }
    }
    let slots: Vec<Slot> = DayType::ALL
        .iter()
        .flat_map(|&d| (0..Slot::PER_DAY as u8).map(move |i| Slot::new(d, i).unwrap()))
        .collect();
    acc.into_iter()
        .map(|((zone, class, i), (l, lf, n))| FactorRow {
            zone,
            class,
            slot: slots[i],
            factor: (l / lf).clamp(0.05, 2.0),
            n_obs: Some(n),
            high_confidence: n as usize >= min_edges,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::obs::Dir;

    #[test]
    fn fill_slots_interpolates_within_a_day_and_borrows_across_days() {
        let mut v = [0u8; Slot::COUNT];
        let at = |d: DayType, i: u8| Slot::new(d, i).unwrap().ordinal();
        v[at(DayType::MonThu, 0)] = encode(1.0); // 02:30
        v[at(DayType::MonThu, 13)] = encode(0.5); // 17:30
        v[at(DayType::Sat, 7)] = encode(0.8);
        let n = fill_slots(&mut v);
        // Mon-Thu 18 empty + Fri 20 borrowed + Sat 19 + Sun 20 borrowed.
        assert_eq!(n, 18 + 20 + 19 + 20);
        assert!(v.iter().all(|&x| x != 0));
        // 05:30 (index 1) lies 3/15 of the way from 02:30 to 17:30.
        let f = decode(v[at(DayType::MonThu, 1)]);
        assert!((f - (1.0 - 0.5 * 3.0 / 15.0)).abs() < 0.02, "{f}");
        // After the last sample: held.
        assert!((decode(v[at(DayType::MonThu, 19)]) - 0.5).abs() < 0.02);
        // Fri copies Mon-Thu, Sun copies Sat.
        assert_eq!(v[at(DayType::Fri, 13)], v[at(DayType::MonThu, 13)]);
        assert_eq!(v[at(DayType::Sun, 3)], v[at(DayType::Sat, 3)]);
    }

    #[test]
    fn slot_hours_split_by_slot_and_day() {
        let o = Observation {
            source: "s".into(),
            release: "r".into(),
            licence: "l".into(),
            segment_id: "x".into(),
            direction: Dir::Forward,
            geometry: vec![],
            osm_way_ids: vec![],
            road_class: None,
            days: 0b1_0001, // Mon + Fri
            start_min: 4 * 60 + 30,
            end_min: 6 * 60,
            date_from: None,
            date_to: None,
            vehicle: Vehicle::All,
            travel_time_s: Some(1.0),
            speed_kmh: None,
            free_flow_kmh: None,
            samples: None,
            length_m: None,
        };
        let h = slot_hours(&o);
        let get = |d, i| {
            h.iter()
                .find(|(s, _)| *s == Slot::new(d, i).unwrap())
                .map(|x| x.1)
        };
        assert_eq!(get(DayType::MonThu, 0), Some(0.5));
        assert_eq!(get(DayType::MonThu, 1), Some(1.0));
        assert_eq!(get(DayType::Fri, 0), Some(0.5));
        assert_eq!(get(DayType::Fri, 1), Some(1.0));
        assert_eq!(h.len(), 4);
    }
}
