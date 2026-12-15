//! Per-road historical speeds from provider route stretches.
//!
//! A provider route with a future departure carries the provider's
//! historical speed along it in stretches (HERE `spans=dynamicSpeedInfo`,
//! about 100 m each; TomTom guidance, between turns). This module:
//!
//! 1. **plans** routes that cover as many distinct metro roads as possible
//!    ([`plan_routes`], greedy on our own free-flow routes);
//! 2. **runs** them at a fixed set of weekly slots ([`default_slots`]),
//!    every request recorded in the usage ledger first ([`run`]);
//! 3. **places** each answer on our roads: the route line is matched with
//!    Tripcast's matcher ([`match_runs`]), and each matched piece takes the
//!    provider's time over the same stretch of line ([`road_observations`]).
//!    Rows are keyed by OSM way part, never by provider geometry;
//! 4. **exports** the rows as traffic-import observations and links
//!    ([`export`]), so `waypath-traffic build-speeds` turns them into
//!    per-road speeds unchanged.
//!
//! Route lines stay in memory: only OSM-keyed rows are written.

use anyhow::{bail, Context as _, Result};
use chrono::{DateTime, Datelike, Duration, FixedOffset, NaiveDate, Utc};
use serde::{Deserialize, Serialize};
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::io::{BufRead, Write};
use std::path::Path;
use std::sync::Arc;
use waypath_core::search::{shortest_path, Endpoint, Weighting};
use waypath_core::{DayType, Graph, LatLng, Mode, RoadClass, Slot, ZoneType};
use waypath_speeds::TravelTime;
use waypath_traffic::links::{Confidence, Link, Method, OsmIndex};
use waypath_traffic::obs::{Dir, Observation, Vehicle};

use crate::decompose::{match_runs, Context};
use crate::provider::rand_free::Rng;
use crate::provider::{cumulative_m, with_workspace, CallError, Provider, RouteResult, Stretch};
use crate::store::Pair;
use crate::usage::{Ledger, Reserve};

// ---------------------------------------------------------------- slots

/// The weekly slots each route is asked at: night, the morning peak,
/// midday, the evening peak and evening on a weekday; the Friday evening
/// peak; Saturday late morning and evening; Sunday evening. Slots in
/// between are interpolated per road (`build-speeds --fill-slots`).
pub fn default_slots() -> Vec<Slot> {
    let s = |d, i| Slot::new(d, i).expect("slot");
    vec![
        s(DayType::MonThu, 0),  // 00-05
        s(DayType::MonThu, 3),  // 07-08
        s(DayType::MonThu, 6),  // 10-11
        s(DayType::MonThu, 9),  // 13-14
        s(DayType::MonThu, 13), // 17-18
        s(DayType::MonThu, 15), // 19-20
        s(DayType::Fri, 13),
        s(DayType::Sat, 7), // 11-12
        s(DayType::Sat, 13),
        s(DayType::Sun, 13),
    ]
}

/// Departure for `slot` in the week starting `monday` (WIB): Tuesday for
/// Mon-Thu, at the slot's midpoint (02:30 for the night slot).
pub fn departure(monday: NaiveDate, slot: Slot) -> Result<DateTime<FixedOffset>> {
    if monday.weekday() != chrono::Weekday::Mon {
        bail!("{monday} is not a Monday");
    }
    let day = match slot.day_type {
        DayType::MonThu => 1,
        DayType::Fri => 4,
        DayType::Sat => 5,
        DayType::Sun => 6,
    };
    let (h, m) = if slot.index == 0 {
        (2, 30)
    } else {
        (slot.index as u32 + 4, 30)
    };
    let date = monday + Duration::days(day);
    let t = date
        .and_hms_opt(h, m, 0)
        .context("time")?
        .and_local_timezone(crate::plan::wib())
        .single()
        .context("WIB time")?;
    Ok(t)
}

/// Slot from its dense index ([`Slot::ordinal`]).
fn slot_of(ordinal: usize) -> Option<Slot> {
    let d = *DayType::ALL.get(ordinal / Slot::PER_DAY)?;
    Slot::new(d, (ordinal % Slot::PER_DAY) as u8)
}

/// Start and end minute of a slot within its day, WIB.
fn slot_window(slot: Slot) -> (u16, u16) {
    if slot.index == 0 {
        (0, 300)
    } else {
        let s = (slot.index as u16 + 4) * 60;
        (s, s + 60)
    }
}

// ---------------------------------------------------------------- planning

#[derive(Clone, Debug)]
pub struct PlanOptions {
    pub zones: Vec<ZoneType>,
    pub routes: usize,
    pub candidates: usize,
    pub min_km: f64,
    pub max_km: f64,
    pub seed: u64,
    /// Routes already sampled: the roads on their free-flow routes count as
    /// covered before the first pick, so new routes go elsewhere.
    pub covered: Vec<Pair>,
    /// Id of the first new pair, so pair (and call) ids do not repeat
    /// earlier runs' when their rows are exported together.
    pub first_pair_id: u32,
}

impl Default for PlanOptions {
    fn default() -> Self {
        PlanOptions {
            zones: vec![ZoneType::MetroCore, ZoneType::MetroPeriphery],
            routes: 280,
            candidates: 3000,
            min_km: 5.0,
            max_km: 20.0,
            seed: 1,
            covered: Vec::new(),
            first_pair_id: 0,
        }
    }
}

#[derive(Debug, Default, Serialize)]
pub struct PlanReport {
    pub candidates_tried: usize,
    pub candidates_routed: usize,
    pub routes: usize,
    /// Distinct road km the chosen routes cover (our free-flow routes; the
    /// provider's will differ somewhat).
    pub covered_km: f64,
    pub covered_km_by_class: Vec<(String, f64)>,
    /// Earlier routes given in `covered`, and the distinct road km they
    /// cover (not counted in `covered_km`).
    pub earlier_routes: usize,
    pub earlier_km: f64,
}

/// Geometries with class-weighted metres, route length (m), time (s).
type RouteGeoms = (Vec<(u32, f64)>, f64, f64);

/// Geometries on the free-flow car route between two endpoints, with
/// class-weighted metres, plus the route's length (m) and time (s).
fn route_geoms(
    ctx: &Context,
    ff: &TravelTime<'_>,
    src: &Endpoint,
    dst: &Endpoint,
) -> Option<RouteGeoms> {
    let g = &*ctx.graph;
    let Ok(Some(path)) = with_workspace(g.num_edges(), |ws| {
        shortest_path(g, ff, ws, src, dst, &Default::default(), None)
    }) else {
        return None;
    };
    let (mut len, mut secs) = (0.0, 0.0);
    let mut geoms: HashMap<u32, f64> = HashMap::new();
    for (e, a, b) in path.pieces() {
        let r = g.edge(e);
        let f = (b - a).max(0.0);
        len += r.length_m as f64 * f;
        secs += ff.edge_time(e, r) as f64 * f;
        *geoms.entry(r.geom_id()).or_default() +=
            r.length_m as f64 * f * class_weight(r.road_class());
    }
    Some((geoms.into_iter().collect(), len, secs))
}

/// How much a road counts towards coverage: the roads traffic changes most
/// count fully; toll roads are few and long, minor roads rarely carry
/// routes.
fn class_weight(c: RoadClass) -> f64 {
    match c {
        RoadClass::Toll => 0.5,
        RoadClass::Arterial | RoadClass::Collector => 1.0,
        RoadClass::Local => 0.7,
        RoadClass::Minor => 0.3,
    }
}

/// Picks `routes` origin-destination pairs whose free-flow car routes
/// together cover the most distinct road (weighted by class), from
/// `candidates` random pairs inside `zones`. Lazy greedy: a candidate's
/// gain only shrinks as others are picked.
pub fn plan_routes(ctx: &Context, o: &PlanOptions) -> (Vec<Pair>, PlanReport) {
    let g = &*ctx.graph;
    let ff = ctx.free_flow();
    let mut rep = PlanReport::default();
    // Car roads in the zones, for picking points.
    let pool: Vec<u32> = (0..g.num_edges() as u32)
        .filter(|&e| {
            let r = g.edge(e);
            r.allows(Mode::Car) && o.zones.contains(&r.zone())
        })
        .collect();
    if pool.is_empty() {
        return (Vec::new(), rep);
    }
    let mut rng = Rng::new(o.seed);
    // (pair, geoms with weighted metres)
    let mut cands: Vec<(Pair, Vec<(u32, f64)>)> = Vec::new();
    let tries = o.candidates * 4;
    while cands.len() < o.candidates && rep.candidates_tried < tries {
        rep.candidates_tried += 1;
        // Origin on a random zone road; destination at a random bearing and
        // straight distance (routes are ~1.3x longer), snapped to a car road
        // in the zones.
        let ea = pool[(rng.u64() % pool.len() as u64) as usize];
        let pa = g.point_on_edge(ea, 0.5);
        let bearing = rng.f64() * std::f64::consts::TAU;
        let km = (o.min_km + rng.f64() * (o.max_km - o.min_km)) / 1.3;
        let target = LatLng::new(
            pa.lat + km * 1000.0 * bearing.cos() / 110_574.0,
            pa.lng + km * 1000.0 * bearing.sin() / (111_320.0 * pa.lat.to_radians().cos()),
        );
        let Some(sb) = ctx.snap.snap(g, target, Mode::Car, 500.0) else {
            continue;
        };
        let eb_edges = sb.edges(g, Mode::Car);
        let Some(&(eb, _)) = eb_edges.first() else {
            continue;
        };
        if !o.zones.contains(&g.edge(eb).zone()) {
            continue;
        }
        let pb = sb.point;
        let src = Endpoint {
            edges: vec![(ea, 0.5)],
            offroad_s: 0.0,
            point: pa,
        };
        let dst = Endpoint {
            edges: eb_edges,
            offroad_s: 0.0,
            point: pb,
        };
        let Some((geoms, len, secs)) = route_geoms(ctx, &ff, &src, &dst) else {
            continue;
        };
        let route_km = len / 1000.0;
        if !(o.min_km..=o.max_km).contains(&route_km) {
            continue;
        }
        rep.candidates_routed += 1;
        cands.push((
            Pair {
                pair_id: 0,
                stratum: "coverage".into(),
                origin: pa,
                destination: pb,
                origin_zone: g.edge(ea).zone(),
                dest_zone: g.edge(eb).zone(),
                route_km,
                free_flow_min: secs / 60.0,
                sample_seed: o.seed,
                graph_version: g.version().to_string(),
            },
            geoms,
        ));
    }

    // Roads on earlier routes start out covered.
    let mut covered: HashSet<u32> = HashSet::new();
    let endpoint = |p: LatLng| -> Option<Endpoint> {
        let s = ctx.snap.snap(g, p, Mode::Car, 500.0)?;
        let edges = s.edges(g, Mode::Car);
        if edges.is_empty() {
            return None;
        }
        Some(Endpoint {
            edges,
            offroad_s: 0.0,
            point: s.point,
        })
    };
    for p in &o.covered {
        let (Some(src), Some(dst)) = (endpoint(p.origin), endpoint(p.destination)) else {
            continue;
        };
        if let Some((gs, _, _)) = route_geoms(ctx, &ff, &src, &dst) {
            rep.earlier_routes += 1;
            covered.extend(gs.into_iter().map(|(gid, _)| gid));
        }
    }
    let earlier = covered.clone();
    let gain = |gs: &[(u32, f64)], covered: &HashSet<u32>| -> f64 {
        gs.iter()
            .filter(|(gid, _)| !covered.contains(gid))
            .map(|(_, m)| m)
            .sum()
    };
    // Max-heap of (gain in mm, candidate index); gains are refreshed lazily.
    let mut heap: BinaryHeap<(u64, usize)> = cands
        .iter()
        .enumerate()
        .map(|(i, (_, gs))| ((gain(gs, &covered) * 1000.0) as u64, i))
        .collect();
    let mut out = Vec::new();
    while out.len() < o.routes {
        let Some((g0, i)) = heap.pop() else { break };
        let now = (gain(&cands[i].1, &covered) * 1000.0) as u64;
        if now < g0 {
            if now > 0 {
                heap.push((now, i));
            }
            continue;
        }
        if now == 0 {
            break;
        }
        for (gid, _) in &cands[i].1 {
            covered.insert(*gid);
        }
        let mut p = cands[i].0.clone();
        p.pair_id = o.first_pair_id + out.len() as u32;
        out.push(p);
    }
    let km = |gid: u32| {
        let es = g.geom_edges(gid);
        let e = if es[0] == waypath_core::graph::NONE {
            es[1]
        } else {
            es[0]
        };
        g.edge(e)
    };
    rep.earlier_km = earlier
        .iter()
        .map(|&gid| km(gid).length_m as f64 / 1000.0)
        .sum();
    let mut by = [0.0f64; RoadClass::COUNT];
    for gid in covered.difference(&earlier) {
        let e = g.geom_edges(*gid)[0];
        let e = if e == waypath_core::graph::NONE {
            g.geom_edges(*gid)[1]
        } else {
            e
        };
        let r = g.edge(e);
        by[r.road_class() as usize] += r.length_m as f64 / 1000.0;
    }
    rep.routes = out.len();
    rep.covered_km = by.iter().sum();
    rep.covered_km_by_class = RoadClass::ALL
        .iter()
        .map(|c| (format!("{c:?}").to_lowercase(), by[*c as usize]))
        .collect();
    (out, rep)
}

// ---------------------------------------------------------------- placing

/// The provider's time over one stretch of OSM way.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RoadObs {
    pub way_id: i64,
    pub way_from: f32,
    pub way_to: f32,
    /// Travel follows the way's node order.
    pub way_forward: bool,
    /// Length on our graph.
    pub length_m: f64,
    pub time_s: f64,
    pub base_time_s: Option<f64>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PlaceStats {
    pub line_m: f64,
    pub matched_m: f64,
    /// Matched metres that also had stretch times.
    pub used_m: f64,
}

/// Runs whose line and path lengths differ by more than this share are
/// skipped: positions along them would not line up.
const MAX_SCALE_ERR: f64 = 0.15;
/// Share of a piece the provider's stretches must cover.
const MIN_PIECE_COVER: f64 = 0.9;

/// Provider time over `[x0, x1)` metres along the line, from the stretches
/// (sorted by `from_m`), as (time, base time if every stretch has one,
/// covered metres).
fn time_over(st: &[Stretch], x0: f64, x1: f64) -> (f64, Option<f64>, f64) {
    let (mut t, mut bt, mut cov) = (0.0, Some(0.0), 0.0);
    let start = st.partition_point(|s| s.to_m <= x0);
    for s in &st[start..] {
        if s.from_m >= x1 {
            break;
        }
        let ov = s.to_m.min(x1) - s.from_m.max(x0);
        let l = s.to_m - s.from_m;
        if ov <= 0.0 || l <= 0.0 {
            continue;
        }
        let k = ov / l;
        t += s.time_s * k;
        bt = match (bt, s.base_time_s) {
            (Some(a), Some(b)) => Some(a + b * k),
            _ => None,
        };
        cov += ov;
    }
    (t, bt, cov)
}

/// Places a provider route's stretch times on OSM way parts of our graph.
pub fn road_observations(
    ctx: &Context,
    osm: &OsmIndex,
    r: &RouteResult,
    skip_m: f64,
) -> (Vec<RoadObs>, PlaceStats) {
    let g = &*ctx.graph;
    let cum = cumulative_m(&r.line);
    let mut st = r.stretches.clone();
    st.sort_by(|a, b| a.from_m.total_cmp(&b.from_m));
    let mut stats = PlaceStats {
        line_m: *cum.last().unwrap_or(&0.0),
        ..Default::default()
    };
    let mut out: Vec<RoadObs> = Vec::new();
    if st.is_empty() {
        return (out, stats);
    }
    for (run, path) in match_runs(ctx, &r.line, skip_m) {
        let (p0, p1) = (cum[run.start], cum[run.end - 1]);
        let path_len: f64 = path
            .pieces()
            .map(|(e, a, b)| g.edge(e).length_m as f64 * (b - a).max(0.0))
            .sum();
        stats.matched_m += p1 - p0;
        if path_len < 50.0 {
            continue;
        }
        let scale = (p1 - p0) / path_len;
        if (scale - 1.0).abs() > MAX_SCALE_ERR {
            continue;
        }
        let mut u = 0.0;
        let mut last: Option<usize> = None; // index in `out` of this run's last row
        for (e, a, b) in path.pieces() {
            let rec = g.edge(e);
            let f = (b - a).max(0.0);
            let lp = rec.length_m as f64 * f;
            let (x0, x1) = (p0 + u * scale, p0 + (u + lp) * scale);
            u += lp;
            if lp <= 0.0 {
                continue;
            }
            let (t, bt, cov) = time_over(&st, x0, x1);
            if cov < MIN_PIECE_COVER * (x1 - x0) || t <= 0.0 {
                last = None;
                continue;
            }
            // Scale to the whole piece if a little was uncovered.
            let k = (x1 - x0) / cov;
            let (t, bt) = (t * k, bt.map(|v| v * k));
            stats.used_m += lp;
            let gid = rec.geom_id();
            let rev = rec.geom_reversed();
            let (ga, gb) = if rev { (1.0 - b, 1.0 - a) } else { (a, b) };
            let (wf, wt) = osm.way_part(gid, ga, gb);
            let way_id = osm.key(gid).way_id;
            if let Some(li) = last {
                let l = &mut out[li];
                let joins = l.way_id == way_id
                    && l.way_forward == !rev
                    && if !rev {
                        (l.way_to - wf).abs() < 1e-5
                    } else {
                        (l.way_from - wt).abs() < 1e-5
                    };
                if joins {
                    if rev {
                        l.way_from = wf;
                    } else {
                        l.way_to = wt;
                    }
                    l.length_m += lp;
                    l.time_s += t;
                    l.base_time_s = match (l.base_time_s, bt) {
                        (Some(x), Some(y)) => Some(x + y),
                        _ => None,
                    };
                    continue;
                }
            }
            out.push(RoadObs {
                way_id,
                way_from: wf,
                way_to: wt,
                way_forward: !rev,
                length_m: lp,
                time_s: t,
                base_time_s: bt,
            });
            last = Some(out.len() - 1);
        }
    }
    (out, stats)
}

// ---------------------------------------------------------------- files

/// One provider call, appended to the calls log (JSON lines).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CallLog {
    pub call_id: String,
    pub provider: String,
    pub pair_id: u32,
    pub slot: usize,
    pub departure: String,
    pub at: String,
    /// ok, no_route, failed.
    pub status: String,
    pub error: Option<String>,
    pub provider_s: Option<f64>,
    pub stretches: usize,
    pub stats: PlaceStats,
    pub rows: usize,
}

/// One OSM-keyed row, appended to the rows file (JSON lines).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Row {
    pub call_id: String,
    pub provider: String,
    pub slot: usize,
    pub departure: String,
    #[serde(flatten)]
    pub obs: RoadObs,
}

fn read_lines<T: for<'de> Deserialize<'de>>(path: &Path) -> Result<Vec<T>> {
    if !path.exists() {
        return Ok(Vec::new());
    }
    let f = std::fs::File::open(path)?;
    let mut out = Vec::new();
    for (i, line) in std::io::BufReader::new(f).lines().enumerate() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        match serde_json::from_str(&line) {
            Ok(v) => out.push(v),
            // A torn last line from a crash: ignore it, the call reruns.
            Err(e) => {
                tracing::warn!(line = i + 1, %e, file = %path.display(), "skipping unreadable line")
            }
        }
    }
    Ok(out)
}

pub fn read_calls(path: &Path) -> Result<Vec<CallLog>> {
    read_lines(path)
}

pub fn read_rows(path: &Path) -> Result<Vec<Row>> {
    read_lines(path)
}

fn append_lines<T: Serialize>(path: &Path, items: &[T]) -> Result<()> {
    let mut f = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)
        .with_context(|| path.display().to_string())?;
    let mut buf = Vec::new();
    for it in items {
        serde_json::to_writer(&mut buf, it)?;
        buf.push(b'\n');
    }
    f.write_all(&buf)?;
    f.sync_data()?;
    Ok(())
}

// ---------------------------------------------------------------- running

#[derive(Clone, Debug)]
pub struct RunOptions {
    pub monday: NaiveDate,
    pub slots: Vec<Slot>,
    pub max_calls: u64,
    pub monthly_limit: u64,
    pub per_second: f64,
    pub skip_m: f64,
}

#[derive(Debug, Default, Serialize)]
pub struct RunSummary {
    pub jobs: usize,
    pub already_done: usize,
    pub requests: u64,
    pub ok: usize,
    pub no_route: usize,
    pub failed: usize,
    pub rows: usize,
    pub line_km: f64,
    pub used_km: f64,
    pub stopped: Option<String>,
}

fn call_id(pair: u32, slot: Slot) -> String {
    format!("{pair}-{}", slot.ordinal())
}

/// Calls the provider for every (pair, slot) not yet done, route-major so
/// an interrupted run leaves whole routes. Every request is recorded in
/// the ledger before it is sent; the run stops at `max_calls` requests or
/// the monthly limit.
#[allow(clippy::too_many_arguments)]
pub async fn run(
    pairs: &[Pair],
    provider: &Provider,
    ctx: Arc<Context>,
    osm: Arc<OsmIndex>,
    ledger: Option<&Ledger>,
    calls_path: &Path,
    rows_path: &Path,
    o: &RunOptions,
) -> Result<RunSummary> {
    let done: HashSet<String> = read_calls(calls_path)?
        .into_iter()
        .filter(|c| c.status != "failed")
        .map(|c| c.call_id)
        .collect();
    let mut s = RunSummary::default();
    let name = provider.name();
    let interval = std::time::Duration::from_secs_f64(1.0 / o.per_second.max(0.01));
    let mut next = tokio::time::Instant::now();
    'jobs: for p in pairs {
        for &slot in &o.slots {
            s.jobs += 1;
            let id = call_id(p.pair_id, slot);
            if done.contains(&id) {
                s.already_done += 1;
                continue;
            }
            let dep = departure(o.monday, slot)?;
            let mut attempt = 0;
            let result = loop {
                if s.requests >= o.max_calls {
                    s.stopped = Some(format!("max calls ({}) reached", o.max_calls));
                    break 'jobs;
                }
                if let Some(l) = ledger {
                    match l.reserve(name, o.monthly_limit, &format!("stretches:{name}:{id}"))? {
                        Reserve::Granted => {}
                        r => {
                            s.stopped = Some(format!("usage ledger: {r:?}"));
                            break 'jobs;
                        }
                    }
                }
                tokio::time::sleep_until(next).await;
                next = tokio::time::Instant::now() + interval;
                s.requests += 1;
                attempt += 1;
                match provider.route(p.origin, p.destination, dep).await {
                    Err(CallError::RateLimited(after)) if attempt < 3 => {
                        tokio::time::sleep(after.unwrap_or(std::time::Duration::from_secs(5)))
                            .await;
                    }
                    Err(CallError::Transient(_)) if attempt < 3 => {
                        tokio::time::sleep(std::time::Duration::from_secs(2 * attempt)).await;
                    }
                    r => break r,
                }
            };
            let mut log = CallLog {
                call_id: id.clone(),
                provider: name.to_string(),
                pair_id: p.pair_id,
                slot: slot.ordinal(),
                departure: dep.to_rfc3339(),
                at: Utc::now().to_rfc3339(),
                status: "ok".into(),
                error: None,
                provider_s: None,
                stretches: 0,
                stats: PlaceStats::default(),
                rows: 0,
            };
            match result {
                Ok(r) => {
                    let (c2, o2) = (ctx.clone(), osm.clone());
                    let skip = o.skip_m;
                    log.provider_s = Some(r.duration_s);
                    log.stretches = r.stretches.len();
                    // Matching is CPU work: keep it off the async threads.
                    let (obs, st) =
                        tokio::task::spawn_blocking(move || road_observations(&c2, &o2, &r, skip))
                            .await?;
                    let rows: Vec<Row> = obs
                        .into_iter()
                        .map(|obs| Row {
                            call_id: id.clone(),
                            provider: name.to_string(),
                            slot: slot.ordinal(),
                            departure: dep.to_rfc3339(),
                            obs,
                        })
                        .collect();
                    append_lines(rows_path, &rows)?;
                    s.ok += 1;
                    s.rows += rows.len();
                    s.line_km += st.line_m / 1000.0;
                    s.used_km += st.used_m / 1000.0;
                    log.rows = rows.len();
                    log.stats = st;
                }
                Err(CallError::NoRoute(m)) => {
                    s.no_route += 1;
                    log.status = "no_route".into();
                    log.error = Some(m);
                }
                Err(e) => {
                    s.failed += 1;
                    log.status = "failed".into();
                    let fatal = matches!(e, CallError::Fatal(_));
                    log.error = Some(format!("{e:?}"));
                    append_lines(calls_path, &[log])?;
                    if fatal {
                        s.stopped = Some("provider error (see the calls log)".into());
                        break 'jobs;
                    }
                    continue;
                }
            }
            append_lines(calls_path, &[log])?;
        }
    }
    Ok(s)
}

// ---------------------------------------------------------------- export

#[derive(Debug, Default, Serialize)]
pub struct ExportReport {
    pub rows: usize,
    pub exported: usize,
    pub unresolved: usize,
}

/// Rows -> traffic-import observations and links for `graph`. Each row is
/// one observation: the provider's time over an OSM way part at one
/// weekly slot, with that way part's OSM geometry (no provider geometry).
pub fn export(
    g: &Graph,
    osm: &OsmIndex,
    rows: &[Row],
    licence: &str,
) -> (Vec<Observation>, Vec<Link>, ExportReport) {
    let mut rep = ExportReport {
        rows: rows.len(),
        ..Default::default()
    };
    let (mut obs, mut links) = (Vec::new(), Vec::new());
    for (i, r) in rows.iter().enumerate() {
        let Some(slot) = slot_of(r.slot) else {
            rep.unresolved += 1;
            continue;
        };
        let Ok(dep) = DateTime::parse_from_rfc3339(&r.departure) else {
            rep.unresolved += 1;
            continue;
        };
        let source = format!("{}-stretches", r.provider);
        let release = dep.format("%Y-%m").to_string();
        let segment_id = format!("{}:{i}", r.call_id);
        let link = Link {
            source: source.clone(),
            release: release.clone(),
            segment_id: segment_id.clone(),
            direction: Dir::Forward,
            seq: 0,
            way_id: r.obs.way_id,
            way_from: r.obs.way_from,
            way_to: r.obs.way_to,
            way_forward: r.obs.way_forward,
            length_m: r.obs.length_m as f32,
            seg_from: 0.0,
            seg_to: 1.0,
            confidence: Confidence::High,
            method: Method::Geometry,
            mode: Mode::Car,
            graph_version: g.version().to_string(),
        };
        let Some(placed) = osm.resolve(g, &link) else {
            rep.unresolved += 1;
            continue;
        };
        let mut geometry: Vec<LatLng> = Vec::new();
        for p in &placed {
            let pts = g.edge_sub_points(p.edge, p.from, p.to);
            let skip =
                usize::from(matches!((geometry.last(), pts.first()), (Some(a), Some(b)) if a == b));
            geometry.extend(pts.into_iter().skip(skip));
        }
        if geometry.len() < 2 {
            rep.unresolved += 1;
            continue;
        }
        let (start_min, end_min) = slot_window(slot);
        obs.push(Observation {
            source,
            release,
            licence: licence.to_string(),
            segment_id,
            direction: Dir::Forward,
            geometry,
            osm_way_ids: vec![r.obs.way_id],
            road_class: None,
            days: 1 << dep.weekday().num_days_from_monday(),
            start_min,
            end_min,
            date_from: Some(dep.format("%Y-%m-%d").to_string()),
            date_to: Some(dep.format("%Y-%m-%d").to_string()),
            vehicle: Vehicle::Car,
            travel_time_s: Some(r.obs.time_s),
            speed_kmh: None,
            free_flow_kmh: r
                .obs
                .base_time_s
                .filter(|t| *t > 0.0)
                .map(|t| r.obs.length_m / t * 3.6),
            samples: Some(1),
            length_m: Some(r.obs.length_m),
        });
        links.push(link);
        rep.exported += 1;
    }
    (obs, links, rep)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn st(a: f64, b: f64, t: f64) -> Stretch {
        Stretch {
            from_m: a,
            to_m: b,
            time_s: t,
            base_time_s: Some(t / 2.0),
        }
    }

    #[test]
    fn time_over_prorates_stretches() {
        let s = vec![st(0.0, 100.0, 10.0), st(100.0, 300.0, 40.0)];
        let (t, bt, cov) = time_over(&s, 50.0, 200.0);
        assert!((t - (5.0 + 20.0)).abs() < 1e-9);
        assert!((bt.unwrap() - 12.5).abs() < 1e-9);
        assert!((cov - 150.0).abs() < 1e-9);
        let (_, _, cov) = time_over(&s, 250.0, 400.0);
        assert!((cov - 50.0).abs() < 1e-9);
    }

    #[test]
    fn departures_are_at_slot_midpoints_in_wib() {
        let mon = NaiveDate::from_ymd_opt(2027, 1, 11).unwrap();
        let d = departure(mon, Slot::new(DayType::MonThu, 0).unwrap()).unwrap();
        assert_eq!(d.to_rfc3339(), "2027-01-12T02:30:00+07:00");
        let d = departure(mon, Slot::new(DayType::Sun, 13).unwrap()).unwrap();
        assert_eq!(d.to_rfc3339(), "2027-01-17T17:30:00+07:00");
        assert!(departure(mon + Duration::days(1), Slot::new(DayType::Fri, 1).unwrap()).is_err());
        for s in default_slots() {
            // The departure lands in its own slot.
            assert_eq!(waypath_speeds::slot_at(&departure(mon, s).unwrap()), s);
        }
    }
}
