//! Request handling without the transport: validation, traffic planning,
//! search and response building. Every method is synchronous and runs on a
//! search thread.

use crate::config::ServerConfig;
use std::cell::RefCell;
use std::sync::Arc;
use std::time::Instant;
use tonic::Status;
use waypath_core::search::landmarks::Landmarks;
use waypath_core::search::TimeSource;
use waypath_core::search::{
    self, AltOptions, Direction, Endpoint, SearchError, Weighting, Workspace,
};
use waypath_core::snap::{Snap, SnapIndex};
use waypath_core::{DayType, Graph, LatLng, Mode, RoadClass, Slot, ZoneType};
use waypath_geometry::h3index::H3RoadIndex;
use waypath_geometry::isochrone::{h3_bands, polygon_bands, to_geojson, PolygonOptions};
use waypath_geometry::{polyline, wkb};
use waypath_proto::v1 as pb;
use waypath_speeds::{
    slot_at, FactorStore, FactorTable, RoadSpeeds, SpeedBounds, SpeedCeiling, TrafficMode,
    TravelTime,
};

thread_local! {
    static WORKSPACE: RefCell<Option<Workspace>> = const { RefCell::new(None) };
}

fn with_workspace<R>(num_edges: usize, f: impl FnOnce(&mut Workspace) -> R) -> R {
    WORKSPACE.with(|cell| {
        let mut slot = cell.borrow_mut();
        let ws = slot.get_or_insert_with(|| Workspace::new(num_edges));
        f(ws)
    })
}

/// Builds the H3 road index for each configured resolution (the default
/// resolution when unset). A resolution that fails is skipped and logged;
/// requests at it use the slower sampling.
fn build_h3_index(graph: &Graph, cfg: &ServerConfig) -> Vec<H3RoadIndex> {
    let mut res = cfg
        .isochrone
        .h3_index_resolutions
        .clone()
        .unwrap_or_else(|| vec![cfg.isochrone.default_h3_resolution]);
    res.sort_unstable();
    res.dedup();
    res.into_iter()
        .filter_map(|r| {
            let t = Instant::now();
            match H3RoadIndex::build(graph, r) {
                Ok(i) => {
                    tracing::info!(
                        resolution = r,
                        cells = i.num_cells(),
                        mb = i.bytes() / 1_000_000,
                        secs = t.elapsed().as_secs_f32(),
                        "H3 road index built"
                    );
                    Some(i)
                }
                Err(e) => {
                    tracing::warn!(resolution = r, error = %e, "H3 road index not built");
                    None
                }
            }
        })
        .collect()
}

/// How traffic is handled for one request.
enum Plan<'a> {
    FreeFlowRequested,
    NotApplicable,
    NoData,
    /// Traffic for a slot: per-road speeds and/or the factor table.
    Slot {
        factors: Option<Arc<FactorTable>>,
        roads: Option<&'a RoadSpeeds>,
        slot: Slot,
    },
}

fn same_table(a: &Option<Arc<FactorTable>>, b: &Option<Arc<FactorTable>>) -> bool {
    match (a, b) {
        (Some(x), Some(y)) => Arc::ptr_eq(x, y),
        (None, None) => true,
        _ => false,
    }
}

/// Travel time by where it came from, for the traffic report.
#[derive(Default)]
struct TimeShares {
    total_s: f64,
    fallback_s: f64,
    road_speed_s: f64,
}

impl Plan<'_> {
    fn traffic_mode(&self) -> TrafficMode<'_> {
        match self {
            Plan::Slot {
                factors,
                roads,
                slot,
            } => TrafficMode::Slot {
                factors: factors.as_deref(),
                roads: *roads,
                slot: *slot,
            },
            Plan::NoData => TrafficMode::NoData,
            _ => TrafficMode::FreeFlow,
        }
    }

    fn info(&self, t: &TimeShares) -> pb::TrafficInfo {
        use pb::TrafficStatus as S;
        let share = |x: f64| {
            if t.total_s > 0.0 {
                (x / t.total_s).clamp(0.0, 1.0)
            } else {
                0.0
            }
        };
        let (status, ff, roads, slot) = match self {
            Plan::FreeFlowRequested => (S::FreeFlowRequested, 1.0, 0.0, None),
            Plan::NotApplicable => (S::TrafficNotApplicable, 0.0, 0.0, None),
            Plan::NoData => (S::FreeFlowNoData, 1.0, 0.0, None),
            Plan::Slot { slot, .. } => {
                let ff = share(t.fallback_s);
                let st = if ff >= 1.0 && t.total_s > 0.0 {
                    S::FreeFlowNoData
                } else if ff > 0.0 {
                    S::TrafficPartial
                } else {
                    S::TrafficApplied
                };
                (st, ff, share(t.road_speed_s), Some(slot_to_pb(*slot)))
            }
        };
        pb::TrafficInfo {
            status: status as i32,
            free_flow_share: ff,
            slot_used: slot,
            road_speed_share: roads,
        }
    }

    fn factor_version(&self) -> String {
        match self {
            Plan::Slot {
                factors: Some(t), ..
            } => t.version().to_string(),
            _ => String::new(),
        }
    }

    fn road_speeds_version(&self) -> String {
        match self {
            Plan::Slot { roads: Some(r), .. } => r.version().to_string(),
            _ => String::new(),
        }
    }
}

fn slot_to_pb(s: Slot) -> pb::Slot {
    let d = match s.day_type {
        DayType::MonThu => pb::DayType::MonThu,
        DayType::Fri => pb::DayType::Fri,
        DayType::Sat => pb::DayType::Sat,
        DayType::Sun => pb::DayType::Sun,
    };
    pb::Slot {
        day_type: d as i32,
        slot_index: s.index as u32,
    }
}

fn slot_from_pb(s: &pb::Slot) -> Result<Slot, Status> {
    let d = match pb::DayType::try_from(s.day_type) {
        Ok(pb::DayType::MonThu) => DayType::MonThu,
        Ok(pb::DayType::Fri) => DayType::Fri,
        Ok(pb::DayType::Sat) => DayType::Sat,
        Ok(pb::DayType::Sun) => DayType::Sun,
        _ => return Err(Status::invalid_argument("slot.day_type is required")),
    };
    u8::try_from(s.slot_index)
        .ok()
        .and_then(|i| Slot::new(d, i))
        .ok_or_else(|| Status::invalid_argument("slot.slot_index must be 0..=19"))
}

pub fn mode_from_pb(m: i32) -> Result<Mode, Status> {
    match pb::Mode::try_from(m) {
        Ok(pb::Mode::Walk) => Ok(Mode::Walk),
        Ok(pb::Mode::Cycle) => Ok(Mode::Cycle),
        Ok(pb::Mode::Motorbike) => Ok(Mode::Motorbike),
        Ok(pb::Mode::Car) => Ok(Mode::Car),
        _ => Err(Status::invalid_argument(
            "mode is required (walk, cycle, motorbike, car)",
        )),
    }
}

fn mode_to_pb(m: Mode) -> pb::Mode {
    match m {
        Mode::Walk => pb::Mode::Walk,
        Mode::Cycle => pb::Mode::Cycle,
        Mode::Motorbike => pb::Mode::Motorbike,
        Mode::Car => pb::Mode::Car,
    }
}

fn search_err(e: SearchError) -> Status {
    match e {
        SearchError::DeadlineExceeded => Status::deadline_exceeded("search deadline exceeded"),
    }
}

pub struct Engine {
    pub graph: Arc<Graph>,
    snap: SnapIndex,
    pub factors: Arc<FactorStore>,
    /// Per-road speeds for this graph, if configured and valid.
    pub road_speeds: Option<Arc<RoadSpeeds>>,
    /// Why configured road speeds are not used (empty when fine or not configured).
    road_speeds_error: String,
    pub cfg: ServerConfig,
    bounds: SpeedBounds,
    /// Precomputed H3 cells per road, one per configured resolution.
    h3_index: Vec<H3RoadIndex>,
    /// Landmark bounds for car and motorbike routes, built in the background.
    landmarks: Arc<LandmarkSlot>,
}

/// Landmarks built for one factor table (and the fixed road speeds), shared
/// by car and motorbike (separate sets per mode measured no tighter on Java).
struct BuiltLandmarks {
    lm: Landmarks,
    /// The table the metric came from; valid only for searches on it.
    table: Option<Arc<FactorTable>>,
}

#[derive(Default)]
struct LandmarkSlot {
    current: std::sync::RwLock<Option<Arc<BuiltLandmarks>>>,
    building: std::sync::atomic::AtomicBool,
}

impl Engine {
    pub fn new(graph: Arc<Graph>, factors: Arc<FactorStore>, cfg: ServerConfig) -> Self {
        let snap = SnapIndex::new(&graph);
        let bounds = SpeedBounds::from_graph(&graph);
        let (road_speeds, road_speeds_error) = match &cfg.road_speeds {
            None => (None, String::new()),
            Some(p) => match RoadSpeeds::load(p, &graph) {
                Ok(r) => {
                    tracing::info!(
                        version = r.version(),
                        roads = r.rows(),
                        "per-road speeds active"
                    );
                    (Some(r), String::new())
                }
                Err(e) => {
                    tracing::warn!(error = %e, "per-road speeds not used");
                    (None, format!("road speeds: {e}"))
                }
            },
        };
        let h3_index = build_h3_index(&graph, &cfg);
        let road_speeds = road_speeds.map(Arc::new);
        let landmarks = Arc::new(LandmarkSlot::default());
        let engine = Engine {
            graph,
            snap,
            factors,
            road_speeds,
            road_speeds_error,
            cfg,
            bounds,
            h3_index,
            landmarks,
        };
        engine.build_landmarks(engine.factors.current());
        engine
    }

    /// Landmarks valid for this plan, if built. Starts a build when none
    /// exist for the current factor table (startup, or after a reload).
    fn landmarks_for(&self, plan: &Plan<'_>) -> Option<Arc<BuiltLandmarks>> {
        if self.cfg.landmarks == 0 {
            return None;
        }
        let table = self.factors.current();
        let cur = self.landmarks.current.read().unwrap().clone();
        let fresh = cur.as_ref().is_some_and(|b| same_table(&b.table, &table));
        if !fresh {
            self.build_landmarks(table);
        }
        let b = cur?;
        // Free-flow and no-data searches use factor 1, which every metric
        // allows; slot searches need the table the metric came from.
        match plan {
            Plan::Slot { factors, .. } if !same_table(&b.table, factors) => None,
            _ => Some(b),
        }
    }

    /// Whether landmarks for the current factor table are built.
    pub fn landmarks_ready(&self) -> bool {
        let table = self.factors.current();
        self.landmarks
            .current
            .read()
            .unwrap()
            .as_ref()
            .is_some_and(|b| same_table(&b.table, &table))
    }

    /// Builds landmarks for `table` in the background (one build at a time).
    pub fn build_landmarks(&self, table: Option<Arc<FactorTable>>) {
        use std::sync::atomic::Ordering;
        if self.cfg.landmarks == 0 || self.landmarks.building.swap(true, Ordering::AcqRel) {
            return;
        }
        let (graph, roads, slot) = (
            self.graph.clone(),
            self.road_speeds.clone(),
            self.landmarks.clone(),
        );
        let (cfg, bounds, k) = (self.cfg.speeds.clone(), self.bounds, self.cfg.landmarks);
        std::thread::spawn(move || {
            let t = Instant::now();
            // Start inside the main network: the tail of the first toll road.
            let seed = graph
                .edges()
                .iter()
                .find(|e| e.road_class() == RoadClass::Toll)
                .map_or(0, |e| e.tail);
            let c = SpeedCeiling::new(
                &[Mode::Car, Mode::Motorbike],
                &cfg,
                bounds,
                table.as_deref(),
                roads.as_deref(),
            );
            let lm = Landmarks::build(&graph, k, seed, |e, rec| c.lower_bound_s(e, rec));
            tracing::info!(
                landmarks = lm.count(),
                mb = lm.bytes() / 1_000_000,
                factor_version = table.as_ref().map(|t| t.version()).unwrap_or(""),
                secs = t.elapsed().as_secs_f32(),
                "landmarks ready"
            );
            *slot.current.write().unwrap() = Some(Arc::new(BuiltLandmarks { lm, table }));
            slot.building.store(false, Ordering::Release);
        });
    }

    fn deadline(&self, client: Option<Instant>) -> Instant {
        let own =
            Instant::now() + std::time::Duration::from_millis(self.cfg.limits.search_timeout_ms);
        client.map_or(own, |c| c.min(own))
    }

    fn versions(&self, plan: &Plan) -> pb::Versions {
        pb::Versions {
            graph_version: self.graph.version().to_string(),
            factor_version: plan.factor_version(),
            road_speeds_version: plan.road_speeds_version(),
        }
    }

    fn plan(&self, mode: Mode, time: Option<&pb::TimeSpec>) -> Result<Plan<'_>, Status> {
        use pb::time_spec::Spec;
        let require = time.is_some_and(|t| t.require_traffic);
        if !mode.is_motorized() {
            return Ok(Plan::NotApplicable);
        }
        let slot = match time.and_then(|t| t.spec.as_ref()) {
            None | Some(Spec::FreeFlow(true)) => {
                if require {
                    return Err(Status::invalid_argument(
                        "require_traffic needs a departure, arrival or slot",
                    ));
                }
                return Ok(Plan::FreeFlowRequested);
            }
            Some(Spec::FreeFlow(false)) => {
                return Err(Status::invalid_argument(
                    "free_flow=false is not a time; set departure, arrival or slot",
                ))
            }
            Some(Spec::Departure(ts)) | Some(Spec::Arrival(ts)) => {
                let t = chrono::DateTime::from_timestamp(ts.seconds, ts.nanos.max(0) as u32)
                    .ok_or_else(|| Status::invalid_argument("timestamp out of range"))?;
                slot_at(&t)
            }
            Some(Spec::Slot(s)) => slot_from_pb(s)?,
        };
        let factors = self.factors.current();
        let roads = self.road_speeds.as_deref();
        if factors.is_none() && roads.is_none() {
            return if require {
                Err(Status::failed_precondition("traffic data is not available"))
            } else {
                Ok(Plan::NoData)
            };
        }
        Ok(Plan::Slot {
            factors,
            roads,
            slot,
        })
    }

    fn endpoint(
        &self,
        p: Option<&pb::LatLng>,
        mode: Mode,
        what: &str,
    ) -> Result<(Endpoint, Snap), Status> {
        let p = p.ok_or_else(|| Status::invalid_argument(format!("{what} is required")))?;
        let ll = LatLng::new(p.lat, p.lng);
        if !ll.is_valid() {
            return Err(Status::invalid_argument(format!(
                "{what} has invalid coordinates"
            )));
        }
        let b = self.graph.bbox();
        let margin = self.cfg.limits.snap_radius_m / 111_000.0;
        let inside = ll.lat >= b.min.lat - margin
            && ll.lat <= b.max.lat + margin
            && ll.lng >= b.min.lng - margin
            && ll.lng <= b.max.lng + margin;
        if !inside {
            return Err(Status::out_of_range(format!("{what} is outside coverage")));
        }
        let snap = self
            .snap
            .snap(&self.graph, ll, mode, self.cfg.limits.snap_radius_m)
            .ok_or_else(|| {
                Status::not_found(format!(
                    "no road usable by {mode} within {} m of {what}",
                    self.cfg.limits.snap_radius_m
                ))
            })?;
        let offroad_s = (snap.dist_m / (self.cfg.speeds.offroad_kmh / 3.6)) as f32;
        Ok((
            Endpoint {
                edges: snap.edges(&self.graph, mode),
                offroad_s,
                point: snap.point,
            },
            snap,
        ))
    }

    pub fn route(
        &self,
        req: &pb::RouteRequest,
        client_deadline: Option<Instant>,
    ) -> Result<pb::RouteResponse, Status> {
        let started = Instant::now();
        let mode = mode_from_pb(req.mode)?;
        let lim = &self.cfg.limits;
        let alt = req.alternatives.unwrap_or_default();
        let max_paths = if alt.max_paths == 0 {
            3
        } else {
            alt.max_paths as usize
        };
        if max_paths > lim.max_paths {
            return Err(Status::resource_exhausted(format!(
                "max_paths above limit {}",
                lim.max_paths
            )));
        }
        let max_overlap = if alt.max_overlap == 0.0 {
            0.6
        } else {
            alt.max_overlap
        };
        let max_stretch = if alt.max_stretch == 0.0 {
            1.3
        } else {
            alt.max_stretch
        };
        if !(0.0..=1.0).contains(&max_overlap) || !(max_stretch >= 1.0 && max_stretch.is_finite()) {
            return Err(Status::invalid_argument(
                "max_overlap must be in (0, 1] and max_stretch >= 1",
            ));
        }
        let plan = self.plan(mode, req.time.as_ref())?;
        let (src, _) = self.endpoint(req.origin.as_ref(), mode, "origin")?;
        let (dst, _) = self.endpoint(req.destination.as_ref(), mode, "destination")?;

        let w = TravelTime {
            mode,
            cfg: &self.cfg.speeds,
            bounds: self.bounds,
            traffic: plan.traffic_mode(),
        };
        let opts = AltOptions {
            max_paths,
            max_overlap,
            max_stretch,
            penalty: lim.alternative_penalty,
            max_iterations: lim.alternative_max_iterations.max(max_paths),
        };
        let lm = self.landmarks_for(&plan);
        let deadline = self.deadline(client_deadline);
        let (alts, settled) = with_workspace(self.graph.num_edges(), |ws| {
            search::alternatives_lm(
                &self.graph,
                &w,
                ws,
                &src,
                &dst,
                &opts,
                Some(deadline),
                lm.as_ref().map(|b| &b.lm),
            )
            .map(|a| (a, ws.settled))
        })
        .map_err(search_err)?;
        if alts.is_empty() {
            return Err(Status::not_found("no path between origin and destination"));
        }

        let paths = alts
            .iter()
            .enumerate()
            .map(|(i, a)| {
                let polyline6 = if req.include_geometry {
                    let mut pts: Vec<LatLng> = Vec::new();
                    for (e, x, y) in a.path.pieces() {
                        pts.extend(self.graph.edge_sub_points(e, x, y));
                    }
                    pts.dedup();
                    polyline::encode6(&pts)
                } else {
                    String::new()
                };
                let road_class_shares = RoadClass::ALL
                    .iter()
                    .filter(|c| a.stats.class_distance_m[**c as usize] > 0.0)
                    .map(|c| pb::ClassShare {
                        road_class: c.as_str().into(),
                        share: a.stats.class_distance_m[*c as usize] / a.stats.distance_m.max(1e-9),
                    })
                    .collect();
                pb::Path {
                    rank: i as u32 + 1,
                    duration_s: a.stats.duration_s,
                    distance_m: a.stats.distance_m,
                    overlap_with_best: if i == 0 { 1.0 } else { a.overlap_with_best },
                    polyline6,
                    road_class_shares,
                }
            })
            .collect();
        let best = &alts[0].stats;
        let traffic = plan.info(&TimeShares {
            total_s: best.duration_s,
            fallback_s: best.fallback_s,
            road_speed_s: best.road_speed_s,
        });
        tracing::info!(
            rpc = "Route",
            %mode,
            paths = alts.len(),
            settled,
            ms = started.elapsed().as_millis() as u64,
            "ok"
        );
        Ok(pb::RouteResponse {
            paths,
            versions: Some(self.versions(&plan)),
            traffic: Some(traffic),
        })
    }

    fn max_isochrone_s(&self, mode: Mode) -> u32 {
        let l = &self.cfg.limits;
        match mode {
            Mode::Walk => l.max_isochrone_s_walk,
            Mode::Cycle => l.max_isochrone_s_cycle,
            Mode::Motorbike => l.max_isochrone_s_motorbike,
            Mode::Car => l.max_isochrone_s_car,
        }
    }

    pub fn isochrone(
        &self,
        req: &pb::IsochroneRequest,
        client_deadline: Option<Instant>,
    ) -> Result<pb::IsochroneResponse, Status> {
        let started = Instant::now();
        let mode = mode_from_pb(req.mode)?;
        let dir = match pb::Direction::try_from(req.direction) {
            Ok(pb::Direction::Inbound) => Direction::Inbound,
            Ok(_) => Direction::Outbound,
            Err(_) => return Err(Status::invalid_argument("unknown direction")),
        };
        let format = pb::GeometryFormat::try_from(req.format)
            .map_err(|_| Status::invalid_argument("unknown geometry format"))?;
        let mut durations = req.durations_s.clone();
        if durations.is_empty() || durations.contains(&0) {
            return Err(Status::invalid_argument(
                "durations_s must be non-empty and positive",
            ));
        }
        durations.sort_unstable();
        durations.dedup();
        if durations.len() > self.cfg.limits.max_durations {
            return Err(Status::resource_exhausted(format!(
                "at most {} durations per request",
                self.cfg.limits.max_durations
            )));
        }
        let max = *durations.last().unwrap();
        if max > self.max_isochrone_s(mode) {
            return Err(Status::resource_exhausted(format!(
                "duration above the {mode} limit of {} s",
                self.max_isochrone_s(mode)
            )));
        }
        let h3_res = if req.h3_resolution == 0 {
            self.cfg.isochrone.default_h3_resolution
        } else {
            req.h3_resolution.min(255) as u8
        };
        if matches!(
            format,
            pb::GeometryFormat::H3 | pb::GeometryFormat::Unspecified
        ) && h3_res > 15
        {
            return Err(Status::invalid_argument("h3_resolution must be 0..=15"));
        }

        let plan = self.plan(mode, req.time.as_ref())?;
        let (center, snap) = self.endpoint(req.center.as_ref(), mode, "center")?;
        let w = TravelTime {
            mode,
            cfg: &self.cfg.speeds,
            bounds: self.bounds,
            traffic: plan.traffic_mode(),
        };
        let deadline = self.deadline(client_deadline);
        let (pieces, settled) = with_workspace(self.graph.num_edges(), |ws| {
            search::isochrone(
                &self.graph,
                &w,
                ws,
                &center,
                dir,
                max as f32,
                Some(deadline),
            )
            .map(|p| (p, ws.settled))
        })
        .map_err(search_err)?;

        let mut shares = TimeShares::default();
        for p in &pieces {
            let span = (p.t_b - p.t_a).abs() as f64;
            shares.total_s += span;
            match w.time_source(p.edge, self.graph.edge(p.edge)) {
                TimeSource::Fallback => shares.fallback_s += span,
                TimeSource::RoadSpeed => shares.road_speed_s += span,
                _ => {}
            }
        }

        let contours = match format {
            pb::GeometryFormat::H3 | pb::GeometryFormat::Unspecified => {
                match self.h3_index.iter().find(|i| i.resolution() == h3_res) {
                    Some(idx) => idx.bands(&self.graph, &pieces, &durations),
                    None => h3_bands(&self.graph, &pieces, &durations, h3_res)
                        .map_err(Status::invalid_argument)?,
                }
                .into_iter()
                .zip(&durations)
                .map(|(cells, &d)| pb::Contour {
                    duration_s: d,
                    geometry: vec![],
                    h3_cells: cells,
                })
                .collect()
            }
            pb::GeometryFormat::Geojson | pb::GeometryFormat::Wkb => {
                let zone = center
                    .edges
                    .first()
                    .map(|(e, _)| self.graph.edge(*e).zone())
                    .unwrap_or(ZoneType::Rural);
                let ic = &self.cfg.isochrone;
                let o = PolygonOptions {
                    cell_m: if matches!(zone, ZoneType::MetroCore | ZoneType::MetroPeriphery) {
                        ic.cell_m_metro
                    } else {
                        ic.cell_m_other
                    },
                    buffer_m: ic.buffer_m,
                    walk_mps: self.cfg.speeds.offroad_kmh / 3.6,
                    simplify_m: if req.simplify_tolerance_m > 0.0 {
                        req.simplify_tolerance_m
                    } else {
                        ic.default_simplify_m
                    },
                    max_cells: ic.max_raster_cells,
                };
                polygon_bands(&self.graph, &pieces, snap.point, &durations, &o)
                    .into_iter()
                    .zip(&durations)
                    .map(|(mp, &d)| pb::Contour {
                        duration_s: d,
                        geometry: if format == pb::GeometryFormat::Wkb {
                            wkb::write_multipolygon(&mp)
                        } else {
                            to_geojson(&mp).into_bytes()
                        },
                        h3_cells: vec![],
                    })
                    .collect()
            }
        };
        tracing::info!(
            rpc = "Isochrone",
            %mode,
            direction = ?dir,
            max_s = max,
            pieces = pieces.len(),
            settled,
            ms = started.elapsed().as_millis() as u64,
            "ok"
        );
        Ok(pb::IsochroneResponse {
            request_id: req.request_id.clone(),
            contours,
            versions: Some(self.versions(&plan)),
            traffic: Some(plan.info(&shares)),
            error: None,
        })
    }

    pub fn info(&self) -> pb::InfoResponse {
        let st = self.factors.status();
        let table = self.factors.current();
        let b = self.graph.bbox();
        let status: Vec<String> = [
            st.last_error.unwrap_or_default(),
            self.road_speeds_error.clone(),
        ]
        .into_iter()
        .filter(|s| !s.is_empty())
        .collect();
        pb::InfoResponse {
            versions: Some(pb::Versions {
                graph_version: self.graph.version().to_string(),
                factor_version: table
                    .as_ref()
                    .map(|t| t.version().to_string())
                    .unwrap_or_default(),
                road_speeds_version: self
                    .road_speeds
                    .as_ref()
                    .map(|r| r.version().to_string())
                    .unwrap_or_default(),
            }),
            modes: Mode::ALL.iter().map(|m| mode_to_pb(*m) as i32).collect(),
            traffic_available: table.is_some() || self.road_speeds.is_some(),
            factor_status: status.join("; "),
            coverage_min: Some(pb::LatLng {
                lat: b.min.lat,
                lng: b.min.lng,
            }),
            coverage_max: Some(pb::LatLng {
                lat: b.max.lat,
                lng: b.max.lng,
            }),
            limits: Mode::ALL
                .iter()
                .map(|m| pb::ModeLimits {
                    mode: mode_to_pb(*m) as i32,
                    max_isochrone_s: self.max_isochrone_s(*m),
                })
                .collect(),
            max_durations: self.cfg.limits.max_durations as u32,
            max_paths: self.cfg.limits.max_paths as u32,
        }
    }
}
