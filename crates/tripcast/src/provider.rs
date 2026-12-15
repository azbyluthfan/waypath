//! Provider adapters (design A6 [4]) behind one interface:
//! `route(origin, destination, departure) -> duration, distance, line`.
//!
//! - **HERE Routing v8** (`/v8/routes`, `return=summary,polyline`, future
//!   `departureTime`): primary calibration source.
//! - **TomTom Routing** (`/routing/1/calculateRoute`, `traffic=true`,
//!   `departAt`): secondary source and coverage check.
//! - **Simulated**: routes on the Waypath graph with a known factor table,
//!   noise and geometry jitter. Lets the whole pipeline run, and the fitter be
//!   checked against the truth, without an API key or cost.
//!
//! The request and response fields follow the providers' public docs as of
//! this writing and are tested against recorded-shape mock servers, not the
//! live services; check the first real calls (`tripcast run --max-calls 5`).
//! API keys come from environment variables and are scrubbed from errors.

use chrono::{DateTime, FixedOffset};
use rand_free::Rng;
use serde_json::Value;
use std::sync::Arc;
use std::time::Duration;
use waypath_core::search::{shortest_path, Endpoint, Weighting, Workspace};
use waypath_core::snap::SnapIndex;
use waypath_core::{Graph, LatLng, Mode};
use waypath_speeds::{slot_at, FactorTable, SpeedBounds, SpeedConfig, TrafficMode, TravelTime};

use crate::flexpoly;

#[derive(Clone, Debug, PartialEq)]
pub struct RouteResult {
    pub duration_s: f64,
    pub distance_m: f64,
    pub line: Vec<LatLng>,
    /// Travel modes the provider says it actually used, when it says so
    /// (HERE section transport modes, TomTom TRAVEL_MODE sections). A
    /// motorbike request answered as car shows up here.
    pub modes_used: Vec<String>,
    /// Speed along the route in stretches, when asked for
    /// ([`Http::with_stretches`]): HERE spans (about 100 m each), TomTom
    /// guidance instructions (between turns). Empty otherwise.
    pub stretches: Vec<Stretch>,
}

/// One stretch of a route line with the provider's time over it. Positions
/// are metres along [`RouteResult::line`] (measured on the line itself).
#[derive(Clone, Debug, PartialEq)]
pub struct Stretch {
    pub from_m: f64,
    pub to_m: f64,
    /// Provider time over the stretch for the requested departure.
    pub time_s: f64,
    /// Provider time without traffic, when it gives one (HERE `baseSpeed`).
    pub base_time_s: Option<f64>,
}

/// Cumulative metres along a line, one value per point.
pub fn cumulative_m(line: &[LatLng]) -> Vec<f64> {
    let mut cum = Vec::with_capacity(line.len());
    let mut acc = 0.0;
    cum.push(0.0);
    for w in line.windows(2) {
        acc += waypath_core::geo::haversine_m(w[0], w[1]);
        cum.push(acc);
    }
    cum
}

#[derive(Clone, Debug, PartialEq)]
pub enum CallError {
    /// HTTP 429; retry after the given delay if the provider sent one.
    RateLimited(Option<Duration>),
    /// Network error, timeout or 5xx: retry with backoff.
    Transient(String),
    /// The provider found no route: final.
    NoRoute(String),
    /// Bad key, bad request or unreadable response: stop retrying this job.
    Fatal(String),
}

pub enum Provider {
    Here(Http),
    TomTom(Http),
    Simulated(Arc<Simulated>),
}

pub struct Http {
    client: reqwest::Client,
    base: String,
    key: String,
    vehicle: Vehicle,
    stretches: bool,
}

/// Vehicle the provider routes for. Tripcast's factor pipeline uses `Car`;
/// `Motorbike` is for calibrating motorbike speeds (TomTom `motorcycle`,
/// HERE `scooter`, which keeps off motorways as Indonesian law does).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Vehicle {
    #[default]
    Car,
    Motorbike,
}

impl Vehicle {
    pub fn as_str(self) -> &'static str {
        match self {
            Vehicle::Car => "car",
            Vehicle::Motorbike => "motorbike",
        }
    }
}

impl Http {
    pub fn new(
        base: &str,
        default_base: &str,
        key: String,
        timeout: Duration,
    ) -> anyhow::Result<Http> {
        let client = reqwest::Client::builder().timeout(timeout).build()?;
        let base = if base.is_empty() { default_base } else { base };
        Ok(Http {
            client,
            base: base.trim_end_matches('/').to_string(),
            key,
            vehicle: Vehicle::Car,
            stretches: false,
        })
    }

    pub fn with_vehicle(mut self, v: Vehicle) -> Http {
        self.vehicle = v;
        self
    }

    /// Also ask for speeds along the route ([`RouteResult::stretches`]).
    pub fn with_stretches(mut self) -> Http {
        self.stretches = true;
        self
    }

    fn scrub(&self, s: String) -> String {
        if self.key.is_empty() {
            s
        } else {
            s.replace(&self.key, "***")
        }
    }

    async fn get(&self, url: &str, query: &[(&str, String)]) -> Result<(u16, Value), CallError> {
        let resp = self
            .client
            .get(url)
            .query(query)
            .send()
            .await
            .map_err(|e| CallError::Transient(self.scrub(e.without_url().to_string())))?;
        let status = resp.status().as_u16();
        let retry_after = resp
            .headers()
            .get(reqwest::header::RETRY_AFTER)
            .and_then(|v| v.to_str().ok())
            .and_then(|v| v.trim().parse::<u64>().ok())
            .map(Duration::from_secs);
        let text = resp
            .text()
            .await
            .map_err(|e| CallError::Transient(self.scrub(e.without_url().to_string())))?;
        let excerpt = || self.scrub(text.chars().take(300).collect());
        match status {
            200 => serde_json::from_str(&text)
                .map(|v| (status, v))
                .map_err(|e| CallError::Fatal(format!("unreadable response: {e}"))),
            429 => Err(CallError::RateLimited(retry_after)),
            401 | 403 => Err(CallError::Fatal(format!(
                "HTTP {status}: check the API key ({})",
                excerpt()
            ))),
            s if s >= 500 => Err(CallError::Transient(format!("HTTP {s}"))),
            _ => Ok((
                status,
                serde_json::from_str(&text).unwrap_or(Value::String(excerpt())),
            )),
        }
    }
}

fn ll(p: LatLng) -> String {
    format!("{:.6},{:.6}", p.lat, p.lng)
}

impl Provider {
    pub fn name(&self) -> &'static str {
        match self {
            Provider::Here(_) => "here",
            Provider::TomTom(_) => "tomtom",
            Provider::Simulated(_) => "simulated",
        }
    }

    pub async fn route(
        &self,
        o: LatLng,
        d: LatLng,
        departure: DateTime<FixedOffset>,
    ) -> Result<RouteResult, CallError> {
        match self {
            Provider::Here(h) => here(h, o, d, departure).await,
            Provider::TomTom(h) => tomtom(h, o, d, departure).await,
            Provider::Simulated(s) => {
                let s = s.clone();
                tokio::task::spawn_blocking(move || s.route(o, d, departure))
                    .await
                    .map_err(|e| CallError::Fatal(format!("simulated provider: {e}")))?
            }
        }
    }
}

async fn here(
    h: &Http,
    o: LatLng,
    d: LatLng,
    dep: DateTime<FixedOffset>,
) -> Result<RouteResult, CallError> {
    let url = format!("{}/v8/routes", h.base);
    let mut q = vec![
        (
            "transportMode",
            match h.vehicle {
                Vehicle::Car => "car",
                Vehicle::Motorbike => "scooter",
            }
            .to_string(),
        ),
        ("origin", ll(o)),
        ("destination", ll(d)),
        ("departureTime", dep.to_rfc3339()),
        // Spans need the polyline too (HERE refuses spans without it).
        ("return", "summary,polyline".to_string()),
        ("apiKey", h.key.clone()),
    ];
    if h.stretches {
        q.push(("spans", "dynamicSpeedInfo,length,duration".to_string()));
    }
    let (status, v) = h.get(&url, &q).await?;
    if status != 200 {
        return Err(CallError::Fatal(format!("HTTP {status}: {}", short(&v))));
    }
    let routes = v["routes"].as_array().cloned().unwrap_or_default();
    let Some(route) = routes.first() else {
        return Err(CallError::NoRoute(short(&v["notices"])));
    };
    let sections = route["sections"]
        .as_array()
        .filter(|s| !s.is_empty())
        .ok_or_else(|| CallError::Fatal("route without sections".into()))?;
    let (mut dur, mut len, mut line) = (0.0, 0.0, Vec::new());
    let mut modes_used = Vec::new();
    // (point index in `line`, end index, span) per span, resolved to metres
    // once the whole line is known.
    let mut spans: Vec<(usize, usize, Value)> = Vec::new();
    for s in sections {
        if let Some(m) = s["transport"]["mode"].as_str() {
            if !modes_used.iter().any(|x| x == m) {
                modes_used.push(m.to_string());
            }
        }
        dur += s["summary"]["duration"]
            .as_f64()
            .ok_or_else(|| CallError::Fatal("section without duration".into()))?;
        len += s["summary"]["length"]
            .as_f64()
            .ok_or_else(|| CallError::Fatal("section without length".into()))?;
        let pts = flexpoly::decode(
            s["polyline"]
                .as_str()
                .ok_or_else(|| CallError::Fatal("section without polyline".into()))?,
        )
        .map_err(CallError::Fatal)?;
        let start = line.len()
            - usize::from(matches!((line.last(), pts.first()), (Some(a), Some(b)) if a == b));
        let n = pts.len();
        append(&mut line, pts);
        if h.stretches && n >= 2 {
            let ss = s["spans"].as_array().cloned().unwrap_or_default();
            for (k, sp) in ss.iter().enumerate() {
                let off = sp["offset"].as_u64().unwrap_or(0) as usize;
                let end = ss
                    .get(k + 1)
                    .and_then(|x| x["offset"].as_u64())
                    .map_or(n - 1, |x| x as usize);
                if off < end && end < n {
                    spans.push((start + off, start + end, sp.clone()));
                }
            }
        }
    }
    let stretches = if spans.is_empty() {
        Vec::new()
    } else {
        let cum = cumulative_m(&line);
        spans
            .into_iter()
            .filter_map(|(a, b, sp)| {
                let (from_m, to_m) = (cum[a], cum[b]);
                let l = to_m - from_m;
                let ds = &sp["dynamicSpeedInfo"];
                let turn = ds["turnTime"].as_f64().unwrap_or(0.0);
                let time_s = sp["duration"].as_f64().or_else(|| {
                    let v = ds["trafficSpeed"].as_f64()?;
                    (v > 0.0).then(|| l / v + turn)
                })?;
                let base_time_s = ds["baseSpeed"]
                    .as_f64()
                    .filter(|v| *v > 0.0)
                    .map(|v| l / v + turn);
                (l > 0.0 && time_s > 0.0).then_some(Stretch {
                    from_m,
                    to_m,
                    time_s,
                    base_time_s,
                })
            })
            .collect()
    };
    Ok(RouteResult {
        duration_s: dur,
        distance_m: len,
        line,
        modes_used,
        stretches,
    })
}

async fn tomtom(
    h: &Http,
    o: LatLng,
    d: LatLng,
    dep: DateTime<FixedOffset>,
) -> Result<RouteResult, CallError> {
    let url = format!(
        "{}/routing/1/calculateRoute/{}:{}/json",
        h.base,
        ll(o),
        ll(d)
    );
    let q = [
        ("key", h.key.clone()),
        ("departAt", dep.to_rfc3339()),
        ("traffic", "true".to_string()),
        (
            "travelMode",
            match h.vehicle {
                Vehicle::Car => "car",
                Vehicle::Motorbike => "motorcycle",
            }
            .to_string(),
        ),
        ("routeType", "fastest".to_string()),
        ("sectionType", "travelMode".to_string()),
    ];
    let mut q = q.to_vec();
    if h.stretches {
        q.push(("instructionsType", "coded".to_string()));
    }
    let (status, v) = h.get(&url, &q).await?;
    if status != 200 {
        let text = v.to_string();
        return Err(
            if text.contains("NO_ROUTE_FOUND") || text.contains("MAP_MATCHING_FAILURE") {
                CallError::NoRoute(short(&v))
            } else {
                CallError::Fatal(format!("HTTP {status}: {}", short(&v)))
            },
        );
    }
    let route = v["routes"]
        .as_array()
        .and_then(|r| r.first())
        .ok_or_else(|| CallError::NoRoute(short(&v)))?;
    let sum = &route["summary"];
    let dur = sum["travelTimeInSeconds"]
        .as_f64()
        .ok_or_else(|| CallError::Fatal("no travelTimeInSeconds".into()))?;
    let len = sum["lengthInMeters"]
        .as_f64()
        .ok_or_else(|| CallError::Fatal("no lengthInMeters".into()))?;
    let mut modes_used: Vec<String> = Vec::new();
    for sec in route["sections"].as_array().cloned().unwrap_or_default() {
        if let Some(m) = sec["travelMode"].as_str() {
            if !modes_used.iter().any(|x| x == m) {
                modes_used.push(m.to_string());
            }
        }
    }
    let mut line = Vec::new();
    for leg in route["legs"].as_array().cloned().unwrap_or_default() {
        let pts: Vec<LatLng> = leg["points"]
            .as_array()
            .cloned()
            .unwrap_or_default()
            .iter()
            .filter_map(|p| {
                Some(LatLng::new(
                    p["latitude"].as_f64()?,
                    p["longitude"].as_f64()?,
                ))
            })
            .collect();
        append(&mut line, pts);
    }
    if line.len() < 2 {
        return Err(CallError::Fatal("route without points".into()));
    }
    // Guidance positions are TomTom's metres; scale them onto the line.
    let mut stretches = Vec::new();
    if h.stretches {
        let total = *cumulative_m(&line).last().unwrap_or(&0.0);
        let k = if len > 0.0 { total / len } else { 1.0 };
        let ins = route["guidance"]["instructions"]
            .as_array()
            .cloned()
            .unwrap_or_default();
        for w in ins.windows(2) {
            let (Some(a), Some(b), Some(ta), Some(tb)) = (
                w[0]["routeOffsetInMeters"].as_f64(),
                w[1]["routeOffsetInMeters"].as_f64(),
                w[0]["travelTimeInSeconds"].as_f64(),
                w[1]["travelTimeInSeconds"].as_f64(),
            ) else {
                continue;
            };
            if b > a && tb > ta {
                stretches.push(Stretch {
                    from_m: a * k,
                    to_m: b * k,
                    time_s: tb - ta,
                    base_time_s: None,
                });
            }
        }
    }
    Ok(RouteResult {
        duration_s: dur,
        distance_m: len,
        line,
        modes_used,
        stretches,
    })
}

/// Joins section/leg lines, dropping a repeated junction point.
fn append(line: &mut Vec<LatLng>, pts: Vec<LatLng>) {
    let skip = usize::from(matches!((line.last(), pts.first()), (Some(a), Some(b)) if a == b));
    line.extend(pts.into_iter().skip(skip));
}

fn short(v: &Value) -> String {
    let s = match v {
        Value::Null => "no details".to_string(),
        Value::String(s) => s.clone(),
        v => v.to_string(),
    };
    s.chars().take(300).collect()
}

/// Simulated provider: our own router with a known factor table.
pub struct Simulated {
    pub graph: Arc<Graph>,
    pub snap: SnapIndex,
    pub truth: FactorTable,
    pub speeds: SpeedConfig,
    pub bounds: SpeedBounds,
    pub noise: f64,
    pub jitter_m: f64,
    pub seed: u64,
}

impl Simulated {
    pub fn route(
        &self,
        o: LatLng,
        d: LatLng,
        dep: DateTime<FixedOffset>,
    ) -> Result<RouteResult, CallError> {
        let g = &*self.graph;
        let end = |p: LatLng| -> Result<Endpoint, CallError> {
            let s = self
                .snap
                .snap(g, p, Mode::Car, 500.0)
                .ok_or_else(|| CallError::NoRoute("no car road within 500 m".into()))?;
            Ok(Endpoint {
                edges: s.edges(g, Mode::Car),
                offroad_s: 0.0,
                point: s.point,
            })
        };
        let (src, dst) = (end(o)?, end(d)?);
        let w = TravelTime {
            mode: Mode::Car,
            cfg: &self.speeds,
            bounds: self.bounds,
            traffic: TrafficMode::Slot {
                factors: Some(&self.truth),
                roads: None,
                slot: slot_at(&dep),
            },
        };
        let path = with_workspace(g.num_edges(), |ws| {
            shortest_path(g, &w, ws, &src, &dst, &Default::default(), None)
        })
        .map_err(|e| CallError::Fatal(format!("{e:?}")))?
        .ok_or_else(|| CallError::NoRoute("no path".into()))?;
        let ff = TravelTime {
            traffic: TrafficMode::FreeFlow,
            ..w
        };
        let (mut dur, mut len, mut line) = (0.0, 0.0, Vec::new());
        // (first point, last point, time, free-flow time) per piece.
        let mut pieces: Vec<(usize, usize, f64, f64)> = Vec::new();
        for (e, a, b) in path.pieces() {
            let r = g.edge(e);
            let f = (b - a).max(0.0);
            let t = w.edge_time(e, r) as f64 * f;
            dur += t;
            len += r.length_m as f64 * f;
            let pts = g.edge_sub_points(e, a, b);
            let start = line.len()
                - usize::from(matches!((line.last(), pts.first()), (Some(x), Some(y)) if x == y));
            append(&mut line, pts);
            if f > 0.0 && line.len() > start + 1 {
                pieces.push((start, line.len() - 1, t, ff.edge_time(e, r) as f64 * f));
            }
        }
        let mut rng = Rng::new(
            self.seed
                ^ o.lat.to_bits()
                ^ d.lng.to_bits().rotate_left(17)
                ^ (dep.timestamp() as u64).rotate_left(31),
        );
        let noise = 1.0 + self.noise * (2.0 * rng.f64() - 1.0);
        dur *= noise;
        let k = 1.0 / 111_320.0;
        for p in &mut line {
            p.lat += self.jitter_m * k * (2.0 * rng.f64() - 1.0);
            p.lng += self.jitter_m * k * (2.0 * rng.f64() - 1.0);
        }
        let cum = cumulative_m(&line);
        let stretches = pieces
            .into_iter()
            .filter(|&(a, b, _, _)| cum[b] > cum[a])
            .map(|(a, b, t, f)| Stretch {
                from_m: cum[a],
                to_m: cum[b],
                time_s: t * noise,
                base_time_s: Some(f),
            })
            .collect();
        Ok(RouteResult {
            duration_s: dur,
            distance_m: len,
            line,
            modes_used: Vec::new(),
            stretches,
        })
    }
}

thread_local! {
    static WS: std::cell::RefCell<Option<Workspace>> = const { std::cell::RefCell::new(None) };
}

/// Runs `f` with this thread's search workspace (allocated once).
pub fn with_workspace<R>(num_edges: usize, f: impl FnOnce(&mut Workspace) -> R) -> R {
    WS.with(|c| {
        let mut slot = c.borrow_mut();
        f(slot.get_or_insert_with(|| Workspace::new(num_edges)))
    })
}

/// A plausible factor table for the simulated provider: congestion depth
/// by zone and class, shaped by a weekly profile (weekday peaks deepest,
/// nights slightly faster than our free-flow).
pub fn synthetic_truth() -> Vec<waypath_speeds::FactorRow> {
    use waypath_core::{DayType, RoadClass, Slot, ZoneType};
    let depth = |z: ZoneType, c: RoadClass| -> f64 {
        let zd = match z {
            ZoneType::MetroCore => 0.55,
            ZoneType::MetroPeriphery => 0.45,
            ZoneType::SecondaryCity => 0.3,
            ZoneType::Rural => 0.15,
        };
        let cd = match c {
            RoadClass::Toll => 0.6,
            RoadClass::Arterial => 1.0,
            RoadClass::Collector => 0.85,
            RoadClass::Local => 0.6,
            RoadClass::Minor => 0.4,
        };
        zd * cd
    };
    let profile = |s: Slot| -> f64 {
        let weekday = matches!(s.day_type, DayType::MonThu | DayType::Fri);
        let p: f64 = match s.index {
            0 => -0.1,
            1 => 0.1,
            2 => 0.6,
            3 | 4 => 1.0,
            5 => 0.7,
            6..=11 => 0.45,
            12 => 0.7,
            13 | 14 => 1.0,
            15 => 0.8,
            16 | 17 => 0.4,
            _ => 0.1,
        };
        if weekday {
            p
        } else {
            p * 0.55
        }
    };
    let mut rows = Vec::new();
    for d in DayType::ALL {
        for i in 0..Slot::PER_DAY as u8 {
            let slot = Slot::new(d, i).expect("in range");
            for z in ZoneType::ALL {
                for c in RoadClass::ALL {
                    rows.push(waypath_speeds::FactorRow {
                        zone: Some(z),
                        class: c,
                        slot,
                        factor: (1.0 - depth(z, c) * profile(slot)).clamp(0.1, 1.2),
                        n_obs: None,
                        high_confidence: true,
                    });
                }
            }
        }
    }
    rows
}

/// Small deterministic generator (SplitMix64), so samples and simulations
/// repeat exactly from a seed without an extra dependency.
pub mod rand_free {
    pub struct Rng(u64);

    impl Rng {
        pub fn new(seed: u64) -> Rng {
            Rng(seed ^ 0x9E37_79B9_7F4A_7C15)
        }
        pub fn u64(&mut self) -> u64 {
            self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        }
        /// Uniform in [0, 1).
        pub fn f64(&mut self) -> f64 {
            (self.u64() >> 11) as f64 / (1u64 << 53) as f64
        }
    }
}
