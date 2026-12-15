//! JSON shapes for the map page, and the gRPC calls behind them.
//!
//! Coordinates are `[lat, lng]` everywhere in this JSON, as Leaflet uses them.
//! GeoJSON output follows GeoJSON (`[lng, lat]`).

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::HashMap;
use std::time::Instant;
use tonic::transport::Channel;
use waypath_proto::v1 as pb;
use waypath_proto::v1::waypath_client::WaypathClient;

pub type Client = WaypathClient<Channel>;

/// An error to show on the page: the gRPC code and message.
#[derive(Debug, Serialize)]
pub struct ApiError {
    pub code: String,
    pub message: String,
}

impl ApiError {
    pub fn bad_request(message: impl Into<String>) -> Self {
        ApiError {
            code: "InvalidArgument".into(),
            message: message.into(),
        }
    }

    pub fn is_not_found(&self) -> bool {
        self.code == "NotFound"
    }
}

impl From<tonic::Status> for ApiError {
    fn from(s: tonic::Status) -> Self {
        ApiError {
            code: format!("{:?}", s.code()),
            message: s.message().to_string(),
        }
    }
}

pub fn parse_mode(s: &str) -> Result<pb::Mode, ApiError> {
    Ok(match s {
        "walk" => pb::Mode::Walk,
        "cycle" => pb::Mode::Cycle,
        "motorbike" => pb::Mode::Motorbike,
        "car" => pb::Mode::Car,
        _ => return Err(ApiError::bad_request(format!("unknown mode '{s}'"))),
    })
}

/// `None` = free-flow. Otherwise an RFC 3339 departure time, e.g.
/// `2026-12-14T08:30:00+07:00`.
pub fn time_spec(departure: Option<&str>) -> Result<pb::TimeSpec, ApiError> {
    let spec = match departure.filter(|d| !d.is_empty()) {
        None => pb::time_spec::Spec::FreeFlow(true),
        Some(d) => {
            let t = chrono::DateTime::parse_from_rfc3339(d)
                .map_err(|e| ApiError::bad_request(format!("departure '{d}': {e}")))?;
            pb::time_spec::Spec::Departure(prost_types::Timestamp {
                seconds: t.timestamp(),
                nanos: 0,
            })
        }
    };
    Ok(pb::TimeSpec {
        spec: Some(spec),
        require_traffic: false,
    })
}

fn ll(p: [f64; 2]) -> Option<pb::LatLng> {
    Some(pb::LatLng {
        lat: p[0],
        lng: p[1],
    })
}

/// Traffic status, plus where the times came from when traffic applied,
/// e.g. `TRAFFIC_PARTIAL (road speeds 62%, free-flow 10%)`.
fn traffic_name(t: Option<&pb::TrafficInfo>) -> String {
    let Some(t) = t else {
        return String::new();
    };
    let name = pb::TrafficStatus::try_from(t.status)
        .map(|s| s.as_str_name().to_string())
        .unwrap_or_default();
    let applied = matches!(
        pb::TrafficStatus::try_from(t.status),
        Ok(pb::TrafficStatus::TrafficApplied | pb::TrafficStatus::TrafficPartial)
    );
    if applied {
        format!(
            "{name} (road speeds {:.0}%, free-flow {:.0}%)",
            t.road_speed_share * 100.0,
            t.free_flow_share * 100.0
        )
    } else {
        name
    }
}

/// Decodes a precision-6 encoded polyline into `[lat, lng]` points.
pub fn decode_polyline6(s: &str) -> Vec<[f64; 2]> {
    let bytes = s.as_bytes();
    let (mut i, mut lat, mut lng) = (0usize, 0i64, 0i64);
    let mut out = Vec::new();
    let next = |i: &mut usize| -> Option<i64> {
        let (mut result, mut shift) = (0i64, 0u32);
        loop {
            let b = (*bytes.get(*i)? as i64) - 63;
            *i += 1;
            result |= (b & 0x1f) << shift;
            shift += 5;
            if b < 0x20 {
                break;
            }
        }
        Some(if result & 1 != 0 {
            !(result >> 1)
        } else {
            result >> 1
        })
    };
    while i < bytes.len() {
        let (Some(dlat), Some(dlng)) = (next(&mut i), next(&mut i)) else {
            break;
        };
        lat += dlat;
        lng += dlng;
        out.push([lat as f64 / 1e6, lng as f64 / 1e6]);
    }
    out
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct RouteQuery {
    pub from: [f64; 2],
    pub to: [f64; 2],
    pub mode: String,
    #[serde(default)]
    pub alternatives: Option<u32>,
    #[serde(default)]
    pub departure: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct PathOut {
    pub rank: u32,
    pub duration_s: f64,
    pub distance_m: f64,
    pub overlap: f64,
    /// Share of distance per road class, largest first.
    pub shares: Vec<(String, f64)>,
    pub coords: Vec<[f64; 2]>,
}

impl PathOut {
    pub fn share(&self, class: &str) -> f64 {
        self.shares
            .iter()
            .find(|(c, _)| c == class)
            .map_or(0.0, |(_, s)| *s)
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct RouteOut {
    pub mode: String,
    pub paths: Vec<PathOut>,
    pub traffic: String,
    pub graph_version: String,
    pub elapsed_ms: f64,
}

pub async fn route(client: &Client, q: &RouteQuery) -> Result<RouteOut, ApiError> {
    let req = pb::RouteRequest {
        origin: ll(q.from),
        destination: ll(q.to),
        mode: parse_mode(&q.mode)? as i32,
        time: Some(time_spec(q.departure.as_deref())?),
        alternatives: Some(pb::AlternativeOptions {
            max_paths: q.alternatives.unwrap_or(3),
            ..Default::default()
        }),
        include_geometry: true,
    };
    let t = Instant::now();
    let r = client.clone().route(req).await?.into_inner();
    let elapsed_ms = t.elapsed().as_secs_f64() * 1000.0;
    let paths = r
        .paths
        .iter()
        .map(|p| {
            let mut shares: Vec<(String, f64)> = p
                .road_class_shares
                .iter()
                .map(|s| (s.road_class.clone(), s.share))
                .collect();
            shares.sort_by(|a, b| b.1.total_cmp(&a.1));
            PathOut {
                rank: p.rank,
                duration_s: p.duration_s,
                distance_m: p.distance_m,
                overlap: p.overlap_with_best,
                shares,
                coords: decode_polyline6(&p.polyline6),
            }
        })
        .collect();
    Ok(RouteOut {
        mode: q.mode.clone(),
        paths,
        traffic: traffic_name(r.traffic.as_ref()),
        graph_version: r.versions.map(|v| v.graph_version).unwrap_or_default(),
        elapsed_ms,
    })
}

#[derive(Debug, Clone, Deserialize)]
pub struct IsoQuery {
    pub center: [f64; 2],
    pub mode: String,
    /// `outbound` (default) or `inbound`.
    #[serde(default)]
    pub direction: Option<String>,
    pub minutes: Vec<u32>,
    /// `h3` (default) or `polygon`.
    #[serde(default)]
    pub format: Option<String>,
    #[serde(default)]
    pub h3_resolution: Option<u32>,
    #[serde(default)]
    pub departure: Option<String>,
}

#[derive(Debug, Serialize)]
pub struct IsoOut {
    /// One feature per H3 cell (property `minutes`: the smallest band that
    /// reaches it) or per contour polygon.
    pub geojson: Value,
    /// Per band: H3 cells reached, or GeoJSON bytes for polygons.
    pub sizes: Vec<(u32, usize)>,
    pub traffic: String,
    pub elapsed_ms: f64,
}

pub async fn isochrone(client: &Client, q: &IsoQuery) -> Result<IsoOut, ApiError> {
    let inbound = match q.direction.as_deref() {
        None | Some("outbound") => false,
        Some("inbound") => true,
        Some(d) => return Err(ApiError::bad_request(format!("unknown direction '{d}'"))),
    };
    let polygon = match q.format.as_deref() {
        None | Some("h3") => false,
        Some("polygon") => true,
        Some(f) => return Err(ApiError::bad_request(format!("unknown format '{f}'"))),
    };
    let req = pb::IsochroneRequest {
        request_id: String::new(),
        center: ll(q.center),
        mode: parse_mode(&q.mode)? as i32,
        direction: if inbound {
            pb::Direction::Inbound
        } else {
            pb::Direction::Outbound
        } as i32,
        durations_s: q.minutes.iter().map(|m| m * 60).collect(),
        time: Some(time_spec(q.departure.as_deref())?),
        format: if polygon {
            pb::GeometryFormat::Geojson
        } else {
            pb::GeometryFormat::H3
        } as i32,
        h3_resolution: q.h3_resolution.unwrap_or(0),
        simplify_tolerance_m: 0.0,
    };
    let t = Instant::now();
    let r = client.clone().isochrone(req).await?.into_inner();
    let elapsed_ms = t.elapsed().as_secs_f64() * 1000.0;

    let mut features = Vec::new();
    let mut sizes = Vec::new();
    if polygon {
        // Largest first, so smaller bands draw on top.
        let mut cs = r.contours.clone();
        cs.sort_by_key(|c| std::cmp::Reverse(c.duration_s));
        for c in &cs {
            sizes.push((c.duration_s / 60, c.geometry.len()));
            let geom: Value = serde_json::from_slice(&c.geometry).unwrap_or(Value::Null);
            features.push(json!({
                "type": "Feature",
                "properties": { "minutes": c.duration_s / 60 },
                "geometry": geom,
            }));
        }
    } else {
        let mut first: HashMap<u64, u32> = HashMap::new();
        for c in &r.contours {
            sizes.push((c.duration_s / 60, c.h3_cells.len()));
            for &cell in &c.h3_cells {
                let m = first.entry(cell).or_insert(c.duration_s);
                *m = (*m).min(c.duration_s);
            }
        }
        for (cell, secs) in first {
            let Ok(ci) = h3o::CellIndex::try_from(cell) else {
                continue;
            };
            let mut ring: Vec<[f64; 2]> =
                ci.boundary().iter().map(|p| [p.lng(), p.lat()]).collect();
            if let Some(&f) = ring.first() {
                ring.push(f);
            }
            features.push(json!({
                "type": "Feature",
                "properties": { "minutes": secs / 60, "cell": ci.to_string() },
                "geometry": { "type": "Polygon", "coordinates": [ring] },
            }));
        }
    }
    sizes.sort_unstable();
    Ok(IsoOut {
        geojson: json!({ "type": "FeatureCollection", "features": features }),
        sizes,
        traffic: traffic_name(r.traffic.as_ref()),
        elapsed_ms,
    })
}

#[derive(Debug, Serialize)]
pub struct InfoOut {
    pub graph_version: String,
    pub factor_version: String,
    pub road_speeds_version: String,
    pub traffic_available: bool,
    pub factor_status: String,
    /// [min_lat, min_lng, max_lat, max_lng]
    pub coverage: [f64; 4],
}

pub async fn info(client: &Client) -> Result<InfoOut, ApiError> {
    let r = client.clone().info(pb::InfoRequest {}).await?.into_inner();
    let v = r.versions.unwrap_or_default();
    let (a, b) = (
        r.coverage_min.unwrap_or_default(),
        r.coverage_max.unwrap_or_default(),
    );
    Ok(InfoOut {
        graph_version: v.graph_version,
        factor_version: v.factor_version,
        road_speeds_version: v.road_speeds_version,
        traffic_available: r.traffic_available,
        factor_status: r.factor_status,
        coverage: [a.lat, a.lng, b.lat, b.lng],
    })
}
