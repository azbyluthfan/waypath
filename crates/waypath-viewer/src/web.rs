//! HTTP routes. The page is a single embedded HTML file.

use crate::api::{self, ApiError, Client, IsoQuery, RouteQuery};
use crate::cases;
use crate::roads::RoadIndex;
use axum::extract::{Path, Query, State};
use axum::http::{header, StatusCode};
use axum::response::{Html, IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::Deserialize;
use serde_json::json;
use std::path::PathBuf;
use std::sync::Arc;

const INDEX: &str = include_str!("../static/index.html");
/// Roads returned per request at most.
const ROAD_LIMIT: usize = 25_000;

pub struct AppState {
    pub client: Client,
    pub roads: Option<RoadIndex>,
    /// Read on every request, so edits show up on page reload.
    pub cases: Option<PathBuf>,
}

impl IntoResponse for ApiError {
    fn into_response(self) -> Response {
        let status = match self.code.as_str() {
            "InvalidArgument" | "OutOfRange" => StatusCode::BAD_REQUEST,
            "NotFound" => StatusCode::NOT_FOUND,
            "FailedPrecondition" => StatusCode::PRECONDITION_FAILED,
            "DeadlineExceeded" => StatusCode::GATEWAY_TIMEOUT,
            _ => StatusCode::BAD_GATEWAY,
        };
        (status, Json(self)).into_response()
    }
}

pub fn router(state: Arc<AppState>) -> Router {
    Router::new()
        .route("/", get(|| async { Html(INDEX) }))
        .route("/api/info", get(info))
        .route("/api/route", post(route))
        .route("/api/isochrone", post(isochrone))
        .route("/api/roads", get(roads))
        .route("/api/cases", get(list_cases))
        .route("/api/cases/{i}/run", post(run_case))
        .with_state(state)
}

async fn info(State(s): State<Arc<AppState>>) -> Result<Response, ApiError> {
    let i = api::info(&s.client).await?;
    Ok(Json(json!({
        "server": i,
        "roads_layer": s.roads.is_some(),
        "cases_file": s.cases.as_ref().map(|p| p.display().to_string()),
    }))
    .into_response())
}

async fn route(
    State(s): State<Arc<AppState>>,
    Json(q): Json<RouteQuery>,
) -> Result<Response, ApiError> {
    Ok(Json(api::route(&s.client, &q).await?).into_response())
}

async fn isochrone(
    State(s): State<Arc<AppState>>,
    Json(q): Json<IsoQuery>,
) -> Result<Response, ApiError> {
    Ok(Json(api::isochrone(&s.client, &q).await?).into_response())
}

#[derive(Deserialize)]
struct BBoxQuery {
    /// min_lng,min_lat,max_lng,max_lat
    bbox: String,
}

async fn roads(State(s): State<Arc<AppState>>, Query(q): Query<BBoxQuery>) -> Response {
    let Some(idx) = &s.roads else {
        return (
            StatusCode::NOT_FOUND,
            Json(ApiError::bad_request(
                "start the viewer with --graph for the roads layer",
            )),
        )
            .into_response();
    };
    let v: Vec<f64> = q
        .bbox
        .split(',')
        .filter_map(|x| x.trim().parse().ok())
        .collect();
    let [a, b, c, d] = v[..] else {
        return ApiError::bad_request("bbox = min_lng,min_lat,max_lng,max_lat").into_response();
    };
    if (c - a) * (d - b) > 0.01 {
        return ApiError::bad_request("bbox too large: zoom in").into_response();
    }
    let (geojson, truncated) = idx.query([a, b, c, d], ROAD_LIMIT);
    (
        [(header::CACHE_CONTROL, "no-store")],
        Json(json!({ "geojson": geojson, "truncated": truncated })),
    )
        .into_response()
}

fn load_cases(s: &AppState) -> Result<Vec<cases::Case>, ApiError> {
    match &s.cases {
        None => Ok(Vec::new()),
        Some(p) => cases::load(p).map_err(|e| ApiError::bad_request(format!("{e:#}"))),
    }
}

async fn list_cases(State(s): State<Arc<AppState>>) -> Result<Response, ApiError> {
    Ok(Json(load_cases(&s)?).into_response())
}

async fn run_case(
    State(s): State<Arc<AppState>>,
    Path(i): Path<usize>,
) -> Result<Response, ApiError> {
    let all = load_cases(&s)?;
    let case = all
        .get(i)
        .ok_or_else(|| ApiError::bad_request(format!("no case {i}")))?;
    Ok(Json(cases::run_case(&s.client, case).await).into_response())
}
