//! HERE and TomTom adapters against mock servers shaped like the public
//! APIs, and the runner's retries, budget and log.

mod common;

use axum::extract::{Query, State};
use axum::http::{HeaderMap, StatusCode};
use axum::routing::get;
use axum::{Json, Router};
use serde_json::{json, Value};
use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::Duration;
use tripcast::config::Config;
use tripcast::decompose::Context;
use tripcast::flexpoly;
use tripcast::provider::{CallError, Http, Provider};
use tripcast::run::{run, RunOptions};
use tripcast::store::{read_calls, CallStatus, Job, Pair};
use tripcast::usage::Ledger;
use waypath_core::{DayType, LatLng, Slot, ZoneType};
use waypath_speeds::SpeedConfig;

#[derive(Clone, Default)]
struct Mock {
    hits: Arc<AtomicUsize>,
    /// Answer 429 to the first this many requests.
    limited: usize,
}

/// A route along grid row 5 from column 2 to 12 (3 km), in two sections.
fn row_line() -> Vec<LatLng> {
    (2..=12).map(|c| common::at(5, c)).collect()
}

async fn here(
    State(m): State<Mock>,
    Query(q): Query<HashMap<String, String>>,
) -> (StatusCode, HeaderMap, Json<Value>) {
    let n = m.hits.fetch_add(1, Ordering::SeqCst);
    let mut h = HeaderMap::new();
    if q.get("apiKey").map(String::as_str) != Some("secret-key") {
        let sent = q.get("apiKey").cloned().unwrap_or_default();
        return (
            StatusCode::UNAUTHORIZED,
            h,
            Json(
                json!({"error": "Unauthorized", "error_description": format!("apiKey {sent} invalid")}),
            ),
        );
    }
    if n < m.limited {
        h.insert("retry-after", "0".parse().unwrap());
        return (
            StatusCode::TOO_MANY_REQUESTS,
            h,
            Json(json!({"error": "Too Many Requests"})),
        );
    }
    assert_eq!(q.get("transportMode").map(String::as_str), Some("car"));
    assert!(q
        .get("departureTime")
        .is_some_and(|d| d.ends_with("+07:00")));
    if q.get("destination").map(String::as_str) == Some("0.000000,0.000000") {
        return (
            StatusCode::OK,
            h,
            Json(
                json!({"routes": [], "notices": [{"title": "Route calculation failed", "code": "couldNotMatchDestination"}]}),
            ),
        );
    }
    let line = row_line();
    let (a, b) = line.split_at(6);
    let mut b = b.to_vec();
    b.insert(0, a[5]);
    let body = json!({"routes": [{"id": "r", "sections": [
        {"type": "vehicle", "summary": {"duration": 200, "length": 1500, "baseDuration": 150}, "polyline": flexpoly::encode(a, 5)},
        {"type": "vehicle", "summary": {"duration": 220, "length": 1500, "baseDuration": 150}, "polyline": flexpoly::encode(&b, 5)}
    ]}]});
    (StatusCode::OK, h, Json(body))
}

async fn tomtom(
    axum::extract::Path(route): axum::extract::Path<String>,
    Query(q): Query<HashMap<String, String>>,
) -> (StatusCode, Json<Value>) {
    assert_eq!(q.get("traffic").map(String::as_str), Some("true"));
    assert!(q.contains_key("departAt"));
    if route.starts_with("0.000000,0.000000") {
        return (
            StatusCode::BAD_REQUEST,
            Json(
                json!({"formatVersion": "0.0.12", "error": {"description": "Engine error while executing route request: NO_ROUTE_FOUND"}, "detailedError": {"code": "NO_ROUTE_FOUND"}}),
            ),
        );
    }
    let pts: Vec<Value> = row_line()
        .iter()
        .map(|p| json!({"latitude": p.lat, "longitude": p.lng}))
        .collect();
    (
        StatusCode::OK,
        Json(
            json!({"routes": [{"summary": {"lengthInMeters": 3000, "travelTimeInSeconds": 420, "trafficDelayInSeconds": 60}, "legs": [{"points": pts}]}]}),
        ),
    )
}

async fn serve(m: Mock) -> String {
    let app = Router::new()
        .route("/v8/routes", get(here))
        .with_state(m)
        .route("/routing/1/calculateRoute/{route}/json", get(tomtom));
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = l.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(l, app).await.unwrap() });
    format!("http://{addr}")
}

fn dep() -> chrono::DateTime<chrono::FixedOffset> {
    chrono::DateTime::parse_from_rfc3339("2027-03-01T08:30:00+07:00").unwrap()
}

#[tokio::test]
async fn here_parses_sections_and_reports_failures() {
    let url = serve(Mock::default()).await;
    let p =
        Provider::Here(Http::new(&url, "", "secret-key".into(), Duration::from_secs(5)).unwrap());
    let r = p
        .route(common::at(5, 2), common::at(5, 12), dep())
        .await
        .unwrap();
    assert_eq!(r.duration_s, 420.0);
    assert_eq!(r.distance_m, 3000.0);
    assert_eq!(r.line.len(), 11); // the shared section point appears once
    let none = p
        .route(common::at(5, 2), LatLng::new(0.0, 0.0), dep())
        .await;
    assert!(matches!(none, Err(CallError::NoRoute(m)) if m.contains("couldNotMatchDestination")));

    let bad = Provider::Here(Http::new(&url, "", "wrong".into(), Duration::from_secs(5)).unwrap());
    match bad.route(common::at(5, 2), common::at(5, 12), dep()).await {
        Err(CallError::Fatal(m)) => assert!(m.contains("API key")),
        other => panic!("{other:?}"),
    }
}

#[tokio::test]
async fn tomtom_parses_points_and_no_route() {
    let url = serve(Mock::default()).await;
    let p = Provider::TomTom(Http::new(&url, "", "k".into(), Duration::from_secs(5)).unwrap());
    let r = p
        .route(common::at(5, 2), common::at(5, 12), dep())
        .await
        .unwrap();
    assert_eq!(
        (r.duration_s, r.distance_m, r.line.len()),
        (420.0, 3000.0, 11)
    );
    assert!(matches!(
        p.route(LatLng::new(0.0, 0.0), common::at(5, 12), dep())
            .await,
        Err(CallError::NoRoute(_))
    ));
}

fn job(pair: u32, idx: u8) -> Job {
    let slot = Slot::new(DayType::MonThu, idx).unwrap();
    Job {
        job_id: format!("c:here:{pair}:{}", slot.ordinal()),
        campaign: "c".into(),
        provider: "here".into(),
        pair_id: pair,
        slot,
        departure: "2020-01-06T08:30:00+07:00".into(), // in the past: rolled forward
        priority: 0,
    }
}

fn pair(id: u32, dest: LatLng) -> Pair {
    Pair {
        pair_id: id,
        stratum: "short".into(),
        origin: common::at(5, 2),
        destination: dest,
        origin_zone: ZoneType::MetroCore,
        dest_zone: ZoneType::MetroCore,
        route_km: 3.0,
        free_flow_min: 5.0,
        sample_seed: 0,
        graph_version: "grid".into(),
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn runner_retries_budgets_logs_and_resumes() {
    let m = Mock {
        limited: 2,
        ..Default::default()
    };
    let url = serve(m.clone()).await;
    let ctx = Arc::new(Context::new(common::grid(), SpeedConfig::default()));
    let dir = tempfile::tempdir().unwrap();
    let mut cfg = Config::default();
    cfg.run.max_per_second = 1000.0;
    cfg.run.concurrency = 1;
    cfg.run.usage_file = Some(dir.path().join("usage.jsonl"));
    let pairs = vec![pair(1, common::at(5, 12)), pair(2, LatLng::new(0.0, 0.0))];
    let jobs = vec![job(1, 3), job(2, 3), job(1, 4)];
    let calls = dir.path().join("calls.jsonl");
    let here = || {
        Provider::Here(Http::new(&url, "", "secret-key".into(), Duration::from_secs(5)).unwrap())
    };

    // Budget of 4 requests: job 1 needs 3 (two 429s), job 2 one (no route).
    let s = run(
        &jobs,
        &pairs,
        here(),
        ctx.clone(),
        &cfg,
        &calls,
        RunOptions {
            max_calls: Some(4),
            dry_run: false,
        },
    )
    .await
    .unwrap();
    assert_eq!((s.ok, s.no_route, s.requests), (1, 1, 4));
    assert!(s.stopped.unwrap().contains("budget"));
    let log = read_calls(&calls).unwrap();
    assert_eq!(log.len(), 2);
    let ok = log.iter().find(|c| c.status == CallStatus::Ok).unwrap();
    assert_eq!(ok.requests, 3);
    assert_eq!(ok.duration_s, Some(420.0));
    assert!(ok.departure.ends_with("+07:00") && ok.departure.as_str() > "2026");
    assert!(ok.coverage() > 0.95, "{}", ok.coverage());
    // The route runs along row 5, a local road in metro_core: one cell.
    assert_eq!(ok.cells.len(), 1);
    assert!((ok.cells[0].length_m - 3000.0).abs() < 5.0);
    assert!(ok.polyline6.is_none());

    // A second run does only what is left.
    let s = run(
        &jobs,
        &pairs,
        here(),
        ctx.clone(),
        &cfg,
        &calls,
        RunOptions {
            max_calls: None,
            dry_run: false,
        },
    )
    .await
    .unwrap();
    assert_eq!((s.pending, s.ok, s.requests), (1, 1, 1));
    assert_eq!(read_calls(&calls).unwrap().len(), 3);
    let now = chrono::Utc::now();
    assert_eq!(
        tripcast::run::month_usage(&read_calls(&calls).unwrap(), "here", now),
        5
    );
    let ledger = Ledger::open(&dir.path().join("usage.jsonl")).unwrap();
    assert_eq!(ledger.used("here", now).unwrap(), 5);

    // Another campaign with its own call log shares the ledger: with a limit
    // of 7, it gets 2 requests, then stops mid-run.
    cfg.providers.here.monthly_limit = 7;
    let calls2 = dir.path().join("calls_other.jsonl");
    let jobs2: Vec<Job> = (5..10).map(|i| job(1, i)).collect();
    let s = run(
        &jobs2,
        &pairs,
        here(),
        ctx.clone(),
        &cfg,
        &calls2,
        RunOptions {
            max_calls: None,
            dry_run: false,
        },
    )
    .await
    .unwrap();
    assert_eq!((s.month_used_before, s.ok, s.requests), (5, 2, 2));
    assert!(s.stopped.unwrap().contains("monthly limit of 7"));
    assert_eq!(ledger.used("here", now).unwrap(), 7);

    // Used up: nothing runs, nothing is recorded.
    let s = run(
        &jobs2,
        &pairs,
        here(),
        ctx,
        &cfg,
        &calls2,
        RunOptions {
            max_calls: None,
            dry_run: false,
        },
    )
    .await
    .unwrap();
    assert_eq!(s.started, 0);
    assert!(s.stopped.unwrap().contains("monthly limit"));
    assert_eq!(ledger.used("here", now).unwrap(), 7);
    assert_eq!(m.hits.load(Ordering::SeqCst), 7);
}

#[tokio::test(flavor = "multi_thread")]
async fn bad_key_stops_the_run() {
    let url = serve(Mock::default()).await;
    let ctx = Arc::new(Context::new(common::grid(), SpeedConfig::default()));
    let dir = tempfile::tempdir().unwrap();
    let mut cfg = Config::default();
    cfg.run.max_per_second = 1000.0;
    cfg.run.concurrency = 1;
    cfg.run.usage_file = Some(dir.path().join("usage.jsonl"));
    let pairs = vec![pair(1, common::at(5, 12))];
    let jobs: Vec<Job> = (0..10).map(|i| job(1, i)).collect();
    let calls = dir.path().join("calls.jsonl");
    let p =
        Provider::Here(Http::new(&url, "", "bad-key-123".into(), Duration::from_secs(5)).unwrap());
    let s = run(
        &jobs,
        &pairs,
        p,
        ctx,
        &cfg,
        &calls,
        RunOptions {
            max_calls: None,
            dry_run: false,
        },
    )
    .await
    .unwrap();
    assert!(s.started < 10);
    assert!(s.stopped.unwrap().contains("API key"));
    let log = read_calls(&calls).unwrap();
    // The key never reaches the log.
    assert!(!log.is_empty());
    for c in &log {
        let e = c.error.clone().unwrap_or_default();
        assert!(
            e.contains("apiKey ***") && !e.contains("bad-key-123"),
            "{e}"
        );
        assert_eq!(c.status, CallStatus::Failed);
    }
}
