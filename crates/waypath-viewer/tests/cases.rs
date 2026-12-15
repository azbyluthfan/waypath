//! The case runner against a real gRPC server on the synthetic grid of
//! `waypath_server::testgrid` (gang in row 5, one-way column 3 southbound for
//! motor vehicles, toll row 9 for cars), plus the roads layer and polyline
//! decoding.

use std::sync::Arc;
use tonic::transport::Channel;
use waypath_proto::v1::waypath_client::WaypathClient;
use waypath_server::testgrid::{at, spawn_grid_server};
use waypath_viewer::api::{self, decode_polyline6, Client, IsoQuery};
use waypath_viewer::cases::{self, run_case};
use waypath_viewer::roads::RoadIndex;

fn p(r: usize, c: usize) -> String {
    let x = at(r, c);
    format!("[{}, {}]", x.lat, x.lng)
}

/// Cases whose expectations are true on the grid.
fn passing_cases() -> String {
    format!(
        r#"
[[case]]
name = "motorbike uses the gang and beats the car"
mode = "motorbike"
from = {gang_w}
to = {gang_e}
[case.expect]
faster_than = "car"
max_km = 1.05

[[case]]
name = "car goes around the gang"
mode = "car"
from = {gang_w}
to = {gang_e}
[case.expect]
min_km = 1.1

[[case]]
name = "car cannot go north on the one-way column"
mode = "car"
from = {col_s}
to = {col_n}
[case.expect]
min_km = 0.9

[[case]]
name = "walking north on the one-way column is direct"
mode = "walk"
from = {col_s}
to = {col_n}
[case.expect]
max_km = 0.8
slower_than = "car"

[[case]]
name = "car takes the toll row"
mode = "car"
from = {toll_w}
to = {toll_e}
[case.expect]
uses = ["toll"]
max_minutes = 2

[[case]]
name = "motorbike avoids the toll row"
mode = "motorbike"
from = {toll_w}
to = {toll_e}
[case.expect]
avoids = ["toll"]
min_paths = 2
"#,
        gang_w = p(5, 0),
        gang_e = p(5, 9),
        col_s = p(8, 3),
        col_n = p(1, 3),
        toll_w = p(9, 0),
        toll_e = p(9, 9),
    )
}

/// Cases whose expectations are false on the grid: the runner must say so.
fn failing_cases() -> String {
    format!(
        r#"
[[case]]
name = "wrong: motorbike uses the toll row"
mode = "motorbike"
from = {toll_w}
to = {toll_e}
[case.expect]
uses = ["toll"]

[[case]]
name = "wrong: car beats motorbike through the gang"
mode = "car"
from = {gang_w}
to = {gang_e}
[case.expect]
faster_than = "motorbike"

[[case]]
name = "wrong: no route between connected points"
mode = "walk"
from = {gang_w}
to = {gang_e}
[case.expect]
no_route = true

[[case]]
name = "wrong: far too short"
mode = "car"
from = {toll_w}
to = {col_n}
[case.expect]
max_km = 0.2
"#,
        gang_w = p(5, 0),
        gang_e = p(5, 9),
        toll_w = p(9, 0),
        toll_e = p(9, 9),
        col_n = p(1, 3),
    )
}

async fn client(dir: &std::path::Path) -> Client {
    let url = spawn_grid_server(dir).await;
    WaypathClient::new(Channel::from_shared(url).unwrap().connect_lazy())
}

#[tokio::test]
async fn true_expectations_pass() {
    let dir = tempfile::tempdir().unwrap();
    let c = client(dir.path()).await;
    let all = cases::parse(&passing_cases()).unwrap();
    assert_eq!(all.len(), 6);
    for case in &all {
        let r = run_case(&c, case).await;
        assert!(r.pass, "{}", cases::report(&r));
        assert!(!r.checks.is_empty(), "{} checked nothing", case.name);
    }
}

#[tokio::test]
async fn false_expectations_fail() {
    let dir = tempfile::tempdir().unwrap();
    let c = client(dir.path()).await;
    for case in &cases::parse(&failing_cases()).unwrap() {
        let r = run_case(&c, case).await;
        assert!(!r.pass, "should fail:\n{}", cases::report(&r));
        assert!(
            r.checks.iter().any(|k| !k.ok),
            "{}: no failed check",
            case.name
        );
    }
}

#[test]
fn bad_case_files_are_rejected() {
    assert!(cases::parse("[[case]]\nname='x'\nmode='plane'\nfrom=[0,0]\nto=[0,0]").is_err());
    assert!(cases::parse(
        "[[case]]\nname='x'\nmode='car'\nfrom=[0,0]\nto=[0,0]\n[case.expect]\nmax_mins=3"
    )
    .is_err());
    assert!(cases::parse(
        "[[case]]\nname='x'\nmode='car'\nfrom=[0,0]\nto=[0,0]\n[case.expect]\nfaster_than='jet'"
    )
    .is_err());
}

#[test]
fn java_cases_file_parses() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/cases/java.toml");
    let all = cases::load(&path).unwrap();
    assert!(all.len() >= 10);
}

#[tokio::test]
async fn isochrone_geojson_has_one_feature_per_cell() {
    let dir = tempfile::tempdir().unwrap();
    let c = client(dir.path()).await;
    let center = at(4, 4);
    let q = IsoQuery {
        center: [center.lat, center.lng],
        mode: "walk".into(),
        direction: None,
        minutes: vec![2, 4],
        format: None,
        h3_resolution: Some(10),
        departure: None,
    };
    let r = api::isochrone(&c, &q).await.unwrap();
    let feats = r.geojson["features"].as_array().unwrap();
    let largest = r.sizes.iter().map(|s| s.1).max().unwrap();
    assert_eq!(
        feats.len(),
        largest,
        "cells are cumulative; each drawn once"
    );
    assert!(feats.iter().any(|f| f["properties"]["minutes"] == 2));
    assert!(feats.iter().any(|f| f["properties"]["minutes"] == 4));

    let poly = api::isochrone(
        &c,
        &IsoQuery {
            format: Some("polygon".into()),
            ..q
        },
    )
    .await
    .unwrap();
    assert_eq!(poly.geojson["features"].as_array().unwrap().len(), 2);
}

#[test]
fn roads_layer_shows_access_per_mode() {
    let g = Arc::new(waypath_server::testgrid::graph());
    let idx = RoadIndex::new(g);
    let (a, b) = (at(9, 0), at(0, 9));
    let (fc, truncated) = idx.query(
        [a.lng - 0.01, a.lat - 0.01, b.lng + 0.01, b.lat + 0.01],
        10_000,
    );
    assert!(!truncated);
    let feats = fc["features"].as_array().unwrap();
    assert_eq!(feats.len(), 2 * 10 * 9);
    let count = |pred: &dyn Fn(&serde_json::Value) -> bool| {
        feats.iter().filter(|f| pred(&f["properties"])).count()
    };
    assert_eq!(
        count(&|p| p["class"] == "toll" && p["motorbike"] == "none"),
        9
    );
    assert_eq!(
        count(&|p| p["car"] == "none" && p["motorbike"] == "both"),
        9
    );
    assert_eq!(count(&|p| p["car"] == "fwd" && p["walk"] == "both"), 9);
    let (_, cut) = idx.query([a.lng - 0.01, a.lat - 0.01, b.lng + 0.01, b.lat + 0.01], 5);
    assert!(cut);
}

#[test]
fn polyline_roundtrip() {
    let pts = [at(0, 0), at(3, 7), at(9, 2)];
    let enc = waypath_geometry::polyline::encode6(&pts);
    let dec = decode_polyline6(&enc);
    assert_eq!(dec.len(), 3);
    for (a, b) in pts.iter().zip(&dec) {
        assert!((a.lat - b[0]).abs() < 1e-6 && (a.lng - b[1]).abs() < 1e-6);
    }
}
