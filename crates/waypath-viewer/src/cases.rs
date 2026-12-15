//! Route test cases: a TOML file of trips with expectations, run against a
//! live server. The map page shows them one by one; `waypath-viewer check`
//! runs them all and fails when any fails. Both use [`run_case`].
//!
//! ```toml
//! [[case]]
//! name = "Motorbike avoids the toll road"
//! mode = "motorbike"
//! from = [-6.2088, 106.8456]   # lat, lng
//! to = [-6.9175, 107.6191]
//! # departure = "2026-12-14T08:00:00+07:00"   # omitted = free-flow
//! [case.expect]
//! max_minutes = 300
//! avoids = ["toll"]
//! ```
//!
//! Expectations apply to the best (rank 1) path unless noted:
//!
//! | Key | Passes when |
//! |---|---|
//! | `min_minutes`, `max_minutes` | duration is within the bounds |
//! | `min_km`, `max_km` | distance is within the bounds |
//! | `uses = ["toll"]` | each listed road class is at least 5% of the distance |
//! | `avoids = ["toll"]` | each listed road class is under 0.1% of the distance |
//! | `min_paths` | at least this many paths (best plus alternatives) |
//! | `faster_than = "car"` | the same trip in that mode takes longer |
//! | `slower_than = "car"` | the same trip in that mode is quicker |
//! | `no_route = true` | the server finds no path (gRPC NOT_FOUND) |
//!
//! A case with no expectations passes when a route is found.

use crate::api::{self, ApiError, Client, RouteOut, RouteQuery};
use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};
use std::path::Path;

/// Classes that count as "used" from this share of distance.
pub const USES_MIN_SHARE: f64 = 0.05;
/// Classes that count as "avoided" below this share of distance.
pub const AVOIDS_MAX_SHARE: f64 = 0.001;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct CaseFile {
    #[serde(rename = "case", default)]
    cases: Vec<Case>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Case {
    pub name: String,
    /// Why this case exists, shown on the page.
    #[serde(default)]
    pub note: String,
    pub mode: String,
    /// [lat, lng]
    pub from: [f64; 2],
    /// [lat, lng]
    pub to: [f64; 2],
    #[serde(default)]
    pub departure: Option<String>,
    #[serde(default)]
    pub expect: Expect,
}

#[derive(Debug, Clone, Default, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Expect {
    pub min_minutes: Option<f64>,
    pub max_minutes: Option<f64>,
    pub min_km: Option<f64>,
    pub max_km: Option<f64>,
    #[serde(default)]
    pub uses: Vec<String>,
    #[serde(default)]
    pub avoids: Vec<String>,
    pub min_paths: Option<u32>,
    pub faster_than: Option<String>,
    pub slower_than: Option<String>,
    #[serde(default)]
    pub no_route: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct Check {
    pub what: String,
    pub ok: bool,
    pub detail: String,
}

#[derive(Debug, Serialize)]
pub struct CaseResult {
    pub name: String,
    pub pass: bool,
    pub checks: Vec<Check>,
    pub route: Option<RouteOut>,
    /// The same trip in the `faster_than` / `slower_than` mode.
    pub compare: Option<RouteOut>,
    /// A server error that was not expected.
    pub error: Option<String>,
}

pub fn load(path: &Path) -> Result<Vec<Case>> {
    let text = std::fs::read_to_string(path).with_context(|| path.display().to_string())?;
    parse(&text).with_context(|| format!("parsing {}", path.display()))
}

pub fn parse(text: &str) -> Result<Vec<Case>> {
    let f: CaseFile = toml::from_str(text)?;
    for c in &f.cases {
        api::parse_mode(&c.mode)
            .map_err(|e| anyhow::anyhow!("case '{}': {}", c.name, e.message))?;
        for m in [&c.expect.faster_than, &c.expect.slower_than]
            .into_iter()
            .flatten()
        {
            api::parse_mode(m).map_err(|e| anyhow::anyhow!("case '{}': {}", c.name, e.message))?;
        }
    }
    Ok(f.cases)
}

fn check(checks: &mut Vec<Check>, what: String, ok: bool, detail: String) {
    checks.push(Check { what, ok, detail });
}

pub async fn run_case(client: &Client, case: &Case) -> CaseResult {
    let e = &case.expect;
    let wanted_paths = e.min_paths.unwrap_or(3).max(1);
    let q = RouteQuery {
        from: case.from,
        to: case.to,
        mode: case.mode.clone(),
        alternatives: Some(wanted_paths),
        departure: case.departure.clone(),
    };
    let mut checks = Vec::new();
    let result = api::route(client, &q).await;

    let route = match result {
        Err(err) if e.no_route && err.is_not_found() => {
            check(&mut checks, "no route".into(), true, err.message);
            return finish(case, checks, None, None, None);
        }
        Err(err) => {
            let msg = format!("{}: {}", err.code, err.message);
            if e.no_route {
                check(&mut checks, "no route".into(), false, msg.clone());
            }
            return finish(case, checks, None, None, Some(msg));
        }
        Ok(r) => r,
    };
    let Some(best) = route.paths.first() else {
        return finish(
            case,
            checks,
            Some(route),
            None,
            Some("empty response".into()),
        );
    };
    if e.no_route {
        check(
            &mut checks,
            "no route".into(),
            false,
            format!("found {:.1} km", best.distance_m / 1000.0),
        );
    }
    let min = best.duration_s / 60.0;
    let km = best.distance_m / 1000.0;
    if e.min_minutes.is_some() || e.max_minutes.is_some() {
        let lo = e.min_minutes.unwrap_or(0.0);
        let hi = e.max_minutes.unwrap_or(f64::INFINITY);
        check(
            &mut checks,
            format!("duration {}", bounds(e.min_minutes, e.max_minutes, "min")),
            min >= lo && min <= hi,
            format!("{min:.1} min"),
        );
    }
    if e.min_km.is_some() || e.max_km.is_some() {
        let lo = e.min_km.unwrap_or(0.0);
        let hi = e.max_km.unwrap_or(f64::INFINITY);
        check(
            &mut checks,
            format!("distance {}", bounds(e.min_km, e.max_km, "km")),
            km >= lo && km <= hi,
            format!("{km:.1} km"),
        );
    }
    for c in &e.uses {
        let s = best.share(c);
        check(
            &mut checks,
            format!("uses {c}"),
            s >= USES_MIN_SHARE,
            format!("{:.0}% of distance", s * 100.0),
        );
    }
    for c in &e.avoids {
        let s = best.share(c);
        check(
            &mut checks,
            format!("avoids {c}"),
            s < AVOIDS_MAX_SHARE,
            format!("{:.1}% of distance", s * 100.0),
        );
    }
    if let Some(n) = e.min_paths {
        check(
            &mut checks,
            format!("at least {n} paths"),
            route.paths.len() as u32 >= n,
            format!("{} found", route.paths.len()),
        );
    }

    let mut compare = None;
    let comparison = e
        .faster_than
        .as_ref()
        .map(|m| (m, true))
        .or(e.slower_than.as_ref().map(|m| (m, false)));
    if let Some((other, faster)) = comparison {
        let oq = RouteQuery {
            mode: other.clone(),
            alternatives: Some(1),
            ..q.clone()
        };
        let what = format!("{} than {other}", if faster { "faster" } else { "slower" });
        match api::route(client, &oq).await {
            Ok(o) => {
                let om = o
                    .paths
                    .first()
                    .map_or(f64::INFINITY, |p| p.duration_s / 60.0);
                let ok = if faster { min < om } else { min > om };
                check(&mut checks, what, ok, format!("{min:.1} vs {om:.1} min"));
                compare = Some(o);
            }
            Err(ApiError { code, message }) if code == "NotFound" && faster => {
                check(&mut checks, what, true, format!("{other}: {message}"));
            }
            Err(err) => check(
                &mut checks,
                what,
                false,
                format!("{other}: {}", err.message),
            ),
        }
    }
    finish(case, checks, Some(route), compare, None)
}

fn bounds(lo: Option<f64>, hi: Option<f64>, unit: &str) -> String {
    match (lo, hi) {
        (Some(a), Some(b)) => format!("{a}-{b} {unit}"),
        (Some(a), None) => format!(">= {a} {unit}"),
        (None, Some(b)) => format!("<= {b} {unit}"),
        (None, None) => String::new(),
    }
}

fn finish(
    case: &Case,
    checks: Vec<Check>,
    route: Option<RouteOut>,
    compare: Option<RouteOut>,
    error: Option<String>,
) -> CaseResult {
    let pass = error.is_none() && checks.iter().all(|c| c.ok);
    CaseResult {
        name: case.name.clone(),
        pass,
        checks,
        route,
        compare,
        error,
    }
}

/// One line per case plus its failed checks, for the terminal.
pub fn report(r: &CaseResult) -> String {
    let mut s = format!("{} {}", if r.pass { "PASS" } else { "FAIL" }, r.name);
    if let Some(p) = r.route.as_ref().and_then(|x| x.paths.first()) {
        s += &format!(
            "  ({:.1} km, {:.1} min, {:.0} ms)",
            p.distance_m / 1000.0,
            p.duration_s / 60.0,
            r.route.as_ref().unwrap().elapsed_ms
        );
    }
    if let Some(e) = &r.error {
        s += &format!("\n    error: {e}");
    }
    for c in r.checks.iter().filter(|c| !r.pass || !c.ok) {
        s += &format!(
            "\n    {} {}: {}",
            if c.ok { "ok  " } else { "FAIL" },
            c.what,
            c.detail
        );
    }
    s
}
