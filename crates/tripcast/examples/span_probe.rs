//! Probe: do provider routes carry per-stretch historical speeds?
//!
//! For each pair and departure, calls HERE (`spans=dynamicSpeedInfo`) or
//! TomTom (guidance instructions), each request recorded in the usage ledger
//! first. Responses stay in memory; only speed statistics are printed (no
//! route lines). Two departures (night and peak) on the same pairs show
//! whether the per-stretch speeds depend on the departure time.
//!
//! span_probe <tripcast.toml> <pairs.parquet> <here|tomtom> <n_pairs> <dep rfc3339>...
use std::time::Duration;
use tripcast::config::Config;
use tripcast::usage::{Ledger, Reserve};

fn scrub(s: &str, key: &str) -> String {
    s.replace(key, "<key>")
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let a: Vec<String> = std::env::args().collect();
    let cfg = Config::load(std::path::Path::new(&a[1]))?;
    let pairs = tripcast::store::read_pairs(std::path::Path::new(&a[2]))?;
    let name = a[3].as_str();
    let n: usize = a[4].parse()?;
    let deps: Vec<_> = a[5..]
        .iter()
        .map(|d| chrono::DateTime::parse_from_rfc3339(d))
        .collect::<Result<_, _>>()?;
    let (key, limit) = match name {
        "here" => (
            std::env::var("HERE_API_KEY")?,
            cfg.providers.here.monthly_limit,
        ),
        "tomtom" => (
            std::env::var("TOMTOM_API_KEY")?,
            cfg.providers.tomtom.monthly_limit,
        ),
        _ => anyhow::bail!("provider must be here or tomtom"),
    };
    let ledger = Ledger::open(&tripcast::usage::default_path()?)?;
    let http = reqwest::Client::builder()
        .timeout(Duration::from_secs(30))
        .build()?;

    // Metro pairs of 5-25 km: long enough to cross several roads.
    let chosen: Vec<_> = pairs
        .iter()
        .filter(|p| (5.0..25.0).contains(&p.route_km))
        .take(n)
        .collect();

    println!("provider,pair,departure,route_km,total_min,stretches,len_weighted_traffic_kmh,len_weighted_base_kmh,ratio_p10,ratio_p50,ratio_p90,extra");
    for p in chosen {
        for dep in &deps {
            match ledger.reserve(name, limit, &format!("span-probe:{name}:{}", p.pair_id))? {
                Reserve::Granted => {}
                r => anyhow::bail!("ledger refused: {r:?}"),
            }
            let o = format!("{:.6},{:.6}", p.origin.lat, p.origin.lng);
            let d = format!("{:.6},{:.6}", p.destination.lat, p.destination.lng);
            let resp = if name == "here" {
                http.get("https://router.hereapi.com/v8/routes")
                    .query(&[
                        ("transportMode", "car"),
                        ("origin", o.as_str()),
                        ("destination", d.as_str()),
                        ("departureTime", &dep.to_rfc3339()),
                        ("return", "summary,polyline"),
                        ("spans", "dynamicSpeedInfo,length,duration"),
                        ("apiKey", key.as_str()),
                    ])
                    .send()
                    .await
            } else {
                http.get(format!(
                    "https://api.tomtom.com/routing/1/calculateRoute/{o}:{d}/json"
                ))
                .query(&[
                    ("traffic", "true"),
                    ("departAt", &dep.to_rfc3339()),
                    ("travelMode", "car"),
                    ("instructionsType", "coded"),
                    ("computeTravelTimeFor", "all"),
                    ("key", key.as_str()),
                ])
                .send()
                .await
            };
            let resp = match resp {
                Ok(r) => r,
                Err(e) => {
                    println!(
                        "{name},{},{dep},error,{}",
                        p.pair_id,
                        scrub(&e.to_string(), &key)
                    );
                    continue;
                }
            };
            let status = resp.status();
            let body: serde_json::Value = resp.json().await.unwrap_or_default();
            if !status.is_success() {
                let msg = scrub(&body.to_string(), &key);
                println!(
                    "{name},{},{dep},http {status},{}",
                    p.pair_id,
                    &msg[..msg.len().min(300)]
                );
                continue;
            }
            // (length m, traffic speed m/s, base speed m/s or NaN)
            let mut st: Vec<(f64, f64, f64)> = Vec::new();
            let (km, mins, extra);
            if name == "here" {
                let sec = &body["routes"][0]["sections"][0];
                km = sec["summary"]["length"].as_f64().unwrap_or(0.0) / 1000.0;
                mins = sec["summary"]["duration"].as_f64().unwrap_or(0.0) / 60.0;
                let spans = sec["spans"].as_array().cloned().unwrap_or_default();
                for s in &spans {
                    let len = s["length"].as_f64().unwrap_or(0.0);
                    let ds = &s["dynamicSpeedInfo"];
                    let ts = ds["trafficSpeed"].as_f64().unwrap_or(f64::NAN);
                    let bs = ds["baseSpeed"].as_f64().unwrap_or(f64::NAN);
                    if len > 0.0 {
                        st.push((len, ts, bs));
                    }
                }
                extra = format!(
                    "base_min={:.1} span_keys={:?}",
                    sec["summary"]["baseDuration"].as_f64().unwrap_or(f64::NAN) / 60.0,
                    spans
                        .first()
                        .map(|s| s.as_object().map(|o| o.keys().cloned().collect::<Vec<_>>())),
                );
            } else {
                let r = &body["routes"][0];
                let sm = &r["summary"];
                km = sm["lengthInMeters"].as_f64().unwrap_or(0.0) / 1000.0;
                mins = sm["travelTimeInSeconds"].as_f64().unwrap_or(0.0) / 60.0;
                let ins = r["guidance"]["instructions"]
                    .as_array()
                    .cloned()
                    .unwrap_or_default();
                for w in ins.windows(2) {
                    let len = w[1]["routeOffsetInMeters"].as_f64().unwrap_or(0.0)
                        - w[0]["routeOffsetInMeters"].as_f64().unwrap_or(0.0);
                    let t = w[1]["travelTimeInSeconds"].as_f64().unwrap_or(0.0)
                        - w[0]["travelTimeInSeconds"].as_f64().unwrap_or(0.0);
                    if len > 0.0 && t > 0.0 {
                        st.push((len, len / t, f64::NAN));
                    }
                }
                extra = format!(
                    "no_traffic_min={:.1} historic_min={:.1} live_min={:.1}",
                    sm["noTrafficTravelTimeInSeconds"]
                        .as_f64()
                        .unwrap_or(f64::NAN)
                        / 60.0,
                    sm["historicTrafficTravelTimeInSeconds"]
                        .as_f64()
                        .unwrap_or(f64::NAN)
                        / 60.0,
                    sm["liveTrafficIncidentsTravelTimeInSeconds"]
                        .as_f64()
                        .unwrap_or(f64::NAN)
                        / 60.0,
                );
            }
            let tot: f64 = st.iter().map(|s| s.0).sum();
            // Length-weighted harmonic means (time-consistent averages).
            let hm = |f: &dyn Fn(&(f64, f64, f64)) -> f64| {
                let ok: Vec<_> = st
                    .iter()
                    .filter(|s| f(s).is_finite() && f(s) > 0.0)
                    .collect();
                let l: f64 = ok.iter().map(|s| s.0).sum();
                let t: f64 = ok.iter().map(|s| s.0 / f(s)).sum();
                if t > 0.0 {
                    l / t * 3.6
                } else {
                    f64::NAN
                }
            };
            let mut ratios: Vec<f64> = st
                .iter()
                .filter(|s| s.1.is_finite() && s.2.is_finite() && s.2 > 0.0)
                .map(|s| s.1 / s.2)
                .collect();
            ratios.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let q = |f: f64| {
                if ratios.is_empty() {
                    f64::NAN
                } else {
                    ratios[((ratios.len() - 1) as f64 * f) as usize]
                }
            };
            let _ = tot;
            println!(
                "{name},{},{dep},{km:.1},{mins:.1},{},{:.1},{:.1},{:.2},{:.2},{:.2},{extra}",
                p.pair_id,
                st.len(),
                hm(&|s| s.1),
                hm(&|s| s.2),
                q(0.1),
                q(0.5),
                q(0.9),
            );
        }
    }
    Ok(())
}
