//! Calls a provider for each pair at each departure, for car or motorbike,
//! and appends one JSON line per answer (durations only, never the route
//! line). Every request is recorded in the usage ledger before it is sent.
//! Used to calibrate motorbike speeds, which Tripcast's car pipeline does
//! not measure.
//!
//! vehicle_calls <tripcast.toml> <pairs.parquet> <here|tomtom> <car|motorbike>
//!               <out.jsonl> <departure rfc3339>... [--pairs 1,2,3]
use std::io::Write;
use std::time::Duration;
use tripcast::config::Config;
use tripcast::provider::{Http, Provider, Vehicle};
use tripcast::usage::{Ledger, Reserve};

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let mut a: Vec<String> = std::env::args().skip(1).collect();
    let only: Option<Vec<u32>> = match a.iter().position(|x| x == "--pairs") {
        Some(i) => {
            let v = a[i + 1]
                .split(',')
                .map(|x| x.parse())
                .collect::<Result<_, _>>()?;
            a.drain(i..=i + 1);
            Some(v)
        }
        None => None,
    };
    anyhow::ensure!(a.len() >= 6, "usage: see the file header");
    let cfg = Config::load(std::path::Path::new(&a[0]))?;
    let pairs = tripcast::store::read_pairs(std::path::Path::new(&a[1]))?;
    let name = a[2].clone();
    let vehicle = match a[3].as_str() {
        "car" => Vehicle::Car,
        "motorbike" => Vehicle::Motorbike,
        v => anyhow::bail!("unknown vehicle {v}"),
    };
    let deps = a[5..]
        .iter()
        .map(|d| chrono::DateTime::parse_from_rfc3339(d))
        .collect::<Result<Vec<_>, _>>()?;
    let (prov, limit) = match name.as_str() {
        "here" => (
            Provider::Here(
                Http::new(
                    "",
                    "https://router.hereapi.com",
                    std::env::var("HERE_API_KEY")?,
                    Duration::from_secs(30),
                )?
                .with_vehicle(vehicle),
            ),
            cfg.providers.here.monthly_limit,
        ),
        "tomtom" => (
            Provider::TomTom(
                Http::new(
                    "",
                    "https://api.tomtom.com",
                    std::env::var("TOMTOM_API_KEY")?,
                    Duration::from_secs(30),
                )?
                .with_vehicle(vehicle),
            ),
            cfg.providers.tomtom.monthly_limit,
        ),
        p => anyhow::bail!("unknown provider {p}"),
    };
    let ledger = Ledger::open(&match &cfg.run.usage_file {
        Some(p) => p.clone(),
        None => tripcast::usage::default_path()?,
    })?;
    let mut out = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(&a[4])?;
    let (mut ok, mut failed) = (0, 0);
    for dep in &deps {
        for p in pairs
            .iter()
            .filter(|p| only.as_ref().is_none_or(|o| o.contains(&p.pair_id)))
        {
            let job = format!(
                "vehicle:{name}:{}:{}:{}",
                vehicle.as_str(),
                p.pair_id,
                dep.to_rfc3339()
            );
            match ledger.reserve(&name, limit, &job)? {
                Reserve::Granted => {}
                r => anyhow::bail!("stopped before sending: {r:?}"),
            }
            let line = match prov.route(p.origin, p.destination, *dep).await {
                Ok(r) => {
                    ok += 1;
                    serde_json::json!({"provider": name, "vehicle": vehicle.as_str(), "pair_id": p.pair_id,
                        "departure": dep.to_rfc3339(), "status": "ok", "duration_s": r.duration_s,
                        "distance_m": r.distance_m, "modes_used": r.modes_used})
                }
                Err(e) => {
                    failed += 1;
                    serde_json::json!({"provider": name, "vehicle": vehicle.as_str(), "pair_id": p.pair_id,
                        "departure": dep.to_rfc3339(), "status": "failed", "error": format!("{e:?}")})
                }
            };
            writeln!(out, "{line}")?;
            tokio::time::sleep(Duration::from_millis(250)).await;
        }
    }
    eprintln!("{name} {}: {ok} ok, {failed} failed", vehicle.as_str());
    Ok(())
}
