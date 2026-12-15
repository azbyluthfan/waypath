//! waypath-perf: load test for a running Waypath server.
//!
//! - `centers`: random points inside chosen zones (default metro core and
//!   periphery), kept when a road is within the snap radius; written to CSV.
//! - `run`: sends isochrone requests from a profile to a server, closed loop
//!   (fixed in-flight count) and/or open loop (fixed rates, stepped up),
//!   and writes a JSON report.
//! - `burst`: submits N requests through the job queue at a set rate, then
//!   polls them like a client and watches a sample; JSON report.

mod burst;
mod centers;
mod profile;
mod rng;
mod run;
mod stats;

use anyhow::{bail, Result};
use clap::{Parser, Subcommand};
use serde::Serialize;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;
use waypath_core::{Graph, Mode, ZoneType};
use waypath_proto::v1 as pb;

#[derive(Parser)]
#[command(about = "Load test for a running Waypath server")]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Random centre points inside zones, kept when a road is within reach.
    Centers {
        #[arg(long)]
        graph: PathBuf,
        /// Zones GeoParquet (the one the graph was built with).
        #[arg(long)]
        zones: PathBuf,
        /// Zone types to sample in, comma-separated.
        #[arg(long, default_value = "metro_core,metro_periphery")]
        types: String,
        #[arg(long, default_value_t = 2000)]
        n: usize,
        #[arg(long, default_value_t = 1)]
        seed: u64,
        /// Same as the server's `snap_radius_m`.
        #[arg(long, default_value_t = 500.0)]
        snap_radius_m: f64,
        /// Mode whose roads must be within reach.
        #[arg(long, default_value = "car")]
        mode: String,
        #[arg(short, long)]
        out: PathBuf,
    },
    /// Send a request profile to a server and report throughput and latency.
    Run {
        #[arg(long, default_value = "http://127.0.0.1:50051")]
        addr: String,
        #[arg(long)]
        profile: PathBuf,
        /// CSV from `centers`.
        #[arg(long)]
        centers: PathBuf,
        #[arg(long, default_value_t = 1)]
        seed: u64,
        /// HTTP/2 connections to the server, used round-robin.
        #[arg(long, default_value_t = 4)]
        connections: usize,
        /// Closed-loop steps: requests in flight, comma-separated (e.g. 1,8,32).
        #[arg(long)]
        closed: Option<String>,
        /// Open-loop steps: requests per second, comma-separated, run in
        /// order until one fails the limits (e.g. 25,50,100,200).
        #[arg(long)]
        rates: Option<String>,
        /// Seconds of unmeasured load before the first step.
        #[arg(long, default_value_t = 10)]
        warmup_s: u64,
        /// Seconds per step.
        #[arg(long, default_value_t = 30)]
        duration_s: u64,
        /// Open loop stops after a step whose p99 exceeds this.
        #[arg(long, default_value_t = 1000.0)]
        max_p99_ms: f64,
        /// Open loop stops after a step with more errors and drops than this share.
        #[arg(long, default_value_t = 0.01)]
        max_error_share: f64,
        /// Open loop: outstanding requests beyond this are dropped.
        #[arg(long, default_value_t = 2000)]
        max_in_flight: usize,
        /// JSON report; default data/perf/<profile>-<UTC time>.json.
        #[arg(short, long)]
        out: Option<PathBuf>,
    },
    /// Burst through the job queue (SubmitIsochrone, GetJob, WatchJob).
    Burst {
        #[arg(long, default_value = "http://127.0.0.1:50051")]
        addr: String,
        #[arg(long)]
        profile: PathBuf,
        #[arg(long)]
        centers: PathBuf,
        #[arg(long, default_value_t = 1)]
        seed: u64,
        #[arg(long, default_value_t = 4)]
        connections: usize,
        /// Requests in the burst.
        #[arg(long, default_value_t = 10000)]
        n: usize,
        /// Requests per second offered while submitting.
        #[arg(long, default_value_t = 10000.0)]
        rate: f64,
        /// Requests per SubmitIsochrone call.
        #[arg(long, default_value_t = 100)]
        batch: usize,
        /// GetJob calls in flight at most.
        #[arg(long, default_value_t = 64)]
        pollers: usize,
        /// Longest wait between two polls of one job, seconds.
        #[arg(long, default_value_t = 60.0)]
        max_poll_s: f64,
        /// Jobs followed with WatchJob.
        #[arg(long, default_value_t = 5)]
        watch: usize,
        /// Stop polling after this many seconds.
        #[arg(long, default_value_t = 1200.0)]
        give_up_s: f64,
        /// Submit as this client (gRPC metadata x-client-id).
        #[arg(long)]
        client_id: Option<String>,
        /// JSON report; default data/perf/burst-<profile>-<UTC time>.json.
        #[arg(short, long)]
        out: Option<PathBuf>,
    },
}

fn list<T: std::str::FromStr>(s: &str) -> Result<Vec<T>>
where
    T::Err: std::fmt::Display,
{
    s.split(',')
        .map(|x| {
            x.trim()
                .parse::<T>()
                .map_err(|e| anyhow::anyhow!("'{x}': {e}"))
        })
        .collect()
}

#[derive(Serialize)]
struct Report {
    started_at: String,
    client: Client,
    server: Server,
    profile: profile::Profile,
    centers: CentersInfo,
    seed: u64,
    connections: usize,
    warmup_s: u64,
    steps: Vec<run::Step>,
}

#[derive(Serialize)]
struct Client {
    os: &'static str,
    arch: &'static str,
    cpus: usize,
}

#[derive(Serialize)]
struct Server {
    addr: String,
    graph_version: String,
    factor_version: String,
    road_speeds_version: String,
    traffic_available: bool,
}

#[derive(Serialize)]
struct CentersInfo {
    file: String,
    count: usize,
}

#[tokio::main]
async fn main() -> Result<()> {
    match Cli::parse().cmd {
        Cmd::Burst {
            addr,
            profile,
            centers,
            seed,
            connections,
            n,
            rate,
            batch,
            pollers,
            max_poll_s,
            watch,
            give_up_s,
            client_id,
            out,
        } => {
            let prof = profile::Profile::load(&profile)?;
            let cs = centers::read_csv(&centers)?;
            if addr.contains("127.0.0.1") || addr.contains("localhost") {
                eprintln!("note: the client runs on the server's machine and shares its CPU");
            }
            let target = run::Target::connect(&addr, connections).await?;
            let name = prof.name.clone();
            let gen = Arc::new(Mutex::new(profile::Generator::new(prof, cs, seed)?));
            let started_at = chrono::Utc::now();
            println!("burst: {n} requests at {rate}/s in batches of {batch}, profile {name}");
            let rep = burst::run(
                &target,
                gen,
                &burst::Options {
                    n,
                    rate,
                    batch,
                    pollers,
                    max_poll_s,
                    watch,
                    give_up_s,
                    client_id,
                },
            )
            .await?;
            println!(
                "submitted in {:.1} s: {} accepted ({} deduplicated), refused {:?}, submit call p50 {:.0} ms p99 {:.0} ms",
                rep.submit_phase_s,
                rep.accepted,
                rep.deduplicated,
                rep.refused,
                rep.submit_call_latency.p50_ms,
                rep.submit_call_latency.p99_ms
            );
            println!(
                "results: {:?}, not final {}; drained in {:.1} s ({:.1} done/s)",
                rep.outcomes, rep.not_final, rep.drain_s, rep.done_per_s
            );
            println!(
                "time to result: p50 {:.1} s, p90 {:.1} s, p99 {:.1} s, max {:.1} s; estimate error p50 {:+.1} s, p90 {:+.1} s; {} GetJob calls",
                rep.time_to_result.p50_ms / 1e3,
                rep.time_to_result.p90_ms / 1e3,
                rep.time_to_result.p99_ms / 1e3,
                rep.time_to_result.max_ms / 1e3,
                rep.estimate_error_s.p50_ms,
                rep.estimate_error_s.p90_ms,
                rep.get_job_calls
            );
            let out = out.unwrap_or_else(|| {
                PathBuf::from(format!(
                    "data/perf/burst-{name}-{}.json",
                    started_at.format("%Y%m%dT%H%M%SZ")
                ))
            });
            if let Some(d) = out.parent() {
                std::fs::create_dir_all(d)?;
            }
            std::fs::write(&out, serde_json::to_string_pretty(&rep)?)?;
            println!("report: {}", out.display());
        }
        Cmd::Centers {
            graph,
            zones,
            types,
            n,
            seed,
            snap_radius_m,
            mode,
            out,
        } => {
            let types: Vec<ZoneType> = list(&types)?;
            let mode: Mode = mode.parse().map_err(anyhow::Error::msg)?;
            let g = Graph::open(&graph)?;
            let polys = waypath_builder::zones::read_zones_geoparquet(&zones)?;
            let (cs, rep) = centers::sample(&g, &polys, &types, n, seed, snap_radius_m, mode)?;
            centers::write_csv(&out, &cs)?;
            let share = rep.no_road as f64 / (rep.kept + rep.no_road) as f64;
            println!(
                "{} centres -> {} ({:.1}% of points inside the zones had no {mode} road within {snap_radius_m} m and were skipped; distance to road p50 {:.0} m, p90 {:.0} m, max {:.0} m)",
                rep.kept,
                out.display(),
                100.0 * share,
                rep.snap_m.0,
                rep.snap_m.1,
                rep.snap_m.2
            );
            for z in &types {
                println!("  {z}: {}", cs.iter().filter(|c| c.zone == *z).count());
            }
        }
        Cmd::Run {
            addr,
            profile,
            centers,
            seed,
            connections,
            closed,
            rates,
            warmup_s,
            duration_s,
            max_p99_ms,
            max_error_share,
            max_in_flight,
            out,
        } => {
            let prof = profile::Profile::load(&profile)?;
            let cs = centers::read_csv(&centers)?;
            let closed: Vec<usize> = closed.as_deref().map(list).transpose()?.unwrap_or_default();
            let rates: Vec<f64> = rates.as_deref().map(list).transpose()?.unwrap_or_default();
            if closed.is_empty() && rates.is_empty() {
                bail!("give --closed and/or --rates");
            }
            if addr.contains("127.0.0.1") || addr.contains("localhost") {
                eprintln!("note: the client runs on the server's machine and shares its CPU; compare runs with each other, and use a second machine for absolute capacity");
            }
            let target = run::Target::connect(&addr, connections).await?;
            let info = target
                .client(0)
                .info(pb::InfoRequest {})
                .await?
                .into_inner();
            let v = info.versions.clone().unwrap_or_default();
            println!(
                "server {addr}: graph {}, factors {}, {} centres, profile {}",
                v.graph_version,
                if v.factor_version.is_empty() {
                    "none"
                } else {
                    &v.factor_version
                },
                cs.len(),
                prof.name
            );
            let report_server = Server {
                addr: addr.clone(),
                graph_version: v.graph_version,
                factor_version: v.factor_version,
                road_speeds_version: v.road_speeds_version,
                traffic_available: info.traffic_available,
            };
            let started_at = chrono::Utc::now();
            let gen = Arc::new(Mutex::new(profile::Generator::new(
                prof.clone(),
                cs.clone(),
                seed,
            )?));
            let mut steps = Vec::new();
            let duration = Duration::from_secs(duration_s);
            let mut warmup = Duration::from_secs(warmup_s);
            for c in closed {
                let s = run::closed(&target, gen.clone(), c, warmup, duration).await;
                warmup = Duration::ZERO;
                println!("{}", s.line());
                steps.push(s);
            }
            if !rates.is_empty() && !warmup.is_zero() {
                // Unmeasured warm-up at the first rate.
                let _ = run::open(&target, gen.clone(), rates[0], warmup, max_in_flight).await;
            }
            for r in rates {
                let s = run::open(&target, gen.clone(), r, duration, max_in_flight).await;
                println!("{}", s.line());
                let stop = s.latency.p99_ms > max_p99_ms || s.error_share() > max_error_share;
                steps.push(s);
                if stop {
                    println!(
                        "stopping: p99 above {max_p99_ms} ms or errors above {:.0}%",
                        100.0 * max_error_share
                    );
                    break;
                }
            }
            if let Some(last) = steps.last() {
                println!("per request type ({} step):", last.kind);
                for t in &last.per_type {
                    println!(
                        "  {:<24} n {:>6}  p50 {:7.1}  p90 {:7.1}  p99 {:7.1} ms",
                        t.name, t.latency.n, t.latency.p50_ms, t.latency.p90_ms, t.latency.p99_ms
                    );
                }
            }
            let out = out.unwrap_or_else(|| {
                PathBuf::from(format!(
                    "data/perf/{}-{}.json",
                    prof.name,
                    started_at.format("%Y%m%dT%H%M%SZ")
                ))
            });
            if let Some(d) = out.parent() {
                std::fs::create_dir_all(d)?;
            }
            let report = Report {
                started_at: started_at.to_rfc3339(),
                client: Client {
                    os: std::env::consts::OS,
                    arch: std::env::consts::ARCH,
                    cpus: std::thread::available_parallelism()
                        .map(|n| n.get())
                        .unwrap_or(0),
                },
                server: report_server,
                profile: prof,
                centers: CentersInfo {
                    file: centers.display().to_string(),
                    count: cs.len(),
                },
                seed,
                connections,
                warmup_s,
                steps,
            };
            std::fs::write(&out, serde_json::to_string_pretty(&report)?)?;
            println!("report -> {}", out.display());
        }
    }
    Ok(())
}
