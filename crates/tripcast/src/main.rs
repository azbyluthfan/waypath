//! `tripcast`: sample OD pairs, plan and run provider queries, fit and
//! publish the congestion factor table for Waypath.

use anyhow::{bail, Context as _, Result};
use chrono::{Duration, NaiveDate, Utc};
use clap::{Parser, Subcommand};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration as StdDuration;
use tripcast::config::Config;
use tripcast::decompose::Context;
use tripcast::provider::{synthetic_truth, Http, Provider, Simulated};
use tripcast::{fit, plan, publish, run, sample, store, validate};
use waypath_core::snap::SnapIndex;
use waypath_core::types::ZoneType;
use waypath_core::Graph;
use waypath_speeds::{FactorTable, SpeedBounds, SpeedConfig};

#[derive(Parser)]
#[command(about = "Traffic factor acquisition for Waypath")]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Stratified origin-destination pairs on the graph.
    Sample {
        #[arg(long)]
        graph: PathBuf,
        #[arg(long)]
        config: PathBuf,
        #[arg(short, long)]
        out: PathBuf,
        /// Coverage report (JSON).
        #[arg(long)]
        report: Option<PathBuf>,
    },
    /// Jobs (pair x slot) for one campaign and provider.
    Plan {
        #[arg(long)]
        pairs: PathBuf,
        #[arg(long)]
        config: PathBuf,
        /// Campaign name, usually the factor version it will produce.
        #[arg(long)]
        campaign: String,
        /// here, tomtom or simulated.
        #[arg(long)]
        provider: String,
        /// First local departure date (YYYY-MM-DD); default: tomorrow (WIB).
        #[arg(long)]
        start: Option<String>,
        #[arg(short, long)]
        out: PathBuf,
    },
    /// Calls the provider for pending jobs and logs every call.
    Run {
        #[arg(long)]
        graph: PathBuf,
        #[arg(long)]
        config: PathBuf,
        #[arg(long)]
        pairs: PathBuf,
        #[arg(long)]
        jobs: PathBuf,
        #[arg(long)]
        calls: PathBuf,
        /// Stop after this many HTTP requests.
        #[arg(long)]
        max_calls: Option<u64>,
        /// Only report what would run.
        #[arg(long)]
        dry_run: bool,
    },
    /// Paid requests this month (UTC) per provider, from the usage ledger,
    /// against each provider's `monthly_limit`.
    Usage {
        #[arg(long)]
        config: PathBuf,
    },
    /// Progress of a campaign.
    Status {
        #[arg(long)]
        jobs: PathBuf,
        #[arg(long)]
        calls: PathBuf,
    },
    /// Validates (80/20 by pair), fits on everything and publishes the table.
    Fit {
        #[arg(long)]
        calls: PathBuf,
        #[arg(long)]
        pairs: PathBuf,
        #[arg(long)]
        config: PathBuf,
        /// Only this campaign's calls (default: all).
        #[arg(long)]
        campaign: Option<String>,
        /// Factor version written into the table.
        #[arg(long)]
        version: String,
        /// Factor table (Parquet), loadable by the server.
        #[arg(short, long)]
        out: PathBuf,
        /// Manifest (JSON); default: next to the table.
        #[arg(long)]
        manifest: Option<PathBuf>,
        /// Allow calls decomposed on different graph versions.
        #[arg(long)]
        allow_mixed_graphs: bool,
        /// `table` (zone x class x slot) or `per-slot` (one factor per slot
        /// for all roads).
        #[arg(long, default_value = "table")]
        model: String,
        /// Manual adjustment on top of the fit: traffic times are multiplied
        /// by this (factors divided by it, then clamped to the fit bounds).
        /// Recorded in the manifest. 1.0 = the provider fit as is.
        #[arg(long, default_value_t = 1.0)]
        time_scale: f64,
    },
    /// Side by side: the same pairs and slots from several providers' call
    /// logs, with Google Maps links for a manual check (CSV).
    Compare {
        #[arg(long)]
        pairs: PathBuf,
        /// One call log per provider (repeat).
        #[arg(long, required = true)]
        calls: Vec<PathBuf>,
        #[arg(short, long)]
        out: PathBuf,
    },
    /// Writes the simulated provider's built-in truth table (for checks).
    Truth {
        #[arg(short, long)]
        out: PathBuf,
    },
    /// Per-road speeds, step 1: routes that together cover the most
    /// distinct metro road (our free-flow routes, greedy).
    StretchesPlan {
        #[arg(long)]
        graph: PathBuf,
        #[arg(long, default_value_t = 280)]
        routes: usize,
        #[arg(long, default_value_t = 3000)]
        candidates: usize,
        #[arg(long, default_value_t = 5.0)]
        min_km: f64,
        #[arg(long, default_value_t = 20.0)]
        max_km: f64,
        #[arg(long, default_value_t = 1)]
        seed: u64,
        /// Earlier pairs files: roads on their routes count as covered.
        #[arg(long)]
        covered: Vec<PathBuf>,
        /// Id of the first new pair (above every earlier pair id).
        #[arg(long, default_value_t = 0)]
        first_pair_id: u32,
        /// Zones to plan in, comma-separated: metro_core, metro_periphery,
        /// secondary_city, rural.
        #[arg(long, value_delimiter = ',', default_values_t = [String::from("metro_core"), String::from("metro_periphery")])]
        zones: Vec<String>,
        #[arg(short, long)]
        out: PathBuf,
    },
    /// Per-road speeds, step 2: call the provider for every route at the
    /// stretch slots (10 per route), each request in the usage ledger
    /// first; place each answer's stretch times on OSM way parts. Resumes.
    StretchesRun {
        #[arg(long)]
        graph: PathBuf,
        #[arg(long)]
        config: PathBuf,
        #[arg(long)]
        pairs: PathBuf,
        /// here, tomtom or simulated.
        #[arg(long)]
        provider: String,
        /// Monday of the week to ask about (a future week without holidays).
        #[arg(long)]
        week: NaiveDate,
        /// Calls log (JSON lines; done calls are skipped on a rerun).
        #[arg(long)]
        calls: PathBuf,
        /// OSM-keyed rows (JSON lines).
        #[arg(long)]
        rows: PathBuf,
        /// Most requests this run (retries included).
        #[arg(long)]
        max_calls: u64,
        #[arg(long, default_value_t = 4.0)]
        per_second: f64,
    },
    /// Per-road speeds, step 3: rows -> traffic-import observations and
    /// links, for `waypath-traffic build-speeds --fill-slots`.
    StretchesExport {
        #[arg(long)]
        graph: PathBuf,
        #[arg(long)]
        rows: PathBuf,
        /// Licence or terms the rows are under.
        #[arg(long)]
        licence: String,
        #[arg(long)]
        observations: PathBuf,
        #[arg(long)]
        links: PathBuf,
    },
}

fn osm_index(graph_path: &std::path::Path, g: &Graph) -> Result<waypath_traffic::links::OsmIndex> {
    let kp = waypath_builder::osm_keys::path_for(graph_path);
    let keys = waypath_builder::osm_keys::read(&kp, g.version(), g.num_geoms())
        .with_context(|| format!("reading OSM keys {}", kp.display()))?;
    Ok(waypath_traffic::links::OsmIndex::new(keys))
}

fn open_graph(p: &PathBuf) -> Result<Arc<Graph>> {
    let t = std::time::Instant::now();
    let g = Graph::open(p).with_context(|| p.display().to_string())?;
    tracing::info!(
        version = g.version(),
        secs = t.elapsed().as_secs_f32(),
        "graph opened"
    );
    Ok(Arc::new(g))
}

fn provider(name: &str, cfg: &Config, graph: &Arc<Graph>) -> Result<Provider> {
    let timeout = StdDuration::from_secs(cfg.run.timeout_secs);
    let key = |env: &str, default_env: &str| -> Result<String> {
        let env = if env.is_empty() { default_env } else { env };
        std::env::var(env).with_context(|| format!("set the API key in ${env}"))
    };
    Ok(match name {
        "here" => Provider::Here(Http::new(
            &cfg.providers.here.base_url,
            "https://router.hereapi.com",
            key(&cfg.providers.here.api_key_env, "HERE_API_KEY")?,
            timeout,
        )?),
        "tomtom" => Provider::TomTom(Http::new(
            &cfg.providers.tomtom.base_url,
            "https://api.tomtom.com",
            key(&cfg.providers.tomtom.api_key_env, "TOMTOM_API_KEY")?,
            timeout,
        )?),
        "simulated" => {
            let sc = &cfg.providers.simulated;
            let truth = match &sc.truth {
                Some(p) => FactorTable::load_parquet(p)?,
                None => FactorTable::from_rows("synthetic", &synthetic_truth())?,
            };
            Provider::Simulated(Arc::new(Simulated {
                graph: graph.clone(),
                snap: SnapIndex::new(graph),
                truth,
                speeds: SpeedConfig::default(),
                bounds: SpeedBounds::from_graph(graph),
                noise: sc.noise,
                jitter_m: sc.jitter_m,
                seed: sc.seed,
            }))
        }
        other => bail!("unknown provider {other:?} (here, tomtom, simulated)"),
    })
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()),
        )
        .init();
    match Cli::parse().cmd {
        Cmd::Sample {
            graph,
            config,
            out,
            report,
        } => {
            let cfg = Config::load(&config)?;
            let g = open_graph(&graph)?;
            let snap = SnapIndex::new(&g);
            let t = std::time::Instant::now();
            let (pairs, rep) = sample::sample(&g, &snap, &SpeedConfig::default(), &cfg.sample);
            store::write_pairs(&pairs, &out)?;
            println!(
                "{} pairs in {:.1} s -> {}",
                pairs.len(),
                t.elapsed().as_secs_f32(),
                out.display()
            );
            for (k, want) in &rep.wanted {
                let got = rep.found.get(k).copied().unwrap_or(0);
                let flag = if got < *want { "  <- short" } else { "" };
                println!("  {k:<32} {got:>4} / {want}{flag}");
            }
            println!("free-flow route km per cell (zone/class):");
            for (k, km) in &rep.km_by_cell {
                println!("  {k:<32} {km:>9.0}");
            }
            if let Some(p) = report {
                std::fs::write(p, serde_json::to_string_pretty(&rep)?)?;
            }
        }
        Cmd::Plan {
            pairs,
            config,
            campaign,
            provider,
            start,
            out,
        } => {
            let cfg = Config::load(&config)?;
            let pairs = store::read_pairs(&pairs)?;
            let start = match start {
                Some(s) => NaiveDate::parse_from_str(&s, "%Y-%m-%d").context("--start")?,
                None => (Utc::now().with_timezone(&plan::wib()) + Duration::days(1)).date_naive(),
            };
            let jobs = plan::plan(&pairs, &cfg.plan, &campaign, &provider, start)?;
            store::write_jobs(&jobs, &out)?;
            let mut by = std::collections::BTreeMap::new();
            for j in &jobs {
                *by.entry(j.priority).or_insert(0) += 1;
            }
            println!(
                "{} jobs -> {} (by priority: {by:?})",
                jobs.len(),
                out.display()
            );
        }
        Cmd::Run {
            graph,
            config,
            pairs,
            jobs,
            calls,
            max_calls,
            dry_run,
        } => {
            let cfg = Config::load(&config)?;
            let jobs = store::read_jobs(&jobs)?;
            let pairs = store::read_pairs(&pairs)?;
            let names: std::collections::BTreeSet<&str> =
                jobs.iter().map(|j| j.provider.as_str()).collect();
            if names.len() != 1 {
                bail!("a jobs file must be for exactly one provider, found {names:?}");
            }
            let name = names.into_iter().next().expect("one");
            let g = open_graph(&graph)?;
            if let Some(p) = pairs.iter().find(|p| p.graph_version != g.version()) {
                tracing::warn!(pairs = %p.graph_version, graph = g.version(), "pairs were sampled on another graph version");
            }
            let prov = provider(name, &cfg, &g)?;
            let ctx = Arc::new(Context::new(g, SpeedConfig::default()));
            let t = std::time::Instant::now();
            let s = run::run(
                &jobs,
                &pairs,
                prov,
                ctx,
                &cfg,
                &calls,
                run::RunOptions { max_calls, dry_run },
            )
            .await?;
            println!("{}", serde_json::to_string_pretty(&s)?);
            println!("{:.1} s", t.elapsed().as_secs_f32());
        }
        Cmd::Usage { config } => {
            let cfg = Config::load(&config)?;
            let path = match &cfg.run.usage_file {
                Some(p) => p.clone(),
                None => tripcast::usage::default_path()?,
            };
            let ledger = tripcast::usage::Ledger::open(&path)?;
            let now = Utc::now();
            println!("ledger {} ({} UTC)", path.display(), now.format("%Y-%m"));
            for (name, p) in [
                ("here", &cfg.providers.here),
                ("tomtom", &cfg.providers.tomtom),
            ] {
                let used = ledger.used(name, now)?;
                if p.monthly_limit > 0 {
                    println!(
                        "  {name:<7} {used:>7} of {:>7} ({} left)",
                        p.monthly_limit,
                        p.monthly_limit.saturating_sub(used)
                    );
                } else {
                    println!("  {name:<7} {used:>7} (no limit set)");
                }
            }
        }
        Cmd::Status { jobs, calls } => {
            let jobs = store::read_jobs(&jobs)?;
            let calls = store::read_calls(&calls)?;
            let left = run::pending(&jobs, &calls);
            let mut by = std::collections::BTreeMap::new();
            for j in &left {
                *by.entry(j.priority).or_insert(0) += 1;
            }
            println!(
                "{} jobs, {} done, {} pending (by priority: {by:?})",
                jobs.len(),
                jobs.len() - left.len(),
                left.len()
            );
            if let Some(p) = jobs.first().map(|j| j.provider.as_str()) {
                println!(
                    "{p}: {} requests this month (UTC) in this call log; all runs: tripcast usage",
                    run::month_usage(&calls, p, Utc::now())
                );
            }
        }
        Cmd::Fit {
            calls,
            pairs,
            config,
            campaign,
            version,
            out,
            manifest,
            allow_mixed_graphs,
            model,
            time_scale,
        } => {
            if !(time_scale.is_finite() && time_scale > 0.0) {
                bail!("--time-scale must be a positive number");
            }
            let cfg = Config::load(&config)?;
            let calls = store::read_calls(&calls)?;
            let pairs = store::read_pairs(&pairs)?;
            let (obs, rep) = fit::observations(
                &calls,
                &pairs,
                campaign.as_deref(),
                cfg.decompose.min_coverage,
            );
            println!(
                "{} calls: {} used, {} below coverage, {} no route, {} failed",
                rep.calls, rep.used, rep.low_coverage, rep.no_route, rep.failed
            );
            if rep.graph_versions.len() > 1 && !allow_mixed_graphs {
                bail!(
                    "calls were decomposed on several graph versions {:?}; free-flow times may differ (pass --allow-mixed-graphs to accept)",
                    rep.graph_versions
                );
            }
            if obs.is_empty() {
                bail!("no usable observations");
            }
            let report = validate::validate(&obs, &cfg.fit)?;
            print!("{}", report.table());
            let (rows, model) = match model.as_str() {
                "table" => (fit::fit(&obs, &cfg.fit), "table"),
                "per-slot" => (fit::fit_per_slot(&obs, &cfg.fit), "per_slot"),
                m => bail!("unknown model {m}: table or per-slot"),
            };
            let rows: Vec<_> = rows
                .into_iter()
                .map(|mut r| {
                    r.factor =
                        (r.factor / time_scale).clamp(cfg.fit.min_factor, cfg.fit.max_factor);
                    r
                })
                .collect();
            let manifest = manifest.unwrap_or_else(|| out.with_extension("manifest.json"));
            publish::publish(
                &rows,
                model,
                time_scale,
                &version,
                &out,
                &manifest,
                &cfg,
                &rep,
                Some(&report),
            )?;
            println!(
                "{} rows ({} high confidence) -> {}, manifest {}",
                rows.len(),
                rows.iter().filter(|r| r.high_confidence).count(),
                out.display(),
                manifest.display()
            );
        }
        Cmd::Compare { pairs, calls, out } => {
            let pairs = store::read_pairs(&pairs)?;
            let logs: Vec<Vec<store::CallRecord>> = calls
                .iter()
                .map(|c| store::read_calls(c))
                .collect::<Result<_>>()?;
            let mut providers = Vec::new();
            for (log, path) in logs.iter().zip(&calls) {
                let names: std::collections::BTreeSet<&str> =
                    log.iter().map(|c| c.provider.as_str()).collect();
                if names.len() != 1 {
                    bail!(
                        "{}: expected calls from one provider, found {names:?}",
                        path.display()
                    );
                }
                providers.push(names.into_iter().next().expect("one").to_string());
            }
            let rows = tripcast::compare::rows(&pairs, &logs);
            tripcast::compare::write_csv(&rows, &providers, &out)?;
            println!(
                "{} pair-slots answered by all of {providers:?} -> {}",
                rows.len(),
                out.display()
            );
        }
        Cmd::Truth { out } => {
            waypath_speeds::factors::write_parquet(&out, "synthetic", &synthetic_truth())?;
            println!("-> {}", out.display());
        }
        Cmd::StretchesPlan {
            graph,
            routes,
            candidates,
            min_km,
            max_km,
            seed,
            covered,
            first_pair_id,
            zones,
            out,
        } => {
            let g = open_graph(&graph)?;
            let ctx = Context::new(g, SpeedConfig::default());
            let mut earlier = Vec::new();
            for p in &covered {
                earlier.extend(store::read_pairs(p)?);
            }
            if let Some(max) = earlier.iter().map(|p| p.pair_id).max() {
                anyhow::ensure!(
                    first_pair_id > max,
                    "--first-pair-id must be above the earlier pair ids (max {max})"
                );
            }
            let zones = zones
                .iter()
                .map(|z| match z.as_str() {
                    "metro_core" => Ok(ZoneType::MetroCore),
                    "metro_periphery" => Ok(ZoneType::MetroPeriphery),
                    "secondary_city" => Ok(ZoneType::SecondaryCity),
                    "rural" => Ok(ZoneType::Rural),
                    other => Err(anyhow::anyhow!("unknown zone {other}")),
                })
                .collect::<Result<Vec<_>>>()?;
            let o = tripcast::stretches::PlanOptions {
                routes,
                candidates,
                min_km,
                max_km,
                seed,
                zones,
                covered: earlier,
                first_pair_id,
            };
            let (pairs, rep) = tripcast::stretches::plan_routes(&ctx, &o);
            store::write_pairs(&pairs, &out)?;
            println!("{}", serde_json::to_string_pretty(&rep)?);
            println!("-> {}", out.display());
        }
        Cmd::StretchesRun {
            graph,
            config,
            pairs,
            provider: name,
            week,
            calls,
            rows,
            max_calls,
            per_second,
        } => {
            let cfg = Config::load(&config)?;
            let g = open_graph(&graph)?;
            let osm = Arc::new(osm_index(&graph, &g)?);
            let pairs = store::read_pairs(&pairs)?;
            let prov = match provider(&name, &cfg, &g)? {
                Provider::Here(h) => Provider::Here(h.with_stretches()),
                Provider::TomTom(h) => Provider::TomTom(h.with_stretches()),
                p => p,
            };
            let (ledger, monthly_limit) = match name.as_str() {
                "here" => (
                    Some(run::open_ledger(&cfg)?),
                    cfg.providers.here.monthly_limit,
                ),
                "tomtom" => (
                    Some(run::open_ledger(&cfg)?),
                    cfg.providers.tomtom.monthly_limit,
                ),
                _ => (None, 0),
            };
            if let Some(l) = &ledger {
                tracing::info!(
                    provider = %name,
                    used = l.used(&name, Utc::now())?,
                    limit = monthly_limit,
                    "requests this month (UTC)"
                );
            }
            let ctx = Arc::new(Context::new(g, SpeedConfig::default()));
            let o = tripcast::stretches::RunOptions {
                monday: week,
                slots: tripcast::stretches::default_slots(),
                max_calls,
                monthly_limit,
                per_second,
                skip_m: cfg.decompose.skip_m,
            };
            let s = tripcast::stretches::run(
                &pairs,
                &prov,
                ctx,
                osm,
                ledger.as_ref(),
                &calls,
                &rows,
                &o,
            )
            .await?;
            println!("{}", serde_json::to_string_pretty(&s)?);
        }
        Cmd::StretchesExport {
            graph,
            rows,
            licence,
            observations,
            links,
        } => {
            let g = open_graph(&graph)?;
            let osm = osm_index(&graph, &g)?;
            let rows = tripcast::stretches::read_rows(&rows)?;
            let (obs, ls, rep) = tripcast::stretches::export(&g, &osm, &rows, &licence);
            waypath_traffic::obs::write(&obs, &observations)?;
            waypath_traffic::links::write(&ls, &links)?;
            println!("{}", serde_json::to_string_pretty(&rep)?);
        }
    }
    Ok(())
}
