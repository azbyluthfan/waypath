use anyhow::{Context, Result};
use clap::Parser;
use std::path::PathBuf;
use std::sync::Arc;
use waypath_core::Graph;
use waypath_proto::v1::waypath_server::WaypathServer;
use waypath_server::config::ServerConfig;
use waypath_server::engine::Engine;
use waypath_server::service::WaypathService;
use waypath_speeds::FactorStore;

#[derive(Parser)]
#[command(
    name = "waypath-server",
    about = "Waypath gRPC routing and isochrone server"
)]
struct Cli {
    /// Server config (TOML).
    #[arg(long)]
    config: PathBuf,
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()),
        )
        .init();
    let cli = Cli::parse();
    let cfg = ServerConfig::load(&cli.config)
        .with_context(|| format!("loading {}", cli.config.display()))?;

    let graph = Arc::new(
        Graph::open(&cfg.graph)
            .with_context(|| format!("opening graph {}", cfg.graph.display()))?,
    );
    tracing::info!(
        version = graph.version(),
        nodes = graph.num_nodes(),
        edges = graph.num_edges(),
        "graph mapped"
    );
    let factors = Arc::new(FactorStore::open(cfg.factors.as_deref()));
    match factors.current() {
        Some(t) => tracing::info!(version = t.version(), "traffic factors active"),
        None => {
            tracing::warn!(reason = ?factors.status().last_error, "no traffic factors: serving free-flow")
        }
    }

    let addr = cfg
        .listen
        .parse()
        .with_context(|| format!("invalid listen address {}", cfg.listen))?;
    let threads = cfg.search_threads;
    let poll = cfg.factor_poll_secs;
    let jobs_cfg = cfg.jobs.clone();
    let engine = Arc::new(
        tokio::task::spawn_blocking({
            let (graph, factors) = (graph.clone(), factors.clone());
            move || Engine::new(graph, factors, cfg)
        })
        .await?,
    );
    waypath_server::spawn_factor_reloader(factors, poll);

    let mut service = WaypathService::new(engine, threads);
    if let Some(jc) = jobs_cfg {
        let worker = jc.worker;
        let (url, api) = (jc.redis_url.clone(), jc.api);
        let pool_threads = service.threads();
        let jobs = waypath_server::jobs::Jobs::connect(jc, pool_threads)
            .await
            .with_context(|| format!("connecting to the job queue at {url}"))?;
        tracing::info!(api, worker, "job queue on Redis");
        service = service.with_jobs(jobs, worker);
    }

    tracing::info!(%addr, "listening");
    tonic::transport::Server::builder()
        .add_service(WaypathServer::new(service))
        .serve_with_shutdown(addr, async {
            let _ = tokio::signal::ctrl_c().await;
            tracing::info!("shutting down");
        })
        .await?;
    Ok(())
}
