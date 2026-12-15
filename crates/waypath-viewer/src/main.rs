use anyhow::{Context, Result};
use clap::{Parser, Subcommand};
use std::path::PathBuf;
use std::sync::Arc;
use tonic::transport::Channel;
use waypath_core::Graph;
use waypath_proto::v1::waypath_client::WaypathClient;
use waypath_viewer::{cases, roads::RoadIndex, web};

#[derive(Parser)]
#[command(
    name = "waypath-viewer",
    about = "Map viewer and route checks for a Waypath server"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Serve the map page.
    Serve {
        /// Waypath gRPC server.
        #[arg(long, default_value = "http://127.0.0.1:50051")]
        grpc: String,
        #[arg(long, default_value = "127.0.0.1:8080")]
        listen: String,
        /// Graph file, for the roads layer (access per mode, one-way, width).
        #[arg(long)]
        graph: Option<PathBuf>,
        /// Route test cases (TOML) to list on the page.
        #[arg(long)]
        cases: Option<PathBuf>,
    },
    /// Run route test cases against the server; exits 1 if any fails.
    Check {
        #[arg(long, default_value = "http://127.0.0.1:50051")]
        grpc: String,
        #[arg(long)]
        cases: PathBuf,
        /// Print the full results as JSON instead of a summary.
        #[arg(long)]
        json: bool,
    },
}

fn client(url: &str) -> Result<WaypathClient<Channel>> {
    let ch = Channel::from_shared(url.to_string())
        .with_context(|| format!("bad gRPC url {url}"))?
        .connect_lazy();
    Ok(WaypathClient::new(ch).max_decoding_message_size(64 << 20))
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()),
        )
        .init();
    match Cli::parse().cmd {
        Cmd::Serve {
            grpc,
            listen,
            graph,
            cases,
        } => {
            if let Some(p) = &cases {
                let n = cases::load(p)?.len();
                tracing::info!(cases = n, file = %p.display(), "cases loaded");
            }
            let roads = match graph {
                Some(p) => {
                    let g = Arc::new(Graph::open(&p).with_context(|| p.display().to_string())?);
                    tracing::info!("indexing roads for the roads layer");
                    Some(RoadIndex::new(g))
                }
                None => None,
            };
            let state = Arc::new(web::AppState {
                client: client(&grpc)?,
                roads,
                cases,
            });
            let listener = tokio::net::TcpListener::bind(&listen).await?;
            tracing::info!(url = %format!("http://{listen}"), grpc = %grpc, "viewer listening");
            axum::serve(listener, web::router(state)).await?;
        }
        Cmd::Check { grpc, cases, json } => {
            let all = cases::load(&cases)?;
            let c = client(&grpc)?;
            let mut results = Vec::new();
            for case in &all {
                let r = cases::run_case(&c, case).await;
                if !json {
                    println!("{}", cases::report(&r));
                }
                results.push(r);
            }
            let failed = results.iter().filter(|r| !r.pass).count();
            if json {
                println!("{}", serde_json::to_string_pretty(&results)?);
            } else {
                println!("\n{} passed, {} failed", results.len() - failed, failed);
            }
            if failed > 0 {
                std::process::exit(1);
            }
        }
    }
    Ok(())
}
