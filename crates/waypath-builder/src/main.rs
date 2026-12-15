use anyhow::{Context, Result};
use clap::{Parser, Subcommand};
use std::path::PathBuf;
use waypath_builder::{admin, assemble, config::BuildConfig, export, osm, zones::ZoneIndex};
use waypath_core::Graph;

#[derive(Parser)]
#[command(
    name = "waypath-builder",
    about = "Build Waypath routing graphs from OSM"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Derive the zones GeoParquet (for `build --zones`) from OSM admin boundaries.
    DeriveZones {
        /// OSM PBF extract with the boundary relations (e.g. Geofabrik java.osm.pbf).
        #[arg(long)]
        pbf: PathBuf,
        /// Zone rules (TOML). Without it the built-in rules (config/zones.example.toml) apply.
        #[arg(long)]
        rules: Option<PathBuf>,
        /// Output GeoParquet.
        #[arg(long)]
        out: PathBuf,
    },
    /// Build graph_<version>.bin from an OSM PBF extract.
    Build {
        /// OSM PBF extract (e.g. Geofabrik java.osm.pbf).
        #[arg(long)]
        pbf: PathBuf,
        /// GeoParquet file with zone polygons (zone_type + WKB geometry). Without it every edge is rural.
        #[arg(long)]
        zones: Option<PathBuf>,
        /// Builder config (TOML). Defaults apply when omitted.
        #[arg(long)]
        config: Option<PathBuf>,
        /// Graph version string (max 63 bytes), e.g. java-2026-12-11.
        #[arg(long)]
        version: String,
        /// Output file.
        #[arg(long)]
        out: PathBuf,
        /// Also write the edges as GeoParquet for inspection.
        #[arg(long)]
        export_edges: Option<PathBuf>,
    },
    /// Print a JSON summary of a graph (per class and mode), optionally in a bbox.
    Stats {
        #[arg(long)]
        graph: PathBuf,
        /// min_lat,min_lng,max_lat,max_lng
        #[arg(long, value_delimiter = ',', allow_negative_numbers = true)]
        bbox: Option<Vec<f64>>,
    },
    /// Export the edges of an existing graph as GeoParquet.
    ExportEdges {
        #[arg(long)]
        graph: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
}

fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()),
        )
        .init();
    match Cli::parse().cmd {
        Cmd::Build {
            pbf,
            zones,
            config,
            version,
            out,
            export_edges,
        } => {
            let cfg: BuildConfig = match config {
                Some(p) => toml::from_str(
                    &std::fs::read_to_string(&p).with_context(|| p.display().to_string())?,
                )
                .with_context(|| format!("parsing {}", p.display()))?,
                None => BuildConfig::default(),
            };
            let zones = match zones {
                Some(p) => ZoneIndex::load_geoparquet(&p)?,
                None => {
                    tracing::warn!("no --zones given: all edges are rural");
                    ZoneIndex::empty()
                }
            };
            tracing::info!(polygons = zones.len(), "zones loaded");
            let raw = osm::read_pbf(&pbf, &cfg)?;
            let (graph, stats, keys) = assemble::assemble_keyed(&raw, &zones, &cfg, &version)?;
            graph.write_to(&out)?;
            let kp = waypath_builder::osm_keys::path_for(&out);
            waypath_builder::osm_keys::write(&keys, graph.version(), &kp)?;
            tracing::info!(out = %kp.display(), "osm keys written");
            tracing::info!(stats = %serde_json::to_string(&stats)?, out = %out.display(), "graph written");
            if let Some(p) = export_edges {
                let n = export::export_edges(&graph, &p)?;
                tracing::info!(edges = n, out = %p.display(), "edges exported");
            }
        }
        Cmd::DeriveZones { pbf, rules, out } => {
            let rules = match rules {
                Some(p) => toml::from_str(
                    &std::fs::read_to_string(&p).with_context(|| p.display().to_string())?,
                )
                .with_context(|| format!("parsing {}", p.display()))?,
                None => admin::ZoneRules::builtin(),
            };
            let (areas, stats) = admin::derive_from_pbf(&pbf, &rules)?;
            for a in &areas {
                println!("{:<16} {:<34} {}", a.zone.as_str(), a.key, a.name);
            }
            if !stats.unmatched_rules.is_empty() {
                tracing::warn!(keys = ?stats.unmatched_rules, "rule keys that matched no area");
            }
            admin::write_geoparquet(&areas, &out)?;
            tracing::info!(stats = %serde_json::to_string(&stats)?, out = %out.display(), "zones written");
        }
        Cmd::Stats { graph, bbox } => {
            let g = Graph::open(&graph)?;
            let bbox = match bbox.as_deref() {
                None => None,
                Some([a, b, c, d]) => Some([*a, *b, *c, *d]),
                Some(_) => anyhow::bail!("--bbox needs 4 values: min_lat,min_lng,max_lat,max_lng"),
            };
            println!(
                "{}",
                serde_json::to_string_pretty(&waypath_builder::stats::graph_stats(&g, bbox))?
            );
        }
        Cmd::ExportEdges { graph, out } => {
            let g = Graph::open(&graph)?;
            let n = export::export_edges(&g, &out)?;
            tracing::info!(edges = n, out = %out.display(), "edges exported");
        }
    }
    Ok(())
}
