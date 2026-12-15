use anyhow::{bail, Context, Result};
use clap::{Parser, Subcommand, ValueEnum};
use std::path::{Path, PathBuf};
use std::time::Instant;
use waypath_builder::osm_keys;
use waypath_core::snap::SnapIndex;
use waypath_core::Graph;
use waypath_speeds::road_speeds::RoadSpeeds;
use waypath_traffic::aggregate::{aggregate, AggregateConfig};
use waypath_traffic::convert::{read_csv, read_geojson, ImportMeta};
use waypath_traffic::links::{self, OsmIndex};
use waypath_traffic::matcher::{match_all, MatchConfig, Matcher};
use waypath_traffic::obs;

#[derive(Parser)]
#[command(
    name = "waypath-traffic",
    about = "Import purchased traffic data and turn it into per-road speeds"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Clone, Copy, ValueEnum)]
enum Format {
    /// CSV with a WKT `geometry` column.
    Csv,
    /// GeoJSON FeatureCollection of LineStrings.
    Geojson,
}

#[derive(Subcommand)]
enum Cmd {
    /// Convert a provider export into observations (GeoParquet).
    Import {
        input: PathBuf,
        #[arg(long, value_enum)]
        format: Format,
        /// Provider name, e.g. tomtom, here.
        #[arg(long)]
        source: String,
        /// Provider's data release or delivery, e.g. 2026.09.
        #[arg(long)]
        release: String,
        /// Licence or contract the data is under (lets a whole source be purged).
        #[arg(long)]
        licence: String,
        /// Hours to add to the file's times to get WIB (7 for UTC input).
        #[arg(long, default_value_t = 0.0, allow_hyphen_values = true)]
        utc_offset_hours: f64,
        /// Add to an existing observations file (rows of the same source and
        /// release in it are replaced).
        #[arg(long)]
        append_to: Option<PathBuf>,
        #[arg(short, long)]
        out: PathBuf,
    },
    /// Match observation segments onto a graph, producing the link table.
    Match {
        #[arg(long)]
        graph: PathBuf,
        /// OSM keys of the graph (default: next to the graph).
        #[arg(long)]
        osm_keys: Option<PathBuf>,
        #[arg(long)]
        observations: PathBuf,
        /// Earlier link table: links that still resolve are kept, manual ones always.
        #[arg(long)]
        previous: Option<PathBuf>,
        #[arg(long, default_value_t = 20.0)]
        buffer_m: f64,
        #[arg(short, long)]
        out: PathBuf,
        /// Write unmatched segments and counts as JSON.
        #[arg(long)]
        report: Option<PathBuf>,
    },
    /// Build per-road speeds (and a refit factor table) for one graph.
    BuildSpeeds {
        #[arg(long)]
        graph: PathBuf,
        #[arg(long)]
        osm_keys: Option<PathBuf>,
        #[arg(long)]
        observations: PathBuf,
        #[arg(long)]
        links: PathBuf,
        /// Version label stored in the file (default: graph version + date).
        #[arg(long)]
        version: Option<String>,
        #[arg(long)]
        include_low_confidence: bool,
        #[arg(long, default_value_t = 1.0)]
        min_samples: f64,
        /// Fill each road's unsampled slots from its sampled ones (for
        /// sources that sample a few slots, like Tripcast stretches).
        #[arg(long)]
        fill_slots: bool,
        #[arg(short, long)]
        out: PathBuf,
        /// Also write the zone x class x slot factor table refit from the data.
        #[arg(long)]
        factors_out: Option<PathBuf>,
    },
    /// Remove every row of one source (e.g. when its licence ends).
    Purge {
        #[arg(long)]
        observations: PathBuf,
        #[arg(long)]
        source: String,
        /// Only this release of the source.
        #[arg(long)]
        release: Option<String>,
        #[arg(short, long)]
        out: PathBuf,
    },
}

fn load_graph(graph: &Path, keys: Option<&Path>) -> Result<(Graph, OsmIndex)> {
    let g = Graph::open(graph).with_context(|| graph.display().to_string())?;
    let kp = keys
        .map(Path::to_path_buf)
        .unwrap_or_else(|| osm_keys::path_for(graph));
    let keys = osm_keys::read(&kp, g.version(), g.num_geoms()).with_context(|| {
        format!(
            "reading OSM keys {} (rebuild the graph with this waypath-builder to get them)",
            kp.display()
        )
    })?;
    Ok((g, OsmIndex::new(keys)))
}

fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()),
        )
        .init();
    match Cli::parse().cmd {
        Cmd::Import {
            input,
            format,
            source,
            release,
            licence,
            utc_offset_hours,
            append_to,
            out,
        } => {
            let meta = ImportMeta {
                source: source.clone(),
                release: release.clone(),
                licence,
                utc_offset_min: (utc_offset_hours * 60.0).round() as i32,
            };
            let (new, rep) = match format {
                Format::Csv => read_csv(&input, &meta)?,
                Format::Geojson => read_geojson(&input, &meta)?,
            };
            for (row, why) in rep.rejected.iter().take(20) {
                tracing::warn!(row, %why, "row rejected");
            }
            if new.is_empty() {
                bail!("no usable rows in {}", input.display());
            }
            let mut all = match &append_to {
                Some(p) => obs::read(p)?
                    .into_iter()
                    .filter(|o| !(o.source == source && o.release == release))
                    .collect(),
                None => Vec::new(),
            };
            all.extend(new);
            obs::write(&all, &out)?;
            tracing::info!(
                rows = rep.rows,
                observations = rep.observations,
                rejected = rep.rejected.len(),
                total = all.len(),
                out = %out.display(),
                "observations written"
            );
        }
        Cmd::Match {
            graph,
            osm_keys,
            observations,
            previous,
            buffer_m,
            out,
            report,
        } => {
            let t = Instant::now();
            let (g, osm) = load_graph(&graph, osm_keys.as_deref())?;
            let snap = SnapIndex::new(&g);
            let obs = obs::read(&observations)?;
            let prev = match &previous {
                Some(p) => links::read(p)?,
                None => Vec::new(),
            };
            tracing::info!(rows = obs.len(), previous = prev.len(), "matching");
            let m = Matcher {
                graph: &g,
                snap: &snap,
                osm: &osm,
                cfg: MatchConfig {
                    buffer_m,
                    ..Default::default()
                },
            };
            let (ls, rep) = match_all(&m, &obs, &prev);
            links::write(&ls, &out)?;
            let mut reasons = std::collections::BTreeMap::<&str, usize>::new();
            for (_, u) in &rep.unmatched {
                *reasons.entry(u.as_str()).or_default() += 1;
            }
            tracing::info!(
                segments = rep.segments,
                high = rep.matched_high,
                low = rep.matched_low,
                reused = rep.reused,
                unmatched = rep.unmatched.len(),
                manual_lost = rep.manual_lost.len(),
                reasons = ?reasons,
                methods = ?rep.by_method,
                links = ls.len(),
                secs = t.elapsed().as_secs_f32(),
                out = %out.display(),
                "links written"
            );
            if let Some(p) = report {
                let v = serde_json::json!({
                    "graph_version": g.version(),
                    "segments": rep.segments,
                    "matched_high": rep.matched_high,
                    "matched_low": rep.matched_low,
                    "reused": rep.reused,
                    "by_method": rep.by_method,
                    "unmatched_by_reason": reasons,
                    "unmatched": rep.unmatched.iter().map(|(k, u)| serde_json::json!({
                        "source": k.0, "release": k.1, "segment_id": k.2,
                        "direction": k.3.as_str(), "reason": u.as_str(),
                    })).collect::<Vec<_>>(),
                    "manual_lost": rep.manual_lost.iter().map(|k| serde_json::json!({
                        "source": k.0, "release": k.1, "segment_id": k.2, "direction": k.3.as_str(),
                    })).collect::<Vec<_>>(),
                });
                std::fs::write(&p, serde_json::to_string_pretty(&v)?)?;
            }
        }
        Cmd::BuildSpeeds {
            graph,
            osm_keys,
            observations,
            links: links_path,
            version,
            include_low_confidence,
            min_samples,
            fill_slots,
            out,
            factors_out,
        } => {
            let (g, osm) = load_graph(&graph, osm_keys.as_deref())?;
            let obs = obs::read(&observations)?;
            let ls = links::read(&links_path)?;
            let cfg = AggregateConfig {
                include_low_confidence,
                min_samples,
                fill_slots,
                ..Default::default()
            };
            let o = aggregate(&g, &osm, &obs, &ls, &cfg);
            let version = version.unwrap_or_else(|| {
                format!("{}+{}", g.version(), chrono::Utc::now().format("%Y%m%d"))
            });
            let rs = RoadSpeeds::from_rows(&version, &g, &o.rows, o.sources.clone());
            rs.write(&out)?;
            tracing::info!(report = %serde_json::to_string(&o.report)?, out = %out.display(), "road speeds written");
            if let Some(p) = factors_out {
                waypath_speeds::factors::write_parquet(&p, &version, &o.factor_rows)?;
                tracing::info!(cells = o.factor_rows.len(), out = %p.display(), "factor table written");
            }
        }
        Cmd::Purge {
            observations,
            source,
            release,
            out,
        } => {
            let all = obs::read(&observations)?;
            let before = all.len();
            let kept: Vec<_> = all
                .into_iter()
                .filter(|o| {
                    !(o.source == source && release.as_ref().is_none_or(|r| *r == o.release))
                })
                .collect();
            obs::write(&kept, &out)?;
            tracing::info!(
                removed = before - kept.len(),
                kept = kept.len(),
                out = %out.display(),
                "purged; rebuild links and road speeds from this file"
            );
        }
    }
    Ok(())
}
