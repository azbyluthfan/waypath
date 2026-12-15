//! Server configuration (TOML). See `config/server.example.toml`.

use serde::Deserialize;
use std::path::PathBuf;
use waypath_speeds::SpeedConfig;

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ServerConfig {
    #[serde(default = "default_listen")]
    pub listen: String,
    pub graph: PathBuf,
    /// Optional factor table. Missing or invalid -> free-flow.
    #[serde(default)]
    pub factors: Option<PathBuf>,
    /// Optional per-road speeds built for this graph by `waypath-traffic
    /// build-speeds`. Missing, invalid or built for another graph -> not used
    /// (the factor table still applies). Loaded at startup.
    #[serde(default)]
    pub road_speeds: Option<PathBuf>,
    /// Landmarks for car and motorbike routes (ALT), built in the background
    /// at startup and after each factor reload: 4 bytes per node per
    /// landmark, about 150 MB for Java with 8. 0 = off. Routes are the same either way;
    /// until they are ready, searches run without them.
    #[serde(default = "default_landmarks")]
    pub landmarks: usize,
    /// How often to check the factor file for changes (seconds, 0 = never).
    #[serde(default = "default_poll")]
    pub factor_poll_secs: u64,
    /// Search threads (0 = number of CPU cores).
    #[serde(default)]
    pub search_threads: usize,
    #[serde(default)]
    pub limits: Limits,
    #[serde(default)]
    pub speeds: SpeedConfig,
    #[serde(default)]
    pub isochrone: IsochroneConfig,
    /// Job queue on Redis (SubmitIsochrone, GetJob, WatchJob). Absent: those
    /// calls answer UNIMPLEMENTED.
    #[serde(default)]
    pub jobs: Option<JobsConfig>,
}

/// Job queue settings. One Redis serves every replica: each takes
/// submissions (`api`) and/or runs queued jobs (`worker`).
#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct JobsConfig {
    /// e.g. `redis://redis:6379/0`.
    pub redis_url: String,
    /// Prefix of every Redis key, so several deployments can share a Redis.
    pub key_prefix: String,
    /// Accept SubmitIsochrone / GetJob / WatchJob.
    pub api: bool,
    /// Run queued jobs on this replica's search threads.
    pub worker: bool,
    /// Jobs run at once by this replica (0 = search_threads).
    pub workers: usize,
    /// Refuse a submission when its estimated wait exceeds this (seconds).
    pub max_wait_s: u64,
    /// Requests accepted per SubmitIsochrone call.
    pub max_submit: usize,
    /// A job not started within this many seconds expires unrun.
    pub queue_ttl_s: u64,
    /// Results are kept this long after finishing (seconds).
    pub result_ttl_s: u64,
    /// A running job whose worker went silent this long is retried elsewhere.
    pub claim_idle_s: u64,
    /// Whole-cluster jobs/s assumed for wait estimates until 10 s of
    /// completions are measured (0 = this replica's workers x 20).
    pub assumed_rate_per_s: f64,
    /// Identical requests share one job while it is queued or its result kept.
    pub dedup: bool,
}

impl Default for JobsConfig {
    fn default() -> Self {
        JobsConfig {
            redis_url: "redis://127.0.0.1:6379/0".into(),
            key_prefix: "waypath".into(),
            api: true,
            worker: true,
            workers: 0,
            max_wait_s: 600,
            max_submit: 1000,
            queue_ttl_s: 900,
            result_ttl_s: 900,
            claim_idle_s: 120,
            assumed_rate_per_s: 0.0,
            dedup: true,
        }
    }
}

fn default_listen() -> String {
    "0.0.0.0:50051".into()
}
fn default_landmarks() -> usize {
    8
}

fn default_poll() -> u64 {
    30
}

#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Limits {
    pub max_isochrone_s_walk: u32,
    pub max_isochrone_s_cycle: u32,
    pub max_isochrone_s_motorbike: u32,
    pub max_isochrone_s_car: u32,
    pub max_durations: usize,
    pub max_paths: usize,
    pub snap_radius_m: f64,
    /// Upper bound on one search, also capped by the client's gRPC deadline.
    pub search_timeout_ms: u64,
    /// Alternatives: weight multiplier for edges of found paths.
    pub alternative_penalty: f32,
    pub alternative_max_iterations: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            max_isochrone_s_walk: 3600,
            max_isochrone_s_cycle: 3600,
            max_isochrone_s_motorbike: 7200,
            max_isochrone_s_car: 7200,
            max_durations: 6,
            max_paths: 5,
            snap_radius_m: 500.0,
            search_timeout_ms: 10_000,
            alternative_penalty: 1.4,
            alternative_max_iterations: 12,
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct IsochroneConfig {
    pub default_h3_resolution: u8,
    /// H3 resolutions whose cells are precomputed per road at startup (fast
    /// H3 isochrones). Unset: the default resolution only. `[]`: none.
    /// Other resolutions still work, about 30x slower.
    pub h3_index_resolutions: Option<Vec<u8>>,
    /// Raster cell size near metro centers / elsewhere.
    pub cell_m_metro: f64,
    pub cell_m_other: f64,
    pub buffer_m: f64,
    pub default_simplify_m: f64,
    pub max_raster_cells: usize,
}

impl Default for IsochroneConfig {
    fn default() -> Self {
        IsochroneConfig {
            default_h3_resolution: 9,
            h3_index_resolutions: None,
            cell_m_metro: 50.0,
            cell_m_other: 100.0,
            buffer_m: 150.0,
            default_simplify_m: 20.0,
            max_raster_cells: 4_000_000,
        }
    }
}

impl ServerConfig {
    pub fn load(path: &std::path::Path) -> anyhow::Result<Self> {
        let s = std::fs::read_to_string(path)?;
        let mut cfg: ServerConfig = toml::from_str(&s)?;
        // Relative paths are relative to the config file.
        let base = path.parent().unwrap_or(std::path::Path::new("."));
        if cfg.graph.is_relative() {
            cfg.graph = base.join(&cfg.graph);
        }
        if let Some(f) = cfg.factors.as_mut().filter(|f| f.is_relative()) {
            *f = base.join(&*f);
        }
        if let Some(f) = cfg.road_speeds.as_mut().filter(|f| f.is_relative()) {
            *f = base.join(&*f);
        }
        Ok(cfg)
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn example_config_parses() {
        let s = include_str!("../../../config/server.example.toml");
        let c: super::ServerConfig = toml::from_str(s).unwrap();
        assert_eq!(
            format!("{:?}", c.limits),
            format!("{:?}", super::Limits::default())
        );
    }
}
