//! Tripcast configuration (`config/tripcast.example.toml`).

use anyhow::{bail, Context, Result};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Config {
    pub sample: SampleConfig,
    pub plan: PlanConfig,
    pub run: RunConfig,
    pub decompose: DecomposeConfig,
    pub fit: FitConfig,
    pub providers: Providers,
    /// Reference to the licence or written permission covering the use of
    /// provider data (copied into every manifest).
    pub licence: String,
}

impl Config {
    pub fn load(path: &Path) -> Result<Config> {
        let text =
            std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        let mut c: Config =
            toml::from_str(&text).with_context(|| format!("parsing {}", path.display()))?;
        let base = path.parent().unwrap_or(Path::new("."));
        if let Some(t) = &c.providers.simulated.truth {
            if t.is_relative() {
                c.providers.simulated.truth = Some(base.join(t));
            }
        }
        if let Some(u) = &c.run.usage_file {
            let text = u.to_string_lossy();
            if let Some(rest) = text.strip_prefix("~/") {
                let home = std::env::var_os("HOME").context("HOME is not set")?;
                c.run.usage_file = Some(PathBuf::from(home).join(rest));
            } else if u.is_relative() {
                c.run.usage_file = Some(base.join(u));
            }
        }
        c.validate()?;
        Ok(c)
    }

    pub fn validate(&self) -> Result<()> {
        for s in &self.sample.strata {
            if !(s.min_km > 0.0 && s.max_km > s.min_km) {
                bail!("stratum {}: need 0 < min_km < max_km", s.name);
            }
        }
        for (zone, per) in &self.sample.counts {
            zone.parse::<waypath_core::ZoneType>()
                .map_err(|e| anyhow::anyhow!("sample.counts: {e}"))?;
            for name in per.keys() {
                if !self.sample.strata.iter().any(|s| &s.name == name) {
                    bail!("sample.counts.{zone}: unknown stratum {name}");
                }
            }
        }
        if !(0.0..1.0).contains(&self.fit.holdout_share) {
            bail!("fit.holdout_share must be in [0, 1)");
        }
        if !(self.fit.min_factor > 0.0 && self.fit.max_factor > self.fit.min_factor) {
            bail!("fit: need 0 < min_factor < max_factor");
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stratum {
    pub name: String,
    /// Free-flow route length band, km.
    pub min_km: f64,
    pub max_km: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SampleConfig {
    pub seed: u64,
    pub strata: Vec<Stratum>,
    /// Pairs per origin zone type and stratum.
    pub counts: BTreeMap<String, BTreeMap<String, u32>>,
    /// Optional areas, `[min_lng, min_lat, max_lng, max_lat]`: both ends of
    /// every pair must fall in one of them (e.g. the Phase 0 pilot).
    pub areas: Vec<[f64; 4]>,
    /// Destination attempts per pair before giving up.
    pub max_tries: u32,
    /// Road length / straight distance, used to aim destinations.
    pub detour: f64,
}

impl Default for SampleConfig {
    fn default() -> Self {
        let strata = vec![
            Stratum {
                name: "short".into(),
                min_km: 2.0,
                max_km: 5.0,
            },
            Stratum {
                name: "medium".into(),
                min_km: 5.0,
                max_km: 15.0,
            },
            Stratum {
                name: "long".into(),
                min_km: 15.0,
                max_km: 40.0,
            },
            Stratum {
                name: "intercity".into(),
                min_km: 40.0,
                max_km: 150.0,
            },
        ];
        let row = |a, b, c, d| -> BTreeMap<String, u32> {
            [("short", a), ("medium", b), ("long", c), ("intercity", d)]
                .into_iter()
                .map(|(k, v)| (k.to_string(), v))
                .collect()
        };
        // Phase 1 (design A8): 600 pairs.
        let counts = [
            ("metro_core", row(40, 40, 30, 10)),
            ("metro_periphery", row(40, 40, 40, 30)),
            ("secondary_city", row(30, 30, 30, 30)),
            ("rural", row(30, 40, 60, 80)),
        ]
        .into_iter()
        .map(|(k, v)| (k.to_string(), v))
        .collect();
        SampleConfig {
            seed: 1,
            strata,
            counts,
            areas: Vec::new(),
            max_tries: 40,
            detour: 1.3,
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PlanConfig {
    /// Slots to query, as `day_type:index` (e.g. `mon_thu:3`) or `all`.
    pub slots: Vec<String>,
    /// Local dates (YYYY-MM-DD) never used as departure days: public
    /// holidays, Lebaran weeks. Travel on them is not typical.
    pub skip_dates: Vec<String>,
}

impl Default for PlanConfig {
    fn default() -> Self {
        PlanConfig {
            slots: vec!["all".into()],
            skip_dates: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RunConfig {
    /// Calls in flight at once.
    pub concurrency: usize,
    /// Upper bound on calls started per second.
    pub max_per_second: f64,
    /// Attempts per job (rate limits and transient errors are retried).
    pub max_attempts: u32,
    /// Departure must be at least this far in the future when queried.
    pub min_lead_minutes: i64,
    /// Keep the provider's route geometry in the call log. Off by default:
    /// the licence may not allow storing it (design A4).
    pub keep_geometry: bool,
    /// HTTP timeout per call.
    pub timeout_secs: u64,
    /// Usage ledger shared by every run (see `usage`); default
    /// `~/.config/waypath/usage.jsonl`.
    pub usage_file: Option<PathBuf>,
}

impl Default for RunConfig {
    fn default() -> Self {
        RunConfig {
            concurrency: 4,
            max_per_second: 5.0,
            max_attempts: 4,
            min_lead_minutes: 60,
            keep_geometry: false,
            timeout_secs: 30,
            usage_file: None,
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DecomposeConfig {
    /// If the whole route does not match, it is matched in the longest runs
    /// possible; this much of the route is skipped past each spot where it
    /// disagrees with our map.
    pub skip_m: f64,
    /// Observations whose matched share of the route is lower are not used.
    pub min_coverage: f64,
}

impl Default for DecomposeConfig {
    fn default() -> Self {
        DecomposeConfig {
            skip_m: 200.0,
            min_coverage: 0.9,
        }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct FitConfig {
    pub min_factor: f64,
    pub max_factor: f64,
    /// Weight of the smoothness penalty between adjacent slots, in units of
    /// one observation lying wholly on the cell.
    pub smooth: f64,
    /// Weight pulling a zone cell towards its all-zone parent.
    pub ridge: f64,
    /// A cell counts an observation when the cell carries at least this
    /// share of the route's free-flow time.
    pub min_share: f64,
    /// Observations per cell for `high` confidence.
    pub min_obs: u32,
    /// Huber threshold on relative error, for robustness to odd routes.
    pub huber: f64,
    /// Share of pairs held out for validation.
    pub holdout_share: f64,
    pub holdout_seed: u64,
}

impl Default for FitConfig {
    fn default() -> Self {
        FitConfig {
            min_factor: 0.1,
            max_factor: 1.2,
            smooth: 0.5,
            ridge: 1.0,
            min_share: 0.1,
            min_obs: 8,
            huber: 0.15,
            holdout_share: 0.2,
            holdout_seed: 7,
        }
    }
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Providers {
    pub here: HttpProvider,
    pub tomtom: HttpProvider,
    pub simulated: SimulatedProvider,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct HttpProvider {
    /// Environment variable holding the API key (never put the key here).
    pub api_key_env: String,
    /// Override for tests or a proxy; empty = the provider's public URL.
    pub base_url: String,
    /// Requests per calendar month (UTC), counted in the usage ledger across
    /// all campaigns and runs; the run stops when reached. Keep it below the
    /// free tier: the provider's month may start at another time. 0 = no
    /// limit.
    pub monthly_limit: u64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SimulatedProvider {
    /// Factor table used as the ground truth; built-in synthetic table if unset.
    pub truth: Option<PathBuf>,
    /// Multiplicative noise on durations: uniform in [1 - noise, 1 + noise].
    pub noise: f64,
    /// Random offset added to every route point, metres.
    pub jitter_m: f64,
    pub seed: u64,
}

impl Default for SimulatedProvider {
    fn default() -> Self {
        SimulatedProvider {
            truth: None,
            noise: 0.05,
            jitter_m: 3.0,
            seed: 11,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn example_config_parses() {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../config/tripcast.example.toml");
        let c = Config::load(&p).unwrap();
        let total: u32 = c.sample.counts.values().flat_map(|m| m.values()).sum();
        assert!(total > 0);
    }

    #[test]
    fn rejects_unknown_stratum_and_zone() {
        let mut c = Config::default();
        c.sample.counts.insert("nowhere".into(), BTreeMap::new());
        assert!(c.validate().is_err());
        let mut c = Config::default();
        c.sample
            .counts
            .get_mut("rural")
            .unwrap()
            .insert("huge".into(), 1);
        assert!(c.validate().is_err());
        assert!(Config::default().validate().is_ok());
    }
}
