//! Publisher (design A6 [8]): the factor table Waypath loads, plus a JSON
//! manifest describing where it came from and how good it is.
//!
//! The published table is fitted on all observations; the validation in the
//! manifest comes from the separate 80/20 fit, so it measures the method on
//! unseen pairs.

use anyhow::Result;
use serde::Serialize;
use std::path::Path;
use waypath_speeds::{factors::write_parquet, FactorRow, FactorTable};

use crate::config::{Config, FitConfig};
use crate::fit::ObsReport;
use crate::validate::Report;

#[derive(Serialize)]
pub struct Manifest<'a> {
    pub version: &'a str,
    /// `table` (zone x class x slot) or `per_slot` (one factor per slot).
    pub model: &'a str,
    /// Manual adjustment applied after the fit: traffic times x this.
    /// 1.0 = provider fit as is. The validation numbers are for the
    /// unadjusted fit.
    pub time_scale: f64,
    pub created_at: String,
    pub factors_file: String,
    pub licence: &'a str,
    pub observations: &'a ObsReport,
    pub rows: usize,
    pub high_confidence_rows: usize,
    pub fit: &'a FitConfig,
    pub min_coverage: f64,
    pub validation: Option<&'a Report>,
}

#[allow(clippy::too_many_arguments)]
pub fn publish(
    rows: &[FactorRow],
    model: &str,
    time_scale: f64,
    version: &str,
    factors: &Path,
    manifest: &Path,
    cfg: &Config,
    obs: &ObsReport,
    validation: Option<&Report>,
) -> Result<()> {
    // Same checks the server applies when loading.
    FactorTable::from_rows(version, rows)?;
    let tmp = factors.with_extension("tmp.parquet");
    write_parquet(&tmp, version, rows)?;
    FactorTable::load_parquet(&tmp)?;
    std::fs::rename(&tmp, factors)?;
    let m = Manifest {
        version,
        model,
        time_scale,
        created_at: chrono::Utc::now().to_rfc3339(),
        factors_file: factors
            .file_name()
            .map(|f| f.to_string_lossy().into_owned())
            .unwrap_or_default(),
        licence: &cfg.licence,
        observations: obs,
        rows: rows.len(),
        high_confidence_rows: rows.iter().filter(|r| r.high_confidence).count(),
        fit: &cfg.fit,
        min_coverage: cfg.decompose.min_coverage,
        validation,
    };
    std::fs::write(manifest, serde_json::to_string_pretty(&m)?)?;
    Ok(())
}
