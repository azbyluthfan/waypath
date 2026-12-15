//! Validator (design A6 [7]): fit on 80% of pairs, predict the other 20%.
//!
//! Three predictions of each held-out route's duration are compared with
//! what the provider said:
//! - `free_flow`: our free-flow time (factor 1), the engine without traffic;
//! - `slot_multiplier`: one factor per slot for everything, the simplest
//!   possible traffic model (design A8 Phase 0's question: is that enough?);
//! - `factor_table`: the fitted table, looked up the way the server does
//!   (zone cell, then `*` parent, then adjacent slots, then free-flow).
//!
//! Errors are absolute percentage errors; the report gives median and P90,
//! overall and by stratum, origin zone, day type and peak versus off-peak.

use serde::Serialize;
use std::collections::BTreeMap;
use waypath_speeds::{FactorSource, FactorTable};

use crate::config::FitConfig;
use crate::fit::{fit, Obs};
use crate::plan::priority;

pub fn is_holdout(pair_id: u32, share: f64, seed: u64) -> bool {
    let mut z = (pair_id as u64) ^ seed.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    ((z % 1_000_000) as f64) < share * 1_000_000.0
}

/// Predicted duration with a factor table, as the server would compute it.
pub fn predict(o: &Obs, table: &FactorTable) -> f64 {
    o.parts
        .iter()
        .map(|&(z, c, s)| {
            let r = table.lookup(z, c, o.slot);
            let f = if r.source == FactorSource::Missing {
                1.0
            } else {
                r.factor as f64
            };
            s / f
        })
        .sum()
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct Errors {
    pub n: usize,
    pub median_pct: f64,
    pub p90_pct: f64,
}

fn summarise(mut v: Vec<f64>) -> Errors {
    if v.is_empty() {
        return Errors::default();
    }
    v.sort_by(f64::total_cmp);
    let q = |p: f64| v[((v.len() - 1) as f64 * p).round() as usize] * 100.0;
    Errors {
        n: v.len(),
        median_pct: q(0.5),
        p90_pct: q(0.9),
    }
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct Comparison {
    pub free_flow: Errors,
    pub slot_multiplier: Errors,
    pub factor_table: Errors,
}

#[derive(Debug, Default, Serialize)]
pub struct Report {
    pub train_obs: usize,
    pub holdout_obs: usize,
    pub holdout_pairs: usize,
    pub overall: Comparison,
    pub by_group: BTreeMap<String, Comparison>,
}

pub fn validate(obs: &[Obs], cfg: &FitConfig) -> anyhow::Result<Report> {
    let (test, train): (Vec<&Obs>, Vec<&Obs>) = obs
        .iter()
        .partition(|o| is_holdout(o.pair_id, cfg.holdout_share, cfg.holdout_seed));
    let train_owned: Vec<Obs> = train.iter().map(|o| (*o).clone()).collect();
    let table = FactorTable::from_rows("validation", &fit(&train_owned, cfg))?;

    // One multiplier per slot (least squares on relative error, like the fit).
    let mult: Vec<f64> = crate::fit::slot_multipliers(&train)
        .into_iter()
        .map(|m| m.map_or(1.0, |(m, _)| m))
        .collect();

    let mut groups: BTreeMap<String, [Vec<f64>; 3]> = BTreeMap::new();
    let mut pairs = std::collections::BTreeSet::new();
    for o in &test {
        pairs.insert(o.pair_id);
        let ape = |pred: f64| (pred - o.observed_s).abs() / o.observed_s;
        let e = [
            ape(o.free_flow_s()),
            ape(o.free_flow_s() * mult[o.slot.ordinal()]),
            ape(predict(o, &table)),
        ];
        let peak = if priority(o.slot) == 0 {
            "peak"
        } else {
            "off_peak"
        };
        for key in [
            "all".to_string(),
            format!("stratum/{}", o.stratum),
            format!("origin_zone/{}", o.origin_zone),
            format!("day_type/{}", o.slot.day_type),
            format!("time/{peak}"),
        ] {
            let g = groups.entry(key).or_default();
            for (k, v) in e.iter().enumerate() {
                g[k].push(*v);
            }
        }
    }
    let mut by_group: BTreeMap<String, Comparison> = groups
        .into_iter()
        .map(|(k, [a, b, c])| {
            (
                k,
                Comparison {
                    free_flow: summarise(a),
                    slot_multiplier: summarise(b),
                    factor_table: summarise(c),
                },
            )
        })
        .collect();
    Ok(Report {
        train_obs: train.len(),
        holdout_obs: test.len(),
        holdout_pairs: pairs.len(),
        overall: by_group.remove("all").unwrap_or_default(),
        by_group,
    })
}

impl Report {
    /// Plain-text table for the terminal.
    pub fn table(&self) -> String {
        let mut s = format!(
            "holdout: {} observations on {} pairs (trained on {})\n{:<28} {:>18} {:>18} {:>18}\n",
            self.holdout_obs,
            self.holdout_pairs,
            self.train_obs,
            "group (n)",
            "free-flow p50/p90",
            "per-slot p50/p90",
            "table p50/p90"
        );
        let mut line = |name: &str, c: &Comparison| {
            let f = |e: &Errors| format!("{:.1}% / {:.1}%", e.median_pct, e.p90_pct);
            s.push_str(&format!(
                "{:<28} {:>18} {:>18} {:>18}\n",
                format!("{name} ({})", c.free_flow.n),
                f(&c.free_flow),
                f(&c.slot_multiplier),
                f(&c.factor_table)
            ));
        };
        line("all", &self.overall);
        for (k, c) in &self.by_group {
            line(k, c);
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn holdout_split_is_stable_and_sized() {
        let n = (0..10_000).filter(|&i| is_holdout(i, 0.2, 7)).count();
        assert!((1800..2200).contains(&n), "{n}");
        assert_eq!(is_holdout(42, 0.2, 7), is_holdout(42, 0.2, 7));
        assert_eq!((0..100).filter(|&i| is_holdout(i, 0.0, 7)).count(), 0);
    }
}
