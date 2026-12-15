//! Factor fitter (design A6 [6]).
//!
//! Model, per observation (one route at one slot):
//!
//! ```text
//! observed_s  ~  sum over cells c of  free_flow_s(c) * x(c, slot),   x = 1 / factor
//! ```
//!
//! which is linear in `x`. Each row is divided by `observed_s`, so the fit
//! minimises relative error (what the validator reports). Per day type, all
//! 20 slots are solved together:
//!
//! - **Bounds:** factor in `[min_factor, max_factor]` (0.1-1.2).
//! - **Smoothness:** `smooth * (x(c, j) - x(c, j + 1))^2` (relative) between adjacent
//!   slots, so sparse slots borrow from their neighbours.
//! - **Two stages:** first one factor per (road class, slot) over all zones
//!   (the `*` parent rows the server falls back to), lightly pulled to 1;
//!   then per (zone type, class, slot), pulled towards that parent with
//!   weight `ridge`. A cell with little data stays near its parent instead
//!   of absorbing noise, and collinear cells (always travelled together) are
//!   still determined. Both penalties are in units of one observation
//!   lying wholly on the cell; a route crossing several cells counts for
//!   less on each, so they stay small (defaults 0.5 and 1).
//! - **Robust:** Huber weights on the relative residual (threshold `huber`),
//!   five reweighting passes, so a few odd routes do not drag a cell.
//!
//! Solved by projected Gauss-Seidel on the normal equations (at most 400
//! unknowns per day type).

use std::collections::{BTreeMap, HashMap};
use waypath_core::{DayType, RoadClass, Slot, ZoneType};
use waypath_speeds::FactorRow;

use crate::config::FitConfig;
use crate::store::{CallRecord, CallStatus, Pair};

/// One usable observation.
#[derive(Clone, Debug)]
pub struct Obs {
    pub pair_id: u32,
    pub stratum: String,
    pub origin_zone: ZoneType,
    pub slot: Slot,
    pub observed_s: f64,
    /// Free-flow seconds per cell, scaled up to the whole route when part of
    /// it was not matched.
    pub parts: Vec<(ZoneType, RoadClass, f64)>,
}

impl Obs {
    pub fn free_flow_s(&self) -> f64 {
        self.parts.iter().map(|p| p.2).sum()
    }
}

#[derive(Debug, Default, serde::Serialize)]
pub struct ObsReport {
    pub calls: usize,
    pub used: usize,
    pub no_route: usize,
    pub failed: usize,
    pub low_coverage: usize,
    pub unknown_pair: usize,
    pub other_campaign: usize,
    pub graph_versions: Vec<String>,
    pub campaigns: Vec<String>,
    pub providers: BTreeMap<String, usize>,
}

/// Usable observations from the call log: successful, from the campaign (if
/// given), with at least `min_coverage` of the route matched.
pub fn observations(
    calls: &[CallRecord],
    pairs: &[Pair],
    campaign: Option<&str>,
    min_coverage: f64,
) -> (Vec<Obs>, ObsReport) {
    let by_id: HashMap<u32, &Pair> = pairs.iter().map(|p| (p.pair_id, p)).collect();
    let mut rep = ObsReport {
        calls: calls.len(),
        ..Default::default()
    };
    // Last record per job wins (a job is only called again after a failure).
    let mut last: BTreeMap<&str, &CallRecord> = BTreeMap::new();
    for c in calls {
        if campaign.is_some_and(|k| k != c.campaign) {
            rep.other_campaign += 1;
            continue;
        }
        last.insert(&c.job_id, c);
    }
    let mut out = Vec::new();
    let mut versions = std::collections::BTreeSet::new();
    let mut campaigns = std::collections::BTreeSet::new();
    for c in last.into_values() {
        match c.status {
            CallStatus::NoRoute => rep.no_route += 1,
            CallStatus::Failed => rep.failed += 1,
            CallStatus::Ok => {
                let Some(p) = by_id.get(&c.pair_id) else {
                    rep.unknown_pair += 1;
                    continue;
                };
                let (Some(dur), cov) = (c.duration_s, c.coverage()) else {
                    rep.failed += 1;
                    continue;
                };
                if cov < min_coverage || c.cells.is_empty() || dur <= 0.0 {
                    rep.low_coverage += 1;
                    continue;
                }
                rep.used += 1;
                *rep.providers.entry(c.provider.clone()).or_default() += 1;
                versions.insert(c.graph_version.clone());
                campaigns.insert(c.campaign.clone());
                out.push(Obs {
                    pair_id: c.pair_id,
                    stratum: p.stratum.clone(),
                    origin_zone: p.origin_zone,
                    slot: c.slot(),
                    observed_s: dur,
                    parts: c
                        .cells
                        .iter()
                        .map(|x| (x.zone, x.class, x.free_flow_s / cov))
                        .collect(),
                });
            }
        }
    }
    rep.graph_versions = versions.into_iter().collect();
    rep.campaigns = campaigns.into_iter().collect();
    (out, rep)
}

const PER_DAY: usize = Slot::PER_DAY;

/// Bounded, smoothed, ridge-regularised least squares (see module docs).
/// Variables are `cell * PER_DAY + slot_index`.
struct Problem {
    n: usize,
    /// Rows: sparse coefficients (var, a) with target 1.
    rows: Vec<Vec<(usize, f64)>>,
    prior: Vec<f64>,
    ridge: f64,
    smooth: f64,
    lo: f64,
    hi: f64,
    huber: f64,
}

impl Problem {
    fn solve(&self) -> Vec<f64> {
        let n = self.n;
        let mut x: Vec<f64> = self
            .prior
            .iter()
            .map(|p| p.clamp(self.lo, self.hi))
            .collect();
        let mut w = vec![1.0; self.rows.len()];
        for _pass in 0..5 {
            let mut h = vec![0.0; n * n];
            let mut g = vec![0.0; n];
            for (row, &wi) in self.rows.iter().zip(&w) {
                for &(u, au) in row {
                    g[u] += wi * au;
                    for &(v, av) in row {
                        h[u * n + v] += wi * au * av;
                    }
                }
            }
            // Penalties in units of one observation lying wholly on the
            // cell: such a row has coefficient 1/x, so its weight on x is
            // 1/x^2. Scaling by 1/prior^2 keeps "ridge = 1" meaning one
            // pseudo-observation at the prior, at any congestion level.
            for v in 0..n {
                let k = 1.0 / (self.prior[v] * self.prior[v]);
                h[v * n + v] += self.ridge * k;
                g[v] += self.ridge * k * self.prior[v];
                if v % PER_DAY + 1 < PER_DAY {
                    let u = v + 1;
                    let ks = self.smooth / (self.prior[v] * self.prior[u]);
                    h[v * n + v] += ks;
                    h[u * n + u] += ks;
                    h[v * n + u] -= ks;
                    h[u * n + v] -= ks;
                }
            }
            for _ in 0..20_000 {
                let mut change: f64 = 0.0;
                for v in 0..n {
                    let hv = &h[v * n..(v + 1) * n];
                    let s: f64 = hv.iter().zip(&x).map(|(a, b)| a * b).sum::<f64>() - hv[v] * x[v];
                    let nx = ((g[v] - s) / hv[v]).clamp(self.lo, self.hi);
                    change = change.max((nx - x[v]).abs());
                    x[v] = nx;
                }
                if change < 1e-10 {
                    break;
                }
            }
            for (row, wi) in self.rows.iter().zip(&mut w) {
                let r = (row.iter().map(|&(v, a)| a * x[v]).sum::<f64>() - 1.0).abs();
                *wi = if r <= self.huber { 1.0 } else { self.huber / r };
            }
        }
        x
    }
}

fn cell2(z: ZoneType, c: RoadClass) -> usize {
    z as usize * RoadClass::COUNT + c as usize
}

/// Fits the factor table: `*` rows per (class, slot) and zone rows per
/// (zone type, class, slot), each with its observation count and confidence.
/// Cells no observation touches are left out (the server then falls back).
/// Time multiplier per slot for whole routes (`observed ~ free_flow x m`),
/// least squares on relative error, with the number of observations; `None`
/// for slots with no observation.
pub fn slot_multipliers(obs: &[&Obs]) -> Vec<Option<(f64, usize)>> {
    let mut num = vec![0.0; Slot::COUNT];
    let mut den = vec![0.0; Slot::COUNT];
    let mut n = vec![0usize; Slot::COUNT];
    for o in obs {
        let a = o.free_flow_s() / o.observed_s;
        let i = o.slot.ordinal();
        num[i] += a;
        den[i] += a * a;
        n[i] += 1;
    }
    (0..Slot::COUNT)
        .map(|i| (den[i] > 0.0).then(|| (num[i] / den[i], n[i])))
        .collect()
}

/// The simple model: one factor per slot for every zone and class, as
/// all-zones (`*`) rows per class, so the server loads it as a normal table.
pub fn fit_per_slot(obs: &[Obs], cfg: &FitConfig) -> Vec<FactorRow> {
    let refs: Vec<&Obs> = obs.iter().collect();
    let mut rows = Vec::new();
    for (i, m) in slot_multipliers(&refs).into_iter().enumerate() {
        let Some((m, n)) = m else { continue };
        let slot = Slot::new(DayType::ALL[i / Slot::PER_DAY], (i % Slot::PER_DAY) as u8)
            .expect("slot ordinal");
        let factor = (1.0 / m).clamp(cfg.min_factor, cfg.max_factor);
        for class in RoadClass::ALL {
            rows.push(FactorRow {
                zone: None,
                class,
                slot,
                factor,
                n_obs: Some(n as i64),
                high_confidence: n >= cfg.min_obs as usize,
            });
        }
    }
    rows
}

pub fn fit(obs: &[Obs], cfg: &FitConfig) -> Vec<FactorRow> {
    let (lo, hi) = (1.0 / cfg.max_factor, 1.0 / cfg.min_factor);
    let n_cells = ZoneType::ALL.len() * RoadClass::COUNT;
    let mut rows_out = Vec::new();
    for day in DayType::ALL {
        let day_obs: Vec<&Obs> = obs.iter().filter(|o| o.slot.day_type == day).collect();
        if day_obs.is_empty() {
            continue;
        }
        // Observation counts: the cell carries at least min_share of the route.
        let mut n1 = vec![0u32; RoadClass::COUNT * PER_DAY];
        let mut n2 = vec![0u32; n_cells * PER_DAY];
        for o in &day_obs {
            let total = o.free_flow_s().max(1e-9);
            let j = o.slot.index as usize;
            let mut by1 = [0.0; RoadClass::COUNT];
            let mut by2 = vec![0.0; n_cells];
            for &(z, c, s) in &o.parts {
                by1[c as usize] += s;
                by2[cell2(z, c)] += s;
            }
            for (c, s) in by1.iter().enumerate() {
                if s / total >= cfg.min_share {
                    n1[c * PER_DAY + j] += 1;
                }
            }
            for (k, s) in by2.iter().enumerate() {
                if s / total >= cfg.min_share {
                    n2[k * PER_DAY + j] += 1;
                }
            }
        }

        // Stage 1: per class.
        let rows1: Vec<Vec<(usize, f64)>> = day_obs
            .iter()
            .map(|o| {
                let mut by = [0.0; RoadClass::COUNT];
                for &(_, c, s) in &o.parts {
                    by[c as usize] += s;
                }
                by.iter()
                    .enumerate()
                    .filter(|(_, s)| **s > 0.0)
                    .map(|(c, s)| (c * PER_DAY + o.slot.index as usize, s / o.observed_s))
                    .collect()
            })
            .collect();
        let x1 = Problem {
            n: RoadClass::COUNT * PER_DAY,
            rows: rows1,
            prior: vec![1.0; RoadClass::COUNT * PER_DAY],
            ridge: 0.5,
            smooth: cfg.smooth,
            lo,
            hi,
            huber: cfg.huber,
        }
        .solve();

        // Stage 2: per zone and class, pulled towards the class value.
        let rows2: Vec<Vec<(usize, f64)>> = day_obs
            .iter()
            .map(|o| {
                let mut by = vec![0.0; n_cells];
                for &(z, c, s) in &o.parts {
                    by[cell2(z, c)] += s;
                }
                by.iter()
                    .enumerate()
                    .filter(|(_, s)| **s > 0.0)
                    .map(|(k, s)| (k * PER_DAY + o.slot.index as usize, s / o.observed_s))
                    .collect()
            })
            .collect();
        let prior2: Vec<f64> = (0..n_cells * PER_DAY)
            .map(|v| {
                let (k, j) = (v / PER_DAY, v % PER_DAY);
                x1[(k % RoadClass::COUNT) * PER_DAY + j]
            })
            .collect();
        let x2 = Problem {
            n: n_cells * PER_DAY,
            rows: rows2,
            prior: prior2,
            ridge: cfg.ridge,
            smooth: cfg.smooth,
            lo,
            hi,
            huber: cfg.huber,
        }
        .solve();

        for j in 0..PER_DAY {
            let slot = Slot::new(day, j as u8).expect("in range");
            for c in RoadClass::ALL {
                let n = n1[c as usize * PER_DAY + j];
                if n > 0 {
                    rows_out.push(FactorRow {
                        zone: None,
                        class: c,
                        slot,
                        factor: 1.0 / x1[c as usize * PER_DAY + j],
                        n_obs: Some(n as i64),
                        high_confidence: n >= cfg.min_obs,
                    });
                }
                for z in ZoneType::ALL {
                    let k = cell2(z, c);
                    let n = n2[k * PER_DAY + j];
                    if n > 0 {
                        rows_out.push(FactorRow {
                            zone: Some(z),
                            class: c,
                            slot,
                            factor: 1.0 / x2[k * PER_DAY + j],
                            n_obs: Some(n as i64),
                            high_confidence: n >= cfg.min_obs,
                        });
                    }
                }
            }
        }
    }
    rows_out
}

#[cfg(test)]
mod tests_support {
    use super::*;
    use crate::provider::rand_free::Rng;

    /// Truth: depends on zone, class and slot. Routes mix 1-3 cells.
    pub fn truth(z: ZoneType, c: RoadClass, s: Slot) -> f64 {
        let depth = [0.5, 0.4, 0.25, 0.1][z as usize] * [0.6, 1.0, 0.8, 0.6, 0.4][c as usize];
        let peak = if (2..=5).contains(&s.index) || (12..=15).contains(&s.index) {
            1.0
        } else {
            0.3
        };
        1.0 - depth * peak
    }

    pub fn synthetic(n_routes: usize, noise: f64, seed: u64) -> Vec<Obs> {
        let mut rng = Rng::new(seed);
        let mut out = Vec::new();
        for r in 0..n_routes {
            let k = 1 + (rng.u64() % 3) as usize;
            let parts: Vec<(ZoneType, RoadClass, f64)> = (0..k)
                .map(|_| {
                    let z = ZoneType::ALL[(rng.u64() % 4) as usize];
                    let c = RoadClass::ALL[(rng.u64() % 4) as usize]; // no minor
                    (z, c, 100.0 + rng.f64() * 900.0)
                })
                .collect();
            for j in 0..PER_DAY as u8 {
                let slot = Slot::new(DayType::MonThu, j).unwrap();
                let t: f64 = parts.iter().map(|&(z, c, s)| s / truth(z, c, slot)).sum();
                out.push(Obs {
                    pair_id: r as u32,
                    stratum: "x".into(),
                    origin_zone: parts[0].0,
                    slot,
                    observed_s: t * (1.0 + noise * (2.0 * rng.f64() - 1.0)),
                    parts: parts.clone(),
                });
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use super::tests_support::*;

    #[test]
    fn recovers_truth_without_noise() {
        let obs = synthetic(400, 0.0, 1);
        let cfg = FitConfig {
            smooth: 0.01,
            ridge: 0.01,
            ..Default::default()
        };
        let rows = fit(&obs, &cfg);
        let mut worst: f64 = 0.0;
        for r in rows
            .iter()
            .filter(|r| r.zone.is_some() && r.high_confidence)
        {
            let t = truth(r.zone.unwrap(), r.class, r.slot);
            worst = worst.max((r.factor - t).abs() / t);
        }
        assert!(worst < 0.01, "worst relative error {worst}");
        // Every (zone, class) used, at every slot.
        assert_eq!(rows.iter().filter(|r| r.zone.is_some()).count(), 4 * 4 * 20);
    }

    #[test]
    fn noise_outliers_and_bounds() {
        let mut obs = synthetic(400, 0.1, 2);
        // A few absurd routes (ten times slower) must not drag the cells.
        for o in obs.iter_mut().step_by(97) {
            o.observed_s *= 10.0;
        }
        let rows = fit(&obs, &FitConfig::default());
        let mut errs: Vec<f64> = rows
            .iter()
            .filter(|r| r.zone.is_some() && r.high_confidence)
            .map(|r| {
                let t = truth(r.zone.unwrap(), r.class, r.slot);
                (r.factor - t).abs() / t
            })
            .collect();
        errs.sort_by(f64::total_cmp);
        let p90 = errs[errs.len() * 9 / 10];
        assert!(p90 < 0.05, "p90 relative error {p90}");
        assert!(rows
            .iter()
            .all(|r| (0.1 - 1e-9..=1.2 + 1e-9).contains(&r.factor)));
        // Parent rows exist and are bounded too.
        assert!(rows.iter().any(|r| r.zone.is_none()));
    }

    #[test]
    fn sparse_cell_stays_near_parent() {
        let mut obs = synthetic(300, 0.0, 3);
        // One lone observation on a cell nobody else uses, wildly slow.
        obs.push(Obs {
            pair_id: 999,
            stratum: "x".into(),
            origin_zone: ZoneType::Rural,
            slot: Slot::new(DayType::MonThu, 10).unwrap(),
            observed_s: 5000.0,
            parts: vec![(ZoneType::Rural, RoadClass::Minor, 500.0)],
        });
        let rows = fit(&obs, &FitConfig::default());
        let lone = rows
            .iter()
            .find(|r| {
                r.zone == Some(ZoneType::Rural) && r.class == RoadClass::Minor && r.slot.index == 10
            })
            .unwrap();
        assert_eq!(lone.n_obs, Some(1));
        assert!(!lone.high_confidence);
        assert!(lone.factor > 0.1); // not driven to the bound by one route
    }

    #[test]
    fn per_slot_rows_cover_every_class() {
        let obs = tests_support::synthetic(400, 0.0, 3);
        let rows = fit_per_slot(&obs, &FitConfig::default());
        assert_eq!(rows.len() % RoadClass::COUNT, 0);
        assert!(rows.iter().all(|r| r.zone.is_none()));
        let t = waypath_speeds::FactorTable::from_rows("p", &rows).unwrap();
        // Every zone resolves to the same factor for a class and slot.
        let s = rows[0].slot;
        let f = t.lookup(ZoneType::MetroCore, RoadClass::Local, s).factor;
        assert_eq!(t.lookup(ZoneType::Rural, RoadClass::Toll, s).factor, f);
    }
}
