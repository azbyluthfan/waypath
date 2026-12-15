//! Whole pipeline on the synthetic grid with the simulated provider: sample,
//! plan, run, fit, validate, publish. The provider's truth is known, so the
//! fitted factors can be checked against it.

mod common;

use std::collections::BTreeMap;
use std::sync::Arc;
use tripcast::config::{Config, Stratum};
use tripcast::decompose::Context;
use tripcast::provider::{synthetic_truth, Provider, Simulated};
use tripcast::run::{run, RunOptions};
use tripcast::{fit, plan, publish, sample, store, validate};
use waypath_core::snap::SnapIndex;
use waypath_core::{RoadClass, ZoneType};
use waypath_speeds::{FactorTable, SpeedBounds, SpeedConfig};

fn config() -> Config {
    let mut c = Config::default();
    c.sample.strata = vec![
        Stratum {
            name: "short".into(),
            min_km: 1.0,
            max_km: 3.0,
        },
        Stratum {
            name: "medium".into(),
            min_km: 3.0,
            max_km: 8.0,
        },
        Stratum {
            name: "long".into(),
            min_km: 8.0,
            max_km: 14.0,
        },
    ];
    let row = |a, b, d| -> BTreeMap<String, u32> {
        [("short", a), ("medium", b), ("long", d)]
            .into_iter()
            .map(|(k, v)| (k.into(), v))
            .collect()
    };
    c.sample.counts = [
        ("metro_core".to_string(), row(20, 20, 10)),
        ("rural".to_string(), row(20, 20, 10)),
    ]
    .into_iter()
    .collect();
    c.plan.slots = vec!["all".into()];
    c.run.concurrency = 8;
    c.run.max_per_second = 100_000.0;
    c.providers.simulated.noise = 0.03;
    c.validate().unwrap();
    c
}

#[tokio::test(flavor = "multi_thread")]
async fn pipeline_recovers_the_simulated_truth() {
    let g = common::grid();
    let cfg = config();
    let dir = tempfile::tempdir().unwrap();
    let snap = SnapIndex::new(&g);

    // Sample: deterministic, all strata found, lengths in band.
    let (pairs, rep) = sample::sample(&g, &snap, &SpeedConfig::default(), &cfg.sample);
    let (again, _) = sample::sample(&g, &snap, &SpeedConfig::default(), &cfg.sample);
    assert_eq!(pairs, again);
    assert_eq!(pairs.len(), 100, "{:?}", rep.found);
    for p in &pairs {
        let s = cfg
            .sample
            .strata
            .iter()
            .find(|s| s.name == p.stratum)
            .unwrap();
        assert!((s.min_km..=s.max_km).contains(&p.route_km));
    }
    let pairs_path = dir.path().join("pairs.parquet");
    store::write_pairs(&pairs, &pairs_path).unwrap();
    let pairs = store::read_pairs(&pairs_path).unwrap();

    // Plan and run with the simulated provider.
    let start = chrono::NaiveDate::from_ymd_opt(2027, 3, 1).unwrap();
    let jobs = plan::plan(&pairs, &cfg.plan, "sim1", "simulated", start).unwrap();
    assert_eq!(jobs.len(), 100 * 80);
    let truth = FactorTable::from_rows("synthetic", &synthetic_truth()).unwrap();
    let sc = &cfg.providers.simulated;
    let provider = Provider::Simulated(Arc::new(Simulated {
        graph: g.clone(),
        snap: SnapIndex::new(&g),
        truth: FactorTable::from_rows("synthetic", &synthetic_truth()).unwrap(),
        speeds: SpeedConfig::default(),
        bounds: SpeedBounds::from_graph(&g),
        noise: sc.noise,
        jitter_m: sc.jitter_m,
        seed: sc.seed,
    }));
    let ctx = Arc::new(Context::new(g.clone(), SpeedConfig::default()));
    let calls = dir.path().join("calls.jsonl");
    let s = run(
        &jobs,
        &pairs,
        provider,
        ctx,
        &cfg,
        &calls,
        RunOptions {
            max_calls: None,
            dry_run: false,
        },
    )
    .await
    .unwrap();
    assert_eq!(s.ok, jobs.len(), "{s:?}");

    // Decomposition: routes match our roads almost entirely.
    let log = store::read_calls(&calls).unwrap();
    let low = log.iter().filter(|c| c.coverage() < 0.9).count();
    assert!(
        low * 50 < log.len(),
        "{low} of {} below 90% coverage",
        log.len()
    );

    // Fit and compare with the truth on well-observed cells.
    let (obs, orep) = fit::observations(&log, &pairs, Some("sim1"), cfg.decompose.min_coverage);
    assert_eq!(orep.graph_versions, vec!["grid".to_string()]);
    let rows = fit::fit(&obs, &cfg.fit);
    let mut errs = Vec::new();
    let mut seen = BTreeMap::new();
    for r in rows.iter().filter(|r| r.high_confidence) {
        let Some(z) = r.zone else { continue };
        let t = truth.lookup(z, r.class, r.slot).factor as f64;
        errs.push((r.factor - t).abs() / t);
        *seen.entry((z, r.class)).or_insert(0) += 1;
    }
    errs.sort_by(f64::total_cmp);
    let p90 = errs[errs.len() * 9 / 10];
    assert!(
        p90 < 0.05,
        "p90 relative error {p90} over {} cells",
        errs.len()
    );
    for z in [ZoneType::MetroCore, ZoneType::Rural] {
        for c in [RoadClass::Arterial, RoadClass::Collector, RoadClass::Local] {
            assert!(
                seen.get(&(z, c)).copied().unwrap_or(0) >= 60,
                "{z}/{c}: {seen:?}"
            );
        }
    }

    // Validation: the table beats free-flow and a single per-slot multiplier.
    let v = validate::validate(&obs, &cfg.fit).unwrap();
    let o = &v.overall;
    assert!(
        o.factor_table.median_pct < o.slot_multiplier.median_pct,
        "{}",
        v.table()
    );
    assert!(
        o.slot_multiplier.median_pct < o.free_flow.median_pct,
        "{}",
        v.table()
    );
    assert!(o.factor_table.median_pct < 3.0, "{}", v.table());

    // Publish: the server can load it.
    let out = dir.path().join("factors_sim1.parquet");
    let man = dir.path().join("factors_sim1.manifest.json");
    publish::publish(
        &rows,
        "table",
        1.0,
        "sim1",
        &out,
        &man,
        &cfg,
        &orep,
        Some(&v),
    )
    .unwrap();
    let t = FactorTable::load_parquet(&out).unwrap();
    assert_eq!(t.version(), "sim1");
    let m: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&man).unwrap()).unwrap();
    assert_eq!(
        m["observations"]["used"].as_u64().unwrap() as usize,
        obs.len()
    );
    assert!(m["validation"]["overall"]["factor_table"]["median_pct"].is_number());
}
