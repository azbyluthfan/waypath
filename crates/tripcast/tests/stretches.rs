//! Per-road speeds from route stretches, end to end on the synthetic grid
//! with the simulated provider: plan, run (and resume), export, build
//! per-road speeds. The provider's truth is known per (zone, class, slot),
//! so every covered road's value can be checked against it.

mod common;

use chrono::NaiveDate;
use std::sync::Arc;
use tripcast::decompose::Context;
use tripcast::provider::{synthetic_truth, Provider, Simulated};
use tripcast::stretches::{self, PlanOptions, RunOptions};
use waypath_builder::osm_keys::OsmKey;
use waypath_core::snap::SnapIndex;
use waypath_core::{DayType, Graph, Slot, ZoneType};
use waypath_speeds::road_speeds::decode;
use waypath_speeds::{FactorTable, SpeedBounds, SpeedConfig};
use waypath_traffic::aggregate::{aggregate, AggregateConfig};
use waypath_traffic::links::OsmIndex;

/// One OSM way per graph geometry.
fn osm(g: &Graph) -> OsmIndex {
    let keys = (0..g.num_geoms() as u32)
        .map(|gid| {
            let [a, b] = g.geom_edges(gid);
            let e = if a == waypath_core::graph::NONE { b } else { a };
            OsmKey {
                way_id: 1000 + gid as i64,
                from_node: 0,
                to_node: 0,
                way_from: 0.0,
                way_to: 1.0,
                way_length_m: g.edge(e).length_m,
            }
        })
        .collect();
    OsmIndex::new(keys)
}

#[tokio::test(flavor = "multi_thread")]
async fn stretches_recover_the_simulated_truth_per_road() {
    let g = common::grid();
    let ctx = Arc::new(Context::new(g.clone(), SpeedConfig::default()));
    let osm = Arc::new(osm(&g));

    // Plan: deterministic, distinct, in the length band.
    let po = PlanOptions {
        zones: vec![ZoneType::MetroCore, ZoneType::Rural],
        routes: 25,
        candidates: 300,
        min_km: 2.0,
        max_km: 8.0,
        seed: 7,
        ..Default::default()
    };
    let (pairs, rep) = stretches::plan_routes(&ctx, &po);
    // A second plan that counts these routes as covered: new ids, and its
    // new roads add to theirs instead of repeating them.
    let (more, rep2) = stretches::plan_routes(
        &ctx,
        &PlanOptions {
            routes: 10,
            seed: 8,
            covered: pairs.clone(),
            first_pair_id: 100,
            ..po.clone()
        },
    );
    assert_eq!(rep2.earlier_routes, pairs.len());
    // Earlier routes are re-routed from their snapped end points, so their
    // roads match the first plan's closely, not exactly.
    assert!(
        (rep2.earlier_km / rep.covered_km - 1.0).abs() < 0.1,
        "{} vs {}",
        rep2.earlier_km,
        rep.covered_km
    );
    assert!(more.iter().all(|p| p.pair_id >= 100));
    let (alone, rep3) = stretches::plan_routes(
        &ctx,
        &PlanOptions {
            routes: 10,
            seed: 8,
            ..po.clone()
        },
    );
    assert_eq!(alone.len(), 10);
    // Without the earlier routes, the same budget re-covers some of their
    // roads; with them, everything counted is new.
    assert!(
        rep2.covered_km > 0.0 && rep2.covered_km <= rep3.covered_km + 1e-6,
        "{rep2:?} {rep3:?}"
    );
    let (again, _) = stretches::plan_routes(&ctx, &po);
    assert_eq!(pairs, again);
    assert_eq!(pairs.len(), 25, "{rep:?}");
    assert!(pairs.iter().all(|p| (2.0..=8.0).contains(&p.route_km)));
    // Greedy coverage beats the same number of routes taken at random by a
    // clear margin on this grid; at least it covers far more than one route.
    assert!(rep.covered_km > 10.0 * pairs[0].route_km, "{rep:?}");

    let truth = FactorTable::from_rows("synthetic", &synthetic_truth()).unwrap();
    let prov = Provider::Simulated(Arc::new(Simulated {
        graph: g.clone(),
        snap: SnapIndex::new(&g),
        truth: FactorTable::from_rows("synthetic", &synthetic_truth()).unwrap(),
        speeds: SpeedConfig::default(),
        bounds: SpeedBounds::from_graph(&g),
        noise: 0.0,
        jitter_m: 3.0,
        seed: 1,
    }));
    let dir = tempfile::tempdir().unwrap();
    let (calls, rows) = (
        dir.path().join("calls.jsonl"),
        dir.path().join("rows.jsonl"),
    );
    let ro = RunOptions {
        monday: NaiveDate::from_ymd_opt(2027, 1, 11).unwrap(),
        slots: stretches::default_slots(),
        max_calls: 10_000,
        monthly_limit: 0,
        per_second: 10_000.0,
        skip_m: 200.0,
    };

    // A run cut short by max_calls stops between whole calls...
    let short = RunOptions {
        max_calls: 13,
        ..ro.clone()
    };
    let s = stretches::run(
        &pairs,
        &prov,
        ctx.clone(),
        osm.clone(),
        None,
        &calls,
        &rows,
        &short,
    )
    .await
    .unwrap();
    assert_eq!(s.requests, 13);
    assert!(s.stopped.is_some());
    // ...and the rerun does only the rest.
    let s = stretches::run(
        &pairs,
        &prov,
        ctx.clone(),
        osm.clone(),
        None,
        &calls,
        &rows,
        &ro,
    )
    .await
    .unwrap();
    assert_eq!(s.already_done, 13);
    assert_eq!(s.ok, 25 * 10 - 13, "{s:?}");
    assert!(s.used_km > 0.9 * s.line_km, "{s:?}");
    let s = stretches::run(
        &pairs,
        &prov,
        ctx.clone(),
        osm.clone(),
        None,
        &calls,
        &rows,
        &ro,
    )
    .await
    .unwrap();
    assert_eq!((s.requests, s.already_done), (0, 250));

    // Export and build per-road speeds, as build-speeds --fill-slots does.
    let rs = stretches::read_rows(&rows).unwrap();
    let (obs, links, er) = stretches::export(&g, &osm, &rs, "test");
    assert_eq!(er.unresolved, 0, "{er:?}");
    assert!(obs.iter().all(|o| o.geometry.len() >= 2));
    let cfg = AggregateConfig {
        fill_slots: true,
        ..Default::default()
    };
    let out = aggregate(&g, &osm, &obs, &links, &cfg);
    assert!(out.report.edges_with_car > 100, "{:?}", out.report);
    assert!(out.report.values_filled > 0);

    // Every covered road at a sampled slot carries the truth factor.
    let sampled = [
        Slot::new(DayType::MonThu, 3).unwrap(),
        Slot::new(DayType::MonThu, 13).unwrap(),
        Slot::new(DayType::Sat, 7).unwrap(),
    ];
    let mut errs = Vec::new();
    for (e, f) in &out.rows {
        let r = g.edge(*e);
        for s in sampled {
            let v = f.car[s.ordinal()];
            if v == 0 {
                continue;
            }
            let want = truth.lookup(r.zone(), r.road_class(), s).factor as f64;
            let err = (decode(v) / want - 1.0).abs();
            errs.push(err);
        }
    }
    errs.sort_by(|a, b| a.total_cmp(b));
    let p50 = errs[errs.len() / 2];
    let p90 = errs[errs.len() * 9 / 10];
    // Encoding is log-scaled in u8 (about 1.5% steps); jitter and junction
    // ends add a little.
    eprintln!(
        "p50 {p50:.4} p90 {p90:.4} max {:.4} n {}",
        errs[errs.len() - 1],
        errs.len()
    );
    assert!(
        p50 < 0.03 && p90 < 0.08,
        "p50 {p50} p90 {p90} n {}",
        errs.len()
    );
}
