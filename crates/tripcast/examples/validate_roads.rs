//! Validation: route each recorded provider trip on our graph and compare
//! our duration with the provider's, under several traffic setups.
//!
//! validate_roads <graph> <pairs.parquet> <calls.jsonl>... -- <label>=<factors.parquet>[+<road_speeds.bin>]...
//!
//! For each setup: median and p90 of |ours / provider - 1|, and the signed
//! median, per provider; plus the share of our route length that had a
//! per-road value. No API calls.
use rayon::prelude::*;
use std::collections::HashMap;
use std::path::Path;
use tripcast::provider::with_workspace;
use tripcast::store::{read_calls, read_pairs, CallStatus};
use waypath_core::search::{shortest_path, Endpoint, Weighting};
use waypath_core::snap::SnapIndex;
use waypath_core::{Graph, Mode};
use waypath_speeds::{FactorTable, RoadSpeeds, SpeedBounds, SpeedConfig, TrafficMode, TravelTime};

struct Setup {
    label: String,
    factors: FactorTable,
    roads: Option<RoadSpeeds>,
}

fn q(v: &mut [f64], p: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(|a, b| a.total_cmp(b));
    v[((v.len() - 1) as f64 * p).round() as usize]
}

fn main() -> anyhow::Result<()> {
    let a: Vec<String> = std::env::args().collect();
    let sep = a.iter().position(|x| x == "--").expect("-- before setups");
    let g = Graph::open(&a[1])?;
    let pairs: HashMap<u32, _> = read_pairs(Path::new(&a[2]))?
        .into_iter()
        .map(|p| (p.pair_id, p))
        .collect();
    let mut calls = Vec::new();
    for p in &a[3..sep] {
        calls.extend(
            read_calls(Path::new(p))?
                .into_iter()
                .filter(|c| c.status == CallStatus::Ok && c.duration_s.is_some()),
        );
    }
    let setups: Vec<Setup> = a[sep + 1..]
        .iter()
        .map(|s| {
            let (label, rest) = s.split_once('=').expect("label=factors[+roads]");
            let (f, r) = match rest.split_once('+') {
                Some((f, r)) => (f, Some(r)),
                None => (rest, None),
            };
            Ok(Setup {
                label: label.to_string(),
                factors: FactorTable::load_parquet(f)?,
                roads: r.map(|r| RoadSpeeds::load(Path::new(r), &g)).transpose()?,
            })
        })
        .collect::<anyhow::Result<_>>()?;
    let snap = SnapIndex::new(&g);
    let cfg = SpeedConfig::default();
    let bounds = SpeedBounds::from_graph(&g);
    eprintln!("{} calls, {} setups", calls.len(), setups.len());

    println!("setup,provider,trips,median_abs_err,p90_abs_err,median_signed,road_value_share");
    for s in &setups {
        // (provider, ours/provider - 1, share of length with a road value)
        let res: Vec<(String, f64, f64)> = calls
            .par_iter()
            .filter_map(|c| {
                let p = pairs.get(&c.pair_id)?;
                let slot = c.slot();
                let w = TravelTime {
                    mode: Mode::Car,
                    cfg: &cfg,
                    bounds,
                    traffic: TrafficMode::Slot {
                        factors: Some(&s.factors),
                        roads: s.roads.as_ref(),
                        slot,
                    },
                };
                let end = |pt| -> Option<Endpoint> {
                    let sn = snap.snap(&g, pt, Mode::Car, 500.0)?;
                    Some(Endpoint {
                        edges: sn.edges(&g, Mode::Car),
                        offroad_s: 0.0,
                        point: sn.point,
                    })
                };
                let (o, d) = (end(p.origin)?, end(p.destination)?);
                let path = with_workspace(g.num_edges(), |ws| {
                    shortest_path(&g, &w, ws, &o, &d, &Default::default(), None)
                })
                .ok()??;
                let (mut t, mut len, mut with) = (0.0, 0.0, 0.0);
                for (e, a, b) in path.pieces() {
                    let r = g.edge(e);
                    let f = (b - a).max(0.0);
                    t += w.edge_time(e, r) as f64 * f;
                    let l = r.length_m as f64 * f;
                    len += l;
                    if s.roads.as_ref().and_then(|rs| rs.car(e, slot)).is_some() {
                        with += l;
                    }
                }
                Some((
                    c.provider.clone(),
                    t / c.duration_s? - 1.0,
                    if len > 0.0 { with / len } else { 0.0 },
                ))
            })
            .collect();
        let mut provs: Vec<&str> = res.iter().map(|r| r.0.as_str()).collect();
        provs.sort();
        provs.dedup();
        for pv in provs {
            let mine: Vec<_> = res.iter().filter(|r| r.0 == pv).collect();
            let mut abs: Vec<f64> = mine.iter().map(|r| r.1.abs()).collect();
            let mut sig: Vec<f64> = mine.iter().map(|r| r.1).collect();
            let share = mine.iter().map(|r| r.2).sum::<f64>() / mine.len().max(1) as f64;
            println!(
                "{},{pv},{},{:.3},{:.3},{:+.3},{:.2}",
                s.label,
                mine.len(),
                q(&mut abs, 0.5),
                q(&mut abs, 0.9),
                q(&mut sig, 0.5),
                share
            );
        }
    }
    Ok(())
}
