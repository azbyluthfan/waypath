//! Provider comparison: the same pair and slot answered by two or more
//! providers, side by side with Waypath's free-flow route, for a manual
//! sanity check (for example against Google Maps' "leave at" estimate,
//! which is read by hand, never stored as factor input; design A4).

use anyhow::Result;
use std::collections::{BTreeMap, HashMap};
use std::io::Write;
use std::path::Path;

use crate::store::{CallRecord, CallStatus, Pair};

/// One pair and departure, with each provider's answer (minutes, km).
pub struct Row<'a> {
    pub pair: &'a Pair,
    pub record: &'a CallRecord,
    pub answers: BTreeMap<String, (f64, f64)>,
}

/// Rows where every provider in `logs` has an `ok` answer for the same
/// pair, day type and slot, ordered by pair then slot.
pub fn rows<'a>(pairs: &'a [Pair], logs: &'a [Vec<CallRecord>]) -> Vec<Row<'a>> {
    let by_pair: HashMap<u32, &Pair> = pairs.iter().map(|p| (p.pair_id, p)).collect();
    let mut joined: BTreeMap<(u32, u8, u8), Row<'a>> = BTreeMap::new();
    let mut counts: HashMap<(u32, u8, u8), usize> = HashMap::new();
    for log in logs {
        // Last ok answer per key in this log.
        let mut last: HashMap<(u32, u8, u8), &CallRecord> = HashMap::new();
        for c in log.iter().filter(|c| c.status == CallStatus::Ok) {
            last.insert((c.pair_id, c.day_type as u8, c.slot), c);
        }
        for (k, c) in last {
            let (Some(pair), Some(d), Some(m)) = (by_pair.get(&k.0), c.distance_m, c.duration_s)
            else {
                continue;
            };
            let row = joined.entry(k).or_insert_with(|| Row {
                pair,
                record: c,
                answers: BTreeMap::new(),
            });
            row.answers
                .insert(c.provider.clone(), (m / 60.0, d / 1000.0));
            *counts.entry(k).or_default() += 1;
        }
    }
    joined
        .into_iter()
        .filter(|(k, _)| counts.get(k) == Some(&logs.len()))
        .map(|(_, r)| r)
        .collect()
}

/// Google Maps directions link for a manual check (no API call). The comma
/// between latitude and longitude is percent-encoded so the CSV stays valid.
pub fn maps_link(p: &Pair) -> String {
    format!(
        "https://www.google.com/maps/dir/?api=1&origin={:.6}%2C{:.6}&destination={:.6}%2C{:.6}&travelmode=driving",
        p.origin.lat, p.origin.lng, p.destination.lat, p.destination.lng
    )
}

fn hours(slot: u8) -> String {
    if slot == 0 {
        "00-05".into()
    } else {
        format!("{:02}-{:02}", slot + 4, slot + 5)
    }
}

/// Writes the comparison as CSV. `providers` fixes the column order; the
/// ratio column is the second provider over the first.
pub fn write_csv(rows: &[Row], providers: &[String], path: &Path) -> Result<()> {
    let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
    let mut head = vec![
        "pair_id".to_string(),
        "stratum".into(),
        "origin_zone".into(),
        "day_type".into(),
        "hours".into(),
        "departure_local".into(),
        "waypath_free_flow_min".into(),
        "waypath_km".into(),
    ];
    for p in providers {
        head.push(format!("{p}_min"));
        head.push(format!("{p}_km"));
    }
    if providers.len() == 2 {
        head.push(format!("{}_over_{}", providers[1], providers[0]));
    }
    head.push("google_maps".into());
    head.push("google_maps_min (fill in)".into());
    writeln!(f, "{}", head.join(","))?;
    for r in rows {
        let p = r.pair;
        let mut cols = vec![
            p.pair_id.to_string(),
            p.stratum.clone(),
            p.origin_zone.as_str().into(),
            r.record.day_type.as_str().into(),
            hours(r.record.slot),
            r.record.departure.clone(),
            format!("{:.1}", p.free_flow_min),
            format!("{:.1}", p.route_km),
        ];
        for name in providers {
            let (m, km) = r.answers[name];
            cols.push(format!("{m:.1}"));
            cols.push(format!("{km:.1}"));
        }
        if providers.len() == 2 {
            let (a, b) = (r.answers[&providers[0]].0, r.answers[&providers[1]].0);
            cols.push(format!("{:.2}", b / a));
        }
        cols.push(maps_link(p));
        cols.push(String::new());
        writeln!(f, "{}", cols.join(","))?;
    }
    f.flush()?;
    Ok(())
}
