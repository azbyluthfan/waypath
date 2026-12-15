//! Tripcast's files (design A7, as files instead of a database):
//!
//! | File | Content |
//! |---|---|
//! | `pairs.parquet` | GeoParquet: OD pairs, geometry = straight line origin to destination |
//! | `jobs.parquet` | Parquet: (pair, slot, provider) jobs of one campaign with departure times |
//! | `calls.jsonl` | Append-only log of every provider call: result and route decomposition |
//!
//! The call log is the source of truth for what was queried (idempotency
//! and the monthly budget), written one line per call and flushed, so an
//! interrupted run loses nothing that was paid for.

use anyhow::{Context, Result};
use arrow::array::{
    Array, ArrayRef, BinaryArray, Float64Array, StringArray, UInt32Array, UInt64Array, UInt8Array,
};
use arrow::datatypes::{DataType, Field, Schema};
use arrow::record_batch::RecordBatch;
use geo_types::{Coord, LineString};
use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use parquet::arrow::ArrowWriter;
use parquet::basic::{Compression, ZstdLevel};
use parquet::file::metadata::KeyValue;
use parquet::file::properties::WriterProperties;
use serde::{Deserialize, Serialize};
use std::fs::{File, OpenOptions};
use std::io::{BufRead, BufReader, Write};
use std::path::Path;
use std::sync::Arc;
use waypath_builder::geoparquet::{geo_metadata, GEO_KEY};
use waypath_core::{DayType, LatLng, RoadClass, Slot, ZoneType};

#[derive(Clone, Debug, PartialEq)]
pub struct Pair {
    pub pair_id: u32,
    pub stratum: String,
    pub origin: LatLng,
    pub destination: LatLng,
    pub origin_zone: ZoneType,
    pub dest_zone: ZoneType,
    /// Our free-flow car route.
    pub route_km: f64,
    pub free_flow_min: f64,
    pub sample_seed: u64,
    pub graph_version: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Job {
    /// `campaign:provider:pair:slot ordinal`, unique and stable.
    pub job_id: String,
    pub campaign: String,
    pub provider: String,
    pub pair_id: u32,
    pub slot: Slot,
    /// Planned local departure (RFC 3339, +07:00).
    pub departure: String,
    /// Lower runs first (peaks first).
    pub priority: u32,
}

/// Length and free-flow time of a route on one (zone type, road class).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CellPart {
    pub zone: ZoneType,
    pub class: RoadClass,
    pub length_m: f64,
    pub free_flow_s: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CallStatus {
    Ok,
    /// The provider found no route: final, not retried.
    NoRoute,
    /// Gave up after retries, or a permanent error; may be retried by a later run.
    Failed,
}

/// One line of `calls.jsonl`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CallRecord {
    pub campaign: String,
    pub job_id: String,
    pub provider: String,
    pub pair_id: u32,
    pub day_type: DayType,
    pub slot: u8,
    /// Departure actually sent (RFC 3339, local).
    pub departure: String,
    /// When the call returned (RFC 3339, UTC).
    pub queried_at: String,
    /// HTTP requests this job made (each may be billed).
    pub requests: u32,
    pub status: CallStatus,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub duration_s: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub distance_m: Option<f64>,
    /// Graph the route was decomposed on.
    #[serde(default)]
    pub graph_version: String,
    /// Length of the provider's route line, and the part matched onto our roads.
    #[serde(default)]
    pub line_m: f64,
    #[serde(default)]
    pub matched_m: f64,
    #[serde(default)]
    pub cells: Vec<CellPart>,
    /// Route geometry (polyline6), only with `run.keep_geometry`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub polyline6: Option<String>,
}

impl CallRecord {
    pub fn slot(&self) -> Slot {
        Slot {
            day_type: self.day_type,
            index: self.slot,
        }
    }
    pub fn coverage(&self) -> f64 {
        if self.line_m > 0.0 {
            self.matched_m / self.line_m
        } else {
            0.0
        }
    }
}

fn props(kind: &str, geo: Option<String>) -> WriterProperties {
    let mut kv = vec![KeyValue::new("tripcast.kind".into(), kind.to_string())];
    if let Some(g) = geo {
        kv.push(KeyValue::new(GEO_KEY.into(), g));
    }
    WriterProperties::builder()
        .set_compression(Compression::ZSTD(ZstdLevel::default()))
        .set_key_value_metadata(Some(kv))
        .build()
}

fn write_batch(path: &Path, batch: RecordBatch, props: WriterProperties) -> Result<()> {
    let tmp = path.with_extension("tmp");
    let mut w = ArrowWriter::try_new(File::create(&tmp)?, batch.schema(), Some(props))?;
    w.write(&batch)?;
    w.close()?;
    std::fs::rename(&tmp, path)?;
    Ok(())
}

fn batches(path: &Path) -> Result<Vec<RecordBatch>> {
    let f = File::open(path).with_context(|| path.display().to_string())?;
    Ok(ParquetRecordBatchReaderBuilder::try_new(f)?
        .build()?
        .collect::<std::result::Result<Vec<_>, _>>()?)
}

fn col<'a, T: 'static>(b: &'a RecordBatch, name: &str, path: &Path) -> Result<&'a T> {
    b.column_by_name(name)
        .and_then(|c| c.as_any().downcast_ref::<T>())
        .with_context(|| format!("{}: column {name}", path.display()))
}

pub fn write_pairs(pairs: &[Pair], path: &Path) -> Result<()> {
    let schema = Arc::new(Schema::new(vec![
        Field::new("pair_id", DataType::UInt32, false),
        Field::new("stratum", DataType::Utf8, false),
        Field::new("origin_lat", DataType::Float64, false),
        Field::new("origin_lng", DataType::Float64, false),
        Field::new("dest_lat", DataType::Float64, false),
        Field::new("dest_lng", DataType::Float64, false),
        Field::new("origin_zone", DataType::Utf8, false),
        Field::new("dest_zone", DataType::Utf8, false),
        Field::new("route_km", DataType::Float64, false),
        Field::new("free_flow_min", DataType::Float64, false),
        Field::new("sample_seed", DataType::UInt64, false),
        Field::new("graph_version", DataType::Utf8, false),
        Field::new("geometry", DataType::Binary, false),
    ]));
    let f = |g: &dyn Fn(&Pair) -> f64| -> ArrayRef {
        Arc::new(Float64Array::from_iter_values(pairs.iter().map(g)))
    };
    let s = |g: &dyn Fn(&Pair) -> String| -> ArrayRef {
        Arc::new(StringArray::from_iter_values(pairs.iter().map(g)))
    };
    let geoms: Vec<Vec<u8>> = pairs
        .iter()
        .map(|p| {
            waypath_geometry::wkb::write_linestring(&LineString::new(vec![
                Coord {
                    x: p.origin.lng,
                    y: p.origin.lat,
                },
                Coord {
                    x: p.destination.lng,
                    y: p.destination.lat,
                },
            ]))
        })
        .collect();
    let batch = RecordBatch::try_new(
        schema,
        vec![
            Arc::new(UInt32Array::from_iter_values(
                pairs.iter().map(|p| p.pair_id),
            )),
            s(&|p| p.stratum.clone()),
            f(&|p| p.origin.lat),
            f(&|p| p.origin.lng),
            f(&|p| p.destination.lat),
            f(&|p| p.destination.lng),
            s(&|p| p.origin_zone.to_string()),
            s(&|p| p.dest_zone.to_string()),
            f(&|p| p.route_km),
            f(&|p| p.free_flow_min),
            Arc::new(UInt64Array::from_iter_values(
                pairs.iter().map(|p| p.sample_seed),
            )),
            s(&|p| p.graph_version.clone()),
            Arc::new(BinaryArray::from_iter_values(geoms.iter())),
        ],
    )?;
    let (mut lo, mut hi) = ([180.0f64, 90.0], [-180.0f64, -90.0]);
    for p in pairs.iter().flat_map(|p| [p.origin, p.destination]) {
        lo = [lo[0].min(p.lng), lo[1].min(p.lat)];
        hi = [hi[0].max(p.lng), hi[1].max(p.lat)];
    }
    let geo = geo_metadata(
        "geometry",
        &["LineString"],
        (!pairs.is_empty()).then_some([lo[0], lo[1], hi[0], hi[1]]),
    );
    write_batch(path, batch, props("od_pairs/1", Some(geo)))
}

pub fn read_pairs(path: &Path) -> Result<Vec<Pair>> {
    let mut out = Vec::new();
    for b in batches(path)? {
        let id = col::<UInt32Array>(&b, "pair_id", path)?;
        let st = col::<StringArray>(&b, "stratum", path)?;
        let f = |n| col::<Float64Array>(&b, n, path);
        let (ola, oln, dla, dln, km, ff) = (
            f("origin_lat")?,
            f("origin_lng")?,
            f("dest_lat")?,
            f("dest_lng")?,
            f("route_km")?,
            f("free_flow_min")?,
        );
        let oz = col::<StringArray>(&b, "origin_zone", path)?;
        let dz = col::<StringArray>(&b, "dest_zone", path)?;
        let seed = col::<UInt64Array>(&b, "sample_seed", path)?;
        let gv = col::<StringArray>(&b, "graph_version", path)?;
        for i in 0..b.num_rows() {
            out.push(Pair {
                pair_id: id.value(i),
                stratum: st.value(i).to_string(),
                origin: LatLng::new(ola.value(i), oln.value(i)),
                destination: LatLng::new(dla.value(i), dln.value(i)),
                origin_zone: oz.value(i).parse().map_err(anyhow::Error::msg)?,
                dest_zone: dz.value(i).parse().map_err(anyhow::Error::msg)?,
                route_km: km.value(i),
                free_flow_min: ff.value(i),
                sample_seed: seed.value(i),
                graph_version: gv.value(i).to_string(),
            });
        }
    }
    Ok(out)
}

pub fn write_jobs(jobs: &[Job], path: &Path) -> Result<()> {
    let schema = Arc::new(Schema::new(vec![
        Field::new("job_id", DataType::Utf8, false),
        Field::new("campaign", DataType::Utf8, false),
        Field::new("provider", DataType::Utf8, false),
        Field::new("pair_id", DataType::UInt32, false),
        Field::new("day_type", DataType::Utf8, false),
        Field::new("slot", DataType::UInt8, false),
        Field::new("departure", DataType::Utf8, false),
        Field::new("priority", DataType::UInt32, false),
    ]));
    let s = |g: &dyn Fn(&Job) -> String| -> ArrayRef {
        Arc::new(StringArray::from_iter_values(jobs.iter().map(g)))
    };
    let batch = RecordBatch::try_new(
        schema,
        vec![
            s(&|j| j.job_id.clone()),
            s(&|j| j.campaign.clone()),
            s(&|j| j.provider.clone()),
            Arc::new(UInt32Array::from_iter_values(
                jobs.iter().map(|j| j.pair_id),
            )),
            s(&|j| j.slot.day_type.to_string()),
            Arc::new(UInt8Array::from_iter_values(
                jobs.iter().map(|j| j.slot.index),
            )),
            s(&|j| j.departure.clone()),
            Arc::new(UInt32Array::from_iter_values(
                jobs.iter().map(|j| j.priority),
            )),
        ],
    )?;
    write_batch(path, batch, props("query_jobs/1", None))
}

pub fn read_jobs(path: &Path) -> Result<Vec<Job>> {
    let mut out = Vec::new();
    for b in batches(path)? {
        let s = |n| col::<StringArray>(&b, n, path);
        let (id, camp, prov, day, dep) = (
            s("job_id")?,
            s("campaign")?,
            s("provider")?,
            s("day_type")?,
            s("departure")?,
        );
        let pair = col::<UInt32Array>(&b, "pair_id", path)?;
        let slot = col::<UInt8Array>(&b, "slot", path)?;
        let pri = col::<UInt32Array>(&b, "priority", path)?;
        for i in 0..b.num_rows() {
            let day_type: DayType = day.value(i).parse().map_err(anyhow::Error::msg)?;
            out.push(Job {
                job_id: id.value(i).to_string(),
                campaign: camp.value(i).to_string(),
                provider: prov.value(i).to_string(),
                pair_id: pair.value(i),
                slot: Slot::new(day_type, slot.value(i)).context("slot out of range")?,
                departure: dep.value(i).to_string(),
                priority: pri.value(i),
            });
        }
    }
    Ok(out)
}

/// Appends one record and flushes it to disk.
pub fn append_call(path: &Path, rec: &CallRecord) -> Result<()> {
    let mut f = OpenOptions::new().create(true).append(true).open(path)?;
    let mut line = serde_json::to_string(rec)?;
    line.push('\n');
    f.write_all(line.as_bytes())?;
    f.sync_data()?;
    Ok(())
}

/// Every record in the log; a missing file is an empty log. A torn last line
/// (crash while writing) is skipped with a warning.
pub fn read_calls(path: &Path) -> Result<Vec<CallRecord>> {
    let f = match File::open(path) {
        Ok(f) => f,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(e) => return Err(e).with_context(|| path.display().to_string()),
    };
    let lines: Vec<String> = BufReader::new(f).lines().collect::<std::io::Result<_>>()?;
    let n = lines.len();
    let mut out = Vec::with_capacity(n);
    for (i, l) in lines.iter().enumerate() {
        if l.trim().is_empty() {
            continue;
        }
        match serde_json::from_str(l) {
            Ok(r) => out.push(r),
            Err(e) if i + 1 == n => {
                tracing::warn!(error = %e, "skipping torn last line of the call log")
            }
            Err(e) => return Err(e).with_context(|| format!("{} line {}", path.display(), i + 1)),
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrips() {
        let d = tempfile::tempdir().unwrap();
        let pairs = vec![Pair {
            pair_id: 3,
            stratum: "short".into(),
            origin: LatLng::new(-6.2, 106.8),
            destination: LatLng::new(-6.21, 106.82),
            origin_zone: ZoneType::MetroCore,
            dest_zone: ZoneType::MetroPeriphery,
            route_km: 3.2,
            free_flow_min: 7.5,
            sample_seed: 9,
            graph_version: "g".into(),
        }];
        let p = d.path().join("pairs.parquet");
        write_pairs(&pairs, &p).unwrap();
        assert_eq!(read_pairs(&p).unwrap(), pairs);

        let jobs = vec![Job {
            job_id: "c:here:3:5".into(),
            campaign: "c".into(),
            provider: "here".into(),
            pair_id: 3,
            slot: Slot::new(DayType::MonThu, 5).unwrap(),
            departure: "2026-12-14T09:30:00+07:00".into(),
            priority: 0,
        }];
        let p = d.path().join("jobs.parquet");
        write_jobs(&jobs, &p).unwrap();
        assert_eq!(read_jobs(&p).unwrap(), jobs);

        let p = d.path().join("calls.jsonl");
        assert!(read_calls(&p).unwrap().is_empty());
        let rec = CallRecord {
            campaign: "c".into(),
            job_id: "c:here:3:5".into(),
            provider: "here".into(),
            pair_id: 3,
            day_type: DayType::MonThu,
            slot: 5,
            departure: "2026-12-14T09:30:00+07:00".into(),
            queried_at: "2026-12-12T00:00:00Z".into(),
            requests: 1,
            status: CallStatus::Ok,
            error: None,
            duration_s: Some(600.0),
            distance_m: Some(3200.0),
            graph_version: "g".into(),
            line_m: 3190.0,
            matched_m: 3100.0,
            cells: vec![CellPart {
                zone: ZoneType::MetroCore,
                class: RoadClass::Arterial,
                length_m: 3100.0,
                free_flow_s: 400.0,
            }],
            polyline6: None,
        };
        append_call(&p, &rec).unwrap();
        append_call(&p, &rec).unwrap();
        // A torn last line is skipped.
        std::fs::OpenOptions::new()
            .append(true)
            .open(&p)
            .unwrap()
            .write_all(b"{\"campaign\":")
            .unwrap();
        let back = read_calls(&p).unwrap();
        assert_eq!(back, vec![rec.clone(), rec]);
    }
}
