//! Observations: purchased traffic data in one provider-neutral GeoParquet
//! format. This is the durable copy; links and road speeds are derived from it
//! and can always be rebuilt.
//!
//! One row = one provider segment, one travel direction, one weekly time
//! window, one vehicle class. See docs/design/traffic-import.md for the
//! column list.

use anyhow::{bail, ensure, Context, Result};
use arrow::array::{
    Array, ArrayRef, BinaryArray, Float64Array, RecordBatch, StringArray, UInt16Array, UInt32Array,
    UInt8Array,
};
use arrow::datatypes::{DataType, Field, Schema};
use geo_types::{Coord, LineString};
use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use parquet::arrow::ArrowWriter;
use parquet::basic::{Compression, ZstdLevel};
use parquet::file::metadata::KeyValue;
use parquet::file::properties::WriterProperties;
use std::fs::File;
use std::path::Path;
use std::sync::Arc;
use waypath_builder::geoparquet::{geo_metadata, primary_wkb_column, GEO_KEY};
use waypath_core::geo::haversine_m;
use waypath_core::{LatLng, RoadClass};

/// Travel direction relative to the order of the geometry's points.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Dir {
    Forward,
    Backward,
    Both,
}

impl Dir {
    pub fn as_str(self) -> &'static str {
        match self {
            Dir::Forward => "forward",
            Dir::Backward => "backward",
            Dir::Both => "both",
        }
    }
    pub fn parse(s: &str) -> Result<Self> {
        Ok(match s.trim().to_ascii_lowercase().as_str() {
            "forward" | "f" | "fwd" | "+" | "tf" | "positive" => Dir::Forward,
            "backward" | "b" | "bwd" | "-" | "ft" | "negative" | "reverse" => Dir::Backward,
            "both" | "" | "bidirectional" => Dir::Both,
            x => bail!("unknown direction {x:?} (forward, backward, both)"),
        })
    }
    /// The single directions this covers.
    pub fn split(self) -> &'static [Dir] {
        match self {
            Dir::Forward => &[Dir::Forward],
            Dir::Backward => &[Dir::Backward],
            Dir::Both => &[Dir::Forward, Dir::Backward],
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Vehicle {
    /// Mixed traffic, or the provider does not say: used as car.
    All,
    Car,
    Motorbike,
}

impl Vehicle {
    pub fn as_str(self) -> &'static str {
        match self {
            Vehicle::All => "all",
            Vehicle::Car => "car",
            Vehicle::Motorbike => "motorbike",
        }
    }
    pub fn parse(s: &str) -> Result<Self> {
        Ok(match s.trim().to_ascii_lowercase().as_str() {
            "" | "all" | "mixed" | "any" => Vehicle::All,
            "car" | "passenger_car" | "auto" => Vehicle::Car,
            "motorbike" | "motorcycle" | "motor" | "two_wheeler" => Vehicle::Motorbike,
            x => bail!("unknown vehicle class {x:?} (all, car, motorbike)"),
        })
    }
}

/// Days of the week as a bit mask, Monday = bit 0 .. Sunday = bit 6.
pub type Days = u8;
pub const ALL_DAYS: Days = 0x7f;
const DAY_NAMES: [&str; 7] = ["mon", "tue", "wed", "thu", "fri", "sat", "sun"];

/// Parses `mon-thu`, `sat,sun`, `weekdays`, `weekend`, `daily`, or a 7-bit
/// number.
pub fn parse_days(s: &str) -> Result<Days> {
    let s = s.trim().to_ascii_lowercase();
    if let Ok(n) = s.parse::<u8>() {
        ensure!(n != 0 && n <= ALL_DAYS, "day mask {n} out of range 1..=127");
        return Ok(n);
    }
    let day = |d: &str| -> Result<usize> {
        let d = d.trim();
        DAY_NAMES
            .iter()
            .position(|n| d.starts_with(n))
            .with_context(|| format!("unknown day {d:?}"))
    };
    let mut m: Days = 0;
    for part in s.split(',') {
        let part = part.trim();
        m |= match part {
            "" => continue,
            "daily" | "all" | "everyday" => ALL_DAYS,
            "weekdays" | "weekday" => 0b001_1111,
            "weekend" | "weekends" => 0b110_0000,
            _ => match part.split_once('-') {
                Some((a, b)) => {
                    let (a, b) = (day(a)?, day(b)?);
                    let mut x = 0;
                    let mut i = a;
                    loop {
                        x |= 1 << i;
                        if i == b {
                            break;
                        }
                        i = (i + 1) % 7;
                    }
                    x
                }
                None => 1 << day(part)?,
            },
        };
    }
    ensure!(m != 0, "no days in {s:?}");
    Ok(m)
}

pub fn days_to_string(m: Days) -> String {
    DAY_NAMES
        .iter()
        .enumerate()
        .filter(|(i, _)| m & (1 << i) != 0)
        .map(|(_, n)| *n)
        .collect::<Vec<_>>()
        .join(",")
}

/// Parses `HH:MM` (or minutes as a number) into minutes since midnight.
/// `24:00` is allowed as an end time.
pub fn parse_hhmm(s: &str) -> Result<u16> {
    let s = s.trim();
    if let Ok(n) = s.parse::<u16>() {
        ensure!(n <= 1440, "minute {n} out of range");
        return Ok(n);
    }
    let (h, m) = s
        .split_once(':')
        .with_context(|| format!("time {s:?} is not HH:MM"))?;
    let (h, m): (u16, u16) = (h.parse()?, m.get(..2).unwrap_or(m).parse()?);
    ensure!(
        h <= 24 && m < 60 && h * 60 + m <= 1440,
        "time {s:?} out of range"
    );
    Ok(h * 60 + m)
}

#[derive(Clone, Debug, PartialEq)]
pub struct Observation {
    pub source: String,
    pub release: String,
    pub licence: String,
    pub segment_id: String,
    pub direction: Dir,
    pub geometry: Vec<LatLng>,
    /// OSM way ids the provider says this segment lies on (optional hint).
    pub osm_way_ids: Vec<i64>,
    /// Waypath road class the provider's class maps to (optional hint).
    pub road_class: Option<RoadClass>,
    pub days: Days,
    /// Local (WIB) window `[start_min, end_min)`, minutes since midnight.
    pub start_min: u16,
    pub end_min: u16,
    /// Period the data covers, `YYYY-MM-DD` (informational).
    pub date_from: Option<String>,
    pub date_to: Option<String>,
    pub vehicle: Vehicle,
    /// Either a travel time over the segment or a speed; if both, the time wins.
    pub travel_time_s: Option<f64>,
    pub speed_kmh: Option<f64>,
    /// Provider's free-flow speed (kept for QA; factors use Waypath's own).
    pub free_flow_kmh: Option<f64>,
    /// Number of measurements behind the value; missing counts as 1.
    pub samples: Option<u32>,
    /// Provider's segment length; missing -> length of the geometry.
    pub length_m: Option<f64>,
}

impl Observation {
    pub fn geometry_length_m(&self) -> f64 {
        self.geometry
            .windows(2)
            .map(|w| haversine_m(w[0], w[1]))
            .sum()
    }

    pub fn length(&self) -> f64 {
        self.length_m
            .filter(|l| *l > 0.0)
            .unwrap_or_else(|| self.geometry_length_m())
    }

    /// Observed seconds over the whole segment.
    pub fn observed_time_s(&self) -> Option<f64> {
        match (self.travel_time_s, self.speed_kmh) {
            (Some(t), _) if t > 0.0 => Some(t),
            (_, Some(v)) if v > 0.0 => Some(self.length() / (v / 3.6)),
            _ => None,
        }
    }

    pub fn validate(&self) -> Result<()> {
        ensure!(!self.segment_id.is_empty(), "empty segment_id");
        ensure!(self.geometry.len() >= 2, "geometry needs at least 2 points");
        ensure!(
            self.geometry.iter().all(|p| p.is_valid()),
            "geometry has invalid coordinates (expected lon/lat in degrees)"
        );
        ensure!(self.days != 0 && self.days <= ALL_DAYS, "no days");
        ensure!(
            self.start_min < self.end_min && self.end_min <= 1440,
            "time window {}..{} is empty or out of range",
            self.start_min,
            self.end_min
        );
        ensure!(
            self.observed_time_s().is_some(),
            "needs a positive travel_time_s or speed_kmh"
        );
        Ok(())
    }

    /// The key that identifies a segment and direction for matching (time
    /// windows and vehicle classes share one match).
    pub fn match_key(&self) -> (String, String, String, Dir) {
        (
            self.source.clone(),
            self.release.clone(),
            self.segment_id.clone(),
            self.direction,
        )
    }
}

/// Moves time windows by `offset_min` (e.g. +420 to turn UTC into WIB),
/// rotating days and splitting windows that cross midnight.
pub fn shift_window(o: &Observation, offset_min: i32) -> Vec<Observation> {
    if offset_min == 0 {
        return vec![o.clone()];
    }
    let rot = |m: Days, by: i32| -> Days {
        let by = by.rem_euclid(7) as u32;
        let m = m as u32;
        (((m << by) | (m >> (7 - by))) & ALL_DAYS as u32) as Days
    };
    let (s, e) = (
        o.start_min as i32 + offset_min,
        o.end_min as i32 + offset_min,
    );
    let mut out = Vec::new();
    // Pieces of [s, e) split at day boundaries, each with its day offset.
    let mut a = s;
    while a < e {
        let day = a.div_euclid(1440);
        let b = e.min((day + 1) * 1440);
        let mut x = o.clone();
        x.days = rot(o.days, day);
        x.start_min = (a - day * 1440) as u16;
        x.end_min = (b - day * 1440) as u16;
        out.push(x);
        a = b;
    }
    out
}

fn schema() -> Arc<Schema> {
    let s = |n: &str, null| Field::new(n, DataType::Utf8, null);
    let f = |n: &str| Field::new(n, DataType::Float64, true);
    Arc::new(Schema::new(vec![
        s("source", false),
        s("source_release", false),
        s("licence_id", false),
        s("segment_id", false),
        s("direction", false),
        Field::new("geometry", DataType::Binary, false),
        s("osm_way_ids", true),
        s("road_class", true),
        Field::new("days", DataType::UInt8, false),
        Field::new("start_min", DataType::UInt16, false),
        Field::new("end_min", DataType::UInt16, false),
        s("date_from", true),
        s("date_to", true),
        s("vehicle_class", false),
        f("travel_time_s"),
        f("speed_kmh"),
        f("free_flow_kmh"),
        Field::new("samples", DataType::UInt32, true),
        f("length_m"),
    ]))
}

pub fn write(obs: &[Observation], path: &Path) -> Result<()> {
    let schema = schema();
    let (mut lo, mut hi) = ([180.0f64, 90.0], [-180.0f64, -90.0]);
    for p in obs.iter().flat_map(|o| &o.geometry) {
        lo = [lo[0].min(p.lng), lo[1].min(p.lat)];
        hi = [hi[0].max(p.lng), hi[1].max(p.lat)];
    }
    let props = WriterProperties::builder()
        .set_compression(Compression::ZSTD(ZstdLevel::default()))
        .set_key_value_metadata(Some(vec![
            KeyValue::new(
                GEO_KEY.into(),
                geo_metadata(
                    "geometry",
                    &["LineString"],
                    (!obs.is_empty()).then_some([lo[0], lo[1], hi[0], hi[1]]),
                ),
            ),
            KeyValue::new("waypath.kind".into(), "traffic_observations/1".to_string()),
        ]))
        .build();
    let tmp = path.with_extension("tmp");
    let mut w = ArrowWriter::try_new(File::create(&tmp)?, schema.clone(), Some(props))?;
    for chunk in obs.chunks(200_000) {
        let st = |f: &dyn Fn(&Observation) -> Option<String>| -> ArrayRef {
            Arc::new(StringArray::from_iter(chunk.iter().map(f)))
        };
        let fl = |f: &dyn Fn(&Observation) -> Option<f64>| -> ArrayRef {
            Arc::new(Float64Array::from_iter(chunk.iter().map(f)))
        };
        let geoms: Vec<Vec<u8>> = chunk
            .iter()
            .map(|o| {
                waypath_geometry::wkb::write_linestring(&LineString::new(
                    o.geometry
                        .iter()
                        .map(|p| Coord { x: p.lng, y: p.lat })
                        .collect(),
                ))
            })
            .collect();
        let cols: Vec<ArrayRef> = vec![
            st(&|o| Some(o.source.clone())),
            st(&|o| Some(o.release.clone())),
            st(&|o| Some(o.licence.clone())),
            st(&|o| Some(o.segment_id.clone())),
            st(&|o| Some(o.direction.as_str().into())),
            Arc::new(BinaryArray::from_iter_values(geoms.iter())),
            st(&|o| {
                (!o.osm_way_ids.is_empty()).then(|| {
                    o.osm_way_ids
                        .iter()
                        .map(|i| i.to_string())
                        .collect::<Vec<_>>()
                        .join(",")
                })
            }),
            st(&|o| o.road_class.map(|c| c.as_str().to_string())),
            Arc::new(UInt8Array::from_iter_values(chunk.iter().map(|o| o.days))),
            Arc::new(UInt16Array::from_iter_values(
                chunk.iter().map(|o| o.start_min),
            )),
            Arc::new(UInt16Array::from_iter_values(
                chunk.iter().map(|o| o.end_min),
            )),
            st(&|o| o.date_from.clone()),
            st(&|o| o.date_to.clone()),
            st(&|o| Some(o.vehicle.as_str().into())),
            fl(&|o| o.travel_time_s),
            fl(&|o| o.speed_kmh),
            fl(&|o| o.free_flow_kmh),
            Arc::new(UInt32Array::from_iter(chunk.iter().map(|o| o.samples))),
            fl(&|o| o.length_m),
        ];
        w.write(&RecordBatch::try_new(schema.clone(), cols)?)?;
    }
    w.close()?;
    std::fs::rename(&tmp, path)?;
    Ok(())
}

pub fn parse_way_ids(s: &str) -> Result<Vec<i64>> {
    s.split([',', ';', ' '])
        .map(str::trim)
        .filter(|x| !x.is_empty())
        .map(|x| {
            x.trim_start_matches(['w', 'W'])
                .split('@')
                .next()
                .unwrap_or("")
                .parse::<i64>()
                .with_context(|| format!("bad OSM way id {x:?}"))
        })
        .collect()
}

pub fn read(path: &Path) -> Result<Vec<Observation>> {
    let f = File::open(path).with_context(|| path.display().to_string())?;
    let b = ParquetRecordBatchReaderBuilder::try_new(f)?;
    let geo = b
        .metadata()
        .file_metadata()
        .key_value_metadata()
        .and_then(|kv| kv.iter().find(|k| k.key == GEO_KEY))
        .and_then(|k| k.value.clone());
    let gcol = primary_wkb_column(geo.as_deref())?;
    let mut out = Vec::new();
    for batch in b.build()? {
        let batch = batch?;
        let col = |n: &str| -> Result<ArrayRef> {
            batch
                .column_by_name(n)
                .cloned()
                .with_context(|| format!("{}: missing column {n}", path.display()))
        };
        macro_rules! typed {
            ($n:expr, $t:ty) => {
                col($n)?
                    .as_any()
                    .downcast_ref::<$t>()
                    .cloned()
                    .with_context(|| format!("column {} has the wrong type", $n))?
            };
        }
        let source = typed!("source", StringArray);
        let release = typed!("source_release", StringArray);
        let licence = typed!("licence_id", StringArray);
        let seg = typed!("segment_id", StringArray);
        let dir = typed!("direction", StringArray);
        let geom = typed!(gcol.as_str(), BinaryArray);
        let ways = typed!("osm_way_ids", StringArray);
        let class = typed!("road_class", StringArray);
        let days = typed!("days", UInt8Array);
        let start = typed!("start_min", UInt16Array);
        let end = typed!("end_min", UInt16Array);
        let dfrom = typed!("date_from", StringArray);
        let dto = typed!("date_to", StringArray);
        let veh = typed!("vehicle_class", StringArray);
        let tt = typed!("travel_time_s", Float64Array);
        let sp = typed!("speed_kmh", Float64Array);
        let ff = typed!("free_flow_kmh", Float64Array);
        let samples = typed!("samples", UInt32Array);
        let len = typed!("length_m", Float64Array);
        let os = |a: &StringArray, i| (!a.is_null(i)).then(|| a.value(i).to_string());
        let of = |a: &Float64Array, i| (!a.is_null(i)).then(|| a.value(i));
        for i in 0..batch.num_rows() {
            let ls = waypath_geometry::wkb::read_linestring(geom.value(i))
                .map_err(|e| anyhow::anyhow!("row {i}: {e}"))?;
            out.push(Observation {
                source: source.value(i).into(),
                release: release.value(i).into(),
                licence: licence.value(i).into(),
                segment_id: seg.value(i).into(),
                direction: Dir::parse(dir.value(i))?,
                geometry: ls.0.iter().map(|c| LatLng::new(c.y, c.x)).collect(),
                osm_way_ids: os(&ways, i)
                    .map(|s| parse_way_ids(&s))
                    .transpose()?
                    .unwrap_or_default(),
                road_class: os(&class, i).and_then(|s| s.parse::<RoadClass>().ok()),
                days: days.value(i),
                start_min: start.value(i),
                end_min: end.value(i),
                date_from: os(&dfrom, i),
                date_to: os(&dto, i),
                vehicle: Vehicle::parse(veh.value(i))?,
                travel_time_s: of(&tt, i),
                speed_kmh: of(&sp, i),
                free_flow_kmh: of(&ff, i),
                samples: (!samples.is_null(i)).then(|| samples.value(i)),
                length_m: of(&len, i),
            });
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    pub(crate) fn sample() -> Observation {
        Observation {
            source: "x".into(),
            release: "r1".into(),
            licence: "lic".into(),
            segment_id: "s1".into(),
            direction: Dir::Forward,
            geometry: vec![LatLng::new(-6.2, 106.8), LatLng::new(-6.2, 106.801)],
            osm_way_ids: vec![42],
            road_class: Some(RoadClass::Arterial),
            days: 0b1111,
            start_min: 420,
            end_min: 540,
            date_from: Some("2026-09-01".into()),
            date_to: None,
            vehicle: Vehicle::All,
            travel_time_s: None,
            speed_kmh: Some(20.0),
            free_flow_kmh: None,
            samples: Some(12),
            length_m: None,
        }
    }

    #[test]
    fn days_and_times() {
        assert_eq!(parse_days("mon-thu").unwrap(), 0b1111);
        assert_eq!(parse_days("sat,sun").unwrap(), 0b110_0000);
        assert_eq!(parse_days("fri-mon").unwrap(), 0b111_0001);
        assert_eq!(parse_days("daily").unwrap(), ALL_DAYS);
        assert!(parse_days("funday").is_err());
        assert_eq!(parse_hhmm("07:30").unwrap(), 450);
        assert_eq!(parse_hhmm("24:00").unwrap(), 1440);
        assert!(parse_hhmm("25:00").is_err());
        assert_eq!(days_to_string(0b101), "mon,wed");
        assert_eq!(parse_way_ids("w12@3, 15").unwrap(), vec![12, 15]);
    }

    #[test]
    fn utc_to_wib_rotates_and_splits() {
        let mut o = sample();
        o.days = 0b1; // Monday
        o.start_min = 22 * 60; // 22:00-24:00 UTC
        o.end_min = 1440;
        let s = shift_window(&o, 420);
        // -> Tuesday 05:00-07:00 WIB
        assert_eq!(s.len(), 1);
        assert_eq!((s[0].days, s[0].start_min, s[0].end_min), (0b10, 300, 420));
        o.start_min = 16 * 60; // 16:00-18:00 UTC -> Mon 23:00 - Tue 01:00
        o.end_min = 18 * 60;
        let s = shift_window(&o, 420);
        assert_eq!(s.len(), 2);
        assert_eq!((s[0].days, s[0].start_min, s[0].end_min), (0b1, 1380, 1440));
        assert_eq!((s[1].days, s[1].start_min, s[1].end_min), (0b10, 0, 60));
        // Sunday rolls to Monday.
        o.days = 0b100_0000;
        assert_eq!(shift_window(&o, 420)[1].days, 0b1);
    }

    #[test]
    fn parquet_roundtrip() {
        let mut b = sample();
        b.segment_id = "s2".into();
        b.direction = Dir::Both;
        b.osm_way_ids.clear();
        b.road_class = None;
        b.vehicle = Vehicle::Motorbike;
        b.speed_kmh = None;
        b.travel_time_s = Some(30.0);
        b.samples = None;
        let obs = vec![sample(), b];
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("o.parquet");
        write(&obs, &p).unwrap();
        let back = read(&p).unwrap();
        assert_eq!(back.len(), 2);
        for (a, b) in obs.iter().zip(&back) {
            assert_eq!(a.segment_id, b.segment_id);
            assert_eq!(a.direction, b.direction);
            assert_eq!(a.osm_way_ids, b.osm_way_ids);
            assert_eq!(a.road_class, b.road_class);
            assert_eq!(a.vehicle, b.vehicle);
            assert_eq!(a.samples, b.samples);
            assert_eq!(a.travel_time_s, b.travel_time_s);
            assert!((a.geometry[1].lng - b.geometry[1].lng).abs() < 1e-12);
        }
        assert!(sample().validate().is_ok());
        let t = sample().observed_time_s().unwrap();
        assert!((t - sample().geometry_length_m() / (20.0 / 3.6)).abs() < 1e-9);
    }
}
