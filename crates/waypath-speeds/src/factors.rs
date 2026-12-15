//! Congestion factor table (`factors_<version>.parquet`).
//!
//! Parquet schema (one row per cell; extra columns are ignored):
//!
//! | column      | type    | values                                             |
//! |-------------|---------|----------------------------------------------------|
//! | zone_type   | utf8    | `metro_core`, `metro_periphery`, `secondary_city`, `rural`, or `*` (parent for all zones) |
//! | road_class  | utf8    | `toll`, `arterial`, `collector`, `local`, `minor`  |
//! | day_type    | utf8    | `mon_thu`, `fri`, `sat`, `sun`                     |
//! | slot        | int     | 0..=19                                             |
//! | factor      | float   | typically 0.1..=1.2                                |
//! | n_obs       | int     | optional                                           |
//! | confidence  | utf8    | `high` or `low`                                    |
//!
//! The version comes from the file's key-value metadata `waypath.factor_version`,
//! else from the file name (`factors_<version>.parquet`).
//!
//! On load, every (zone, class, slot) cell is resolved once with the fallback
//! order from the design, so a lookup at request time is a single array read.

use crate::SpeedsError;
use arrow::array::{Array, AsArray, RecordBatch};
use arrow::compute::cast;
use arrow::datatypes::{DataType, Field, Schema};
use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use parquet::arrow::ArrowWriter;
use parquet::file::metadata::KeyValue;
use parquet::file::properties::WriterProperties;
use std::collections::HashMap;
use std::fs::File;
use std::path::Path;
use std::sync::Arc;
use waypath_core::{DayType, RoadClass, Slot, ZoneType};

pub const VERSION_KEY: &str = "waypath.factor_version";
/// Factors outside this range are rejected as corrupt.
const SANE_RANGE: std::ops::RangeInclusive<f64> = 0.05..=2.0;

/// Where a resolved factor came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FactorSource {
    /// Exact cell with sufficient confidence (design step 3).
    Exact,
    /// Parent cell: coarser zone or adjacent slot (step 4).
    Parent,
    /// No usable cell: free-flow (step 5).
    Missing,
}

#[derive(Clone, Copy, Debug)]
pub struct Resolved {
    pub factor: f32,
    pub source: FactorSource,
}

/// One row of the published table.
#[derive(Clone, Debug, PartialEq)]
pub struct FactorRow {
    /// `None` means the all-zones parent (`*`).
    pub zone: Option<ZoneType>,
    pub class: RoadClass,
    pub slot: Slot,
    pub factor: f64,
    pub n_obs: Option<i64>,
    pub high_confidence: bool,
}

/// A loaded, fully resolved factor table.
#[derive(Debug)]
pub struct FactorTable {
    version: String,
    cells: Vec<Resolved>,
    rows: usize,
    missing_cells: usize,
}

#[inline]
fn idx(zone: ZoneType, class: RoadClass, slot: Slot) -> usize {
    ((zone as usize) * RoadClass::COUNT + class as usize) * Slot::COUNT + slot.ordinal()
}

impl FactorTable {
    pub fn version(&self) -> &str {
        &self.version
    }
    pub fn rows(&self) -> usize {
        self.rows
    }
    /// Cells that resolve to free-flow (no exact or parent value).
    pub fn missing_cells(&self) -> usize {
        self.missing_cells
    }

    #[inline]
    pub fn lookup(&self, zone: ZoneType, class: RoadClass, slot: Slot) -> Resolved {
        self.cells[idx(zone, class, slot)]
    }

    /// Builds a table from rows, applying the fallback order.
    pub fn from_rows(version: impl Into<String>, rows: &[FactorRow]) -> Result<Self, SpeedsError> {
        let mut map: HashMap<(Option<ZoneType>, RoadClass, Slot), &FactorRow> = HashMap::new();
        for r in rows {
            if !SANE_RANGE.contains(&r.factor) || !r.factor.is_finite() {
                return Err(SpeedsError::Invalid(format!(
                    "factor {} out of range in {:?}",
                    r.factor, r
                )));
            }
            if map.insert((r.zone, r.class, r.slot), r).is_some() {
                return Err(SpeedsError::Invalid(format!(
                    "duplicate cell {:?}",
                    (r.zone, r.class, r.slot)
                )));
            }
        }
        let good = |k: &(Option<ZoneType>, RoadClass, Slot)| {
            map.get(k).filter(|r| r.high_confidence).map(|r| r.factor)
        };

        let mut cells = vec![
            Resolved {
                factor: 1.0,
                source: FactorSource::Missing
            };
            ZoneType::COUNT * RoadClass::COUNT * Slot::COUNT
        ];
        let mut missing = 0;
        for zone in ZoneType::ALL {
            for class in RoadClass::ALL {
                for d in DayType::ALL {
                    for i in 0..Slot::PER_DAY as u8 {
                        let slot = Slot {
                            day_type: d,
                            index: i,
                        };
                        let resolved = if let Some(f) = good(&(Some(zone), class, slot)) {
                            Resolved {
                                factor: f as f32,
                                source: FactorSource::Exact,
                            }
                        } else if let Some(f) = good(&(None, class, slot)) {
                            Resolved {
                                factor: f as f32,
                                source: FactorSource::Parent,
                            }
                        } else {
                            let adj: Vec<f64> = slot
                                .adjacent()
                                .filter_map(|s| good(&(Some(zone), class, s)))
                                .collect();
                            if adj.is_empty() {
                                missing += 1;
                                Resolved {
                                    factor: 1.0,
                                    source: FactorSource::Missing,
                                }
                            } else {
                                let f = adj.iter().sum::<f64>() / adj.len() as f64;
                                Resolved {
                                    factor: f as f32,
                                    source: FactorSource::Parent,
                                }
                            }
                        };
                        cells[idx(zone, class, slot)] = resolved;
                    }
                }
            }
        }
        Ok(FactorTable {
            version: version.into(),
            cells,
            rows: rows.len(),
            missing_cells: missing,
        })
    }

    /// Loads and validates a Parquet factor table.
    pub fn load_parquet(path: impl AsRef<Path>) -> Result<Self, SpeedsError> {
        let path = path.as_ref();
        let builder = ParquetRecordBatchReaderBuilder::try_new(File::open(path)?)?;
        let kv_version = builder
            .metadata()
            .file_metadata()
            .key_value_metadata()
            .and_then(|kv| {
                kv.iter()
                    .find(|k| k.key == VERSION_KEY)
                    .and_then(|k| k.value.clone())
            });
        let version = kv_version.unwrap_or_else(|| {
            let stem = path
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("unknown");
            stem.strip_prefix("factors_").unwrap_or(stem).to_string()
        });

        let mut rows = Vec::new();
        for batch in builder.build()? {
            rows.extend(rows_from_batch(&batch?)?);
        }
        Self::from_rows(version, &rows)
    }
}

fn col(batch: &RecordBatch, name: &str, ty: &DataType) -> Result<Arc<dyn Array>, SpeedsError> {
    let c = batch
        .column_by_name(name)
        .ok_or_else(|| SpeedsError::Invalid(format!("missing column '{name}'")))?;
    Ok(cast(c, ty)?)
}

fn rows_from_batch(batch: &RecordBatch) -> Result<Vec<FactorRow>, SpeedsError> {
    let zone = col(batch, "zone_type", &DataType::Utf8)?;
    let class = col(batch, "road_class", &DataType::Utf8)?;
    let day = col(batch, "day_type", &DataType::Utf8)?;
    let slot = col(batch, "slot", &DataType::Int64)?;
    let factor = col(batch, "factor", &DataType::Float64)?;
    let conf = col(batch, "confidence", &DataType::Utf8)?;
    let n_obs = batch
        .column_by_name("n_obs")
        .map(|c| cast(c, &DataType::Int64))
        .transpose()?;

    let (zone, class, day, conf) = (
        zone.as_string::<i32>(),
        class.as_string::<i32>(),
        day.as_string::<i32>(),
        conf.as_string::<i32>(),
    );
    let slot = slot.as_primitive::<arrow::datatypes::Int64Type>();
    let factor = factor.as_primitive::<arrow::datatypes::Float64Type>();
    let n_obs = n_obs
        .as_ref()
        .map(|c| c.as_primitive::<arrow::datatypes::Int64Type>().clone());

    let mut out = Vec::with_capacity(batch.num_rows());
    for i in 0..batch.num_rows() {
        let null = |a: &dyn Array| a.is_null(i);
        if null(zone) || null(class) || null(day) || null(slot) || null(factor) || null(conf) {
            return Err(SpeedsError::Invalid(format!(
                "null in required column at row {i}"
            )));
        }
        let z = zone.value(i);
        let zone = if z == "*" {
            None
        } else {
            Some(z.parse::<ZoneType>().map_err(SpeedsError::Invalid)?)
        };
        let s = slot.value(i);
        let day_type = day
            .value(i)
            .parse::<DayType>()
            .map_err(SpeedsError::Invalid)?;
        let slot = u8::try_from(s)
            .ok()
            .and_then(|s| Slot::new(day_type, s))
            .ok_or_else(|| SpeedsError::Invalid(format!("slot {s} out of range")))?;
        let high_confidence = match conf.value(i) {
            "high" => true,
            "low" => false,
            other => {
                return Err(SpeedsError::Invalid(format!(
                    "confidence '{other}' (expected high|low)"
                )))
            }
        };
        out.push(FactorRow {
            zone,
            class: class
                .value(i)
                .parse::<RoadClass>()
                .map_err(SpeedsError::Invalid)?,
            slot,
            factor: factor.value(i),
            n_obs: n_obs
                .as_ref()
                .and_then(|c| (!c.is_null(i)).then(|| c.value(i))),
            high_confidence,
        });
    }
    Ok(out)
}

/// Writes rows as a factor table (used by tests and later by Tripcast's publisher).
pub fn write_parquet(
    path: impl AsRef<Path>,
    version: &str,
    rows: &[FactorRow],
) -> Result<(), SpeedsError> {
    use arrow::array::{Float64Array, Int32Array, Int64Array, StringArray};
    let schema = Arc::new(Schema::new(vec![
        Field::new("zone_type", DataType::Utf8, false),
        Field::new("road_class", DataType::Utf8, false),
        Field::new("day_type", DataType::Utf8, false),
        Field::new("slot", DataType::Int32, false),
        Field::new("factor", DataType::Float64, false),
        Field::new("n_obs", DataType::Int64, true),
        Field::new("confidence", DataType::Utf8, false),
    ]));
    let batch = RecordBatch::try_new(
        schema.clone(),
        vec![
            Arc::new(StringArray::from_iter_values(
                rows.iter().map(|r| r.zone.map_or("*", |z| z.as_str())),
            )),
            Arc::new(StringArray::from_iter_values(
                rows.iter().map(|r| r.class.as_str()),
            )),
            Arc::new(StringArray::from_iter_values(
                rows.iter().map(|r| r.slot.day_type.as_str()),
            )),
            Arc::new(Int32Array::from_iter_values(
                rows.iter().map(|r| r.slot.index as i32),
            )),
            Arc::new(Float64Array::from_iter_values(
                rows.iter().map(|r| r.factor),
            )),
            Arc::new(Int64Array::from_iter(rows.iter().map(|r| r.n_obs))),
            Arc::new(StringArray::from_iter_values(rows.iter().map(|r| {
                if r.high_confidence {
                    "high"
                } else {
                    "low"
                }
            }))),
        ],
    )?;
    let props = WriterProperties::builder()
        .set_key_value_metadata(Some(vec![KeyValue::new(
            VERSION_KEY.to_string(),
            version.to_string(),
        )]))
        .build();
    let mut w = ArrowWriter::try_new(File::create(path)?, schema, Some(props))?;
    w.write(&batch)?;
    w.close()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(
        zone: Option<ZoneType>,
        class: RoadClass,
        d: DayType,
        i: u8,
        f: f64,
        high: bool,
    ) -> FactorRow {
        FactorRow {
            zone,
            class,
            slot: Slot {
                day_type: d,
                index: i,
            },
            factor: f,
            n_obs: Some(10),
            high_confidence: high,
        }
    }

    #[test]
    fn fallback_order() {
        use DayType::*;
        use RoadClass::*;
        use ZoneType::*;
        let rows = vec![
            row(Some(MetroCore), Arterial, MonThu, 4, 0.5, true), // exact
            row(Some(MetroCore), Arterial, MonThu, 5, 0.3, false), // low confidence
            row(None, Arterial, MonThu, 5, 0.6, true),            // all-zones parent
            row(Some(Rural), Local, Sat, 10, 0.9, true),          // neighbour of slot 11
            row(Some(Rural), Local, Sat, 12, 0.7, true),          // neighbour of slot 11
        ];
        let t = FactorTable::from_rows("v1", &rows).unwrap();
        let s = |d, i| Slot {
            day_type: d,
            index: i,
        };
        let r = t.lookup(MetroCore, Arterial, s(MonThu, 4));
        assert_eq!((r.factor, r.source), (0.5, FactorSource::Exact));
        let r = t.lookup(MetroCore, Arterial, s(MonThu, 5));
        assert_eq!((r.factor, r.source), (0.6, FactorSource::Parent));
        let r = t.lookup(Rural, Local, s(Sat, 11));
        assert!((r.factor - 0.8).abs() < 1e-6 && r.source == FactorSource::Parent);
        // Slot 3 has an exact neighbour at slot 4.
        assert_eq!(
            t.lookup(MetroCore, Arterial, s(MonThu, 3)).source,
            FactorSource::Parent
        );
        let r = t.lookup(MetroCore, Toll, s(Sun, 0));
        assert_eq!((r.factor, r.source), (1.0, FactorSource::Missing));
    }

    #[test]
    fn parquet_roundtrip_and_validation() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("factors_2026w50.parquet");
        let rows = vec![row(
            Some(ZoneType::MetroCore),
            RoadClass::Toll,
            DayType::Fri,
            13,
            0.42,
            true,
        )];
        write_parquet(&p, "2026w50", &rows).unwrap();
        let t = FactorTable::load_parquet(&p).unwrap();
        assert_eq!(t.version(), "2026w50");
        assert_eq!(t.rows(), 1);
        let r = t.lookup(
            ZoneType::MetroCore,
            RoadClass::Toll,
            Slot {
                day_type: DayType::Fri,
                index: 13,
            },
        );
        assert!((r.factor - 0.42).abs() < 1e-6);

        let bad = vec![row(None, RoadClass::Toll, DayType::Fri, 13, 5.0, true)];
        assert!(FactorTable::from_rows("x", &bad).is_err());
        let dup = vec![rows[0].clone(), rows[0].clone()];
        assert!(FactorTable::from_rows("x", &dup).is_err());
    }
}
