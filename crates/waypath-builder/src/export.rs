//! Exports the graph's directed edges as GeoParquet, for QA in QGIS/DuckDB
//! (e.g. check which gangs are motorbike-only, or one-way per mode).

use crate::geoparquet::{geo_metadata, GEO_KEY};
use anyhow::Result;
use arrow::array::{
    ArrayRef, BinaryArray, BooleanArray, Float32Array, Int32Array, RecordBatch, StringArray,
    UInt32Array,
};
use arrow::datatypes::{DataType, Field, Schema};
use geo_types::{Coord, LineString};
use parquet::arrow::ArrowWriter;
use parquet::basic::{Compression, ZstdLevel};
use parquet::file::metadata::KeyValue;
use parquet::file::properties::WriterProperties;
use std::fs::File;
use std::path::Path;
use std::sync::Arc;
use waypath_core::graph::{FLAG_NARROW, FLAG_WIDTH_TAGGED};
use waypath_core::{Graph, Mode};

const BATCH: usize = 500_000;

pub fn export_edges(g: &Graph, path: &Path) -> Result<usize> {
    let schema = Arc::new(Schema::new(vec![
        Field::new("edge_id", DataType::UInt32, false),
        Field::new("tail", DataType::UInt32, false),
        Field::new("head", DataType::UInt32, false),
        Field::new("road_class", DataType::Utf8, false),
        Field::new("zone_type", DataType::Utf8, false),
        Field::new("length_m", DataType::Float32, false),
        Field::new("car", DataType::Boolean, false),
        Field::new("motorbike", DataType::Boolean, false),
        Field::new("cycle", DataType::Boolean, false),
        Field::new("walk", DataType::Boolean, false),
        Field::new("car_kmh", DataType::Int32, false),
        Field::new("motorbike_kmh", DataType::Int32, false),
        Field::new("width_m", DataType::Float32, false),
        Field::new("width_tagged", DataType::Boolean, false),
        Field::new("narrow", DataType::Boolean, false),
        Field::new("geometry", DataType::Binary, false),
    ]));
    let b = g.bbox();
    let props = WriterProperties::builder()
        .set_compression(Compression::ZSTD(ZstdLevel::default()))
        .set_key_value_metadata(Some(vec![
            KeyValue::new(
                GEO_KEY.into(),
                geo_metadata(
                    "geometry",
                    &["LineString"],
                    Some([b.min.lng, b.min.lat, b.max.lng, b.max.lat]),
                ),
            ),
            KeyValue::new("waypath.graph_version".into(), g.version().to_string()),
        ]))
        .build();
    let mut w = ArrowWriter::try_new(File::create(path)?, schema.clone(), Some(props))?;

    let edges = g.edges();
    for start in (0..edges.len()).step_by(BATCH) {
        let range = start..(start + BATCH).min(edges.len());
        let recs = &edges[range.clone()];
        let ids: Vec<u32> = range.clone().map(|e| e as u32).collect();
        let allows = |m: Mode| -> ArrayRef {
            Arc::new(BooleanArray::from_iter(
                recs.iter().map(|r| Some(r.allows(m))),
            ))
        };
        let geoms: Vec<Vec<u8>> = ids
            .iter()
            .map(|&e| {
                let ls = LineString::new(
                    g.edge_points(e)
                        .iter()
                        .map(|p| Coord { x: p.lng, y: p.lat })
                        .collect(),
                );
                waypath_geometry::wkb::write_linestring(&ls)
            })
            .collect();
        let cols: Vec<ArrayRef> = vec![
            Arc::new(UInt32Array::from(ids.clone())),
            Arc::new(UInt32Array::from_iter_values(recs.iter().map(|r| r.tail))),
            Arc::new(UInt32Array::from_iter_values(recs.iter().map(|r| r.head))),
            Arc::new(StringArray::from_iter_values(
                recs.iter().map(|r| r.road_class().as_str()),
            )),
            Arc::new(StringArray::from_iter_values(
                recs.iter().map(|r| r.zone().as_str()),
            )),
            Arc::new(Float32Array::from_iter_values(
                recs.iter().map(|r| r.length_m),
            )),
            allows(Mode::Car),
            allows(Mode::Motorbike),
            allows(Mode::Cycle),
            allows(Mode::Walk),
            Arc::new(Int32Array::from_iter_values(
                recs.iter().map(|r| r.car_kmh as i32),
            )),
            Arc::new(Int32Array::from_iter_values(
                recs.iter().map(|r| r.moto_kmh as i32),
            )),
            Arc::new(Float32Array::from_iter_values(
                recs.iter().map(|r| r.width_dm as f32 / 10.0),
            )),
            Arc::new(BooleanArray::from_iter(
                recs.iter().map(|r| Some(r.flags & FLAG_WIDTH_TAGGED != 0)),
            )),
            Arc::new(BooleanArray::from_iter(
                recs.iter().map(|r| Some(r.flags & FLAG_NARROW != 0)),
            )),
            Arc::new(BinaryArray::from_iter_values(geoms.iter())),
        ];
        w.write(&RecordBatch::try_new(schema.clone(), cols)?)?;
    }
    w.close()?;
    Ok(edges.len())
}
