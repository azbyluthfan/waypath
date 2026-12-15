//! OSM keys of the graph's road geometries: which OSM way, and which part of
//! it, each geometry came from.
//!
//! Graph edge and geometry ids are positions in arrays and change on every
//! rebuild. These keys do not: `(way_id, from_node, to_node)` names the same
//! stretch of road in any build made from an OSM extract where that way was not
//! re-split, and `way_from`/`way_to` (fractions of the way's length) locate it
//! even when it was. Traffic links are stored against these keys and
//! re-attached to each new build (see docs/design/traffic-import.md).
//!
//! Written next to the graph as `<graph stem>.osmkeys.parquet`, one row per
//! geometry, in geometry-id order.

use anyhow::{bail, Context, Result};
use arrow::array::{Array, Float32Array, Int64Array, RecordBatch, UInt32Array};
use arrow::datatypes::{DataType, Field, Schema};
use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use parquet::arrow::ArrowWriter;
use parquet::basic::{Compression, ZstdLevel};
use parquet::file::metadata::KeyValue;
use parquet::file::properties::WriterProperties;
use std::fs::File;
use std::path::{Path, PathBuf};
use std::sync::Arc;

const VERSION_KEY: &str = "waypath.graph_version";

/// Where one road geometry sits in OSM. The geometry runs from `from_node` to
/// `to_node` in the way's node order (its forward direction).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OsmKey {
    pub way_id: i64,
    pub from_node: i64,
    pub to_node: i64,
    /// Start and end as fractions of the way's length, `way_from < way_to`.
    pub way_from: f32,
    pub way_to: f32,
    /// The way's full length in metres.
    pub way_length_m: f32,
}

/// Default location: `graph_x.bin` -> `graph_x.osmkeys.parquet`.
pub fn path_for(graph: &Path) -> PathBuf {
    graph.with_extension("osmkeys.parquet")
}

pub fn write(keys: &[OsmKey], graph_version: &str, path: &Path) -> Result<()> {
    let schema = Arc::new(Schema::new(vec![
        Field::new("geom_id", DataType::UInt32, false),
        Field::new("way_id", DataType::Int64, false),
        Field::new("from_node", DataType::Int64, false),
        Field::new("to_node", DataType::Int64, false),
        Field::new("way_from", DataType::Float32, false),
        Field::new("way_to", DataType::Float32, false),
        Field::new("way_length_m", DataType::Float32, false),
    ]));
    let props = WriterProperties::builder()
        .set_compression(Compression::ZSTD(ZstdLevel::default()))
        .set_key_value_metadata(Some(vec![KeyValue::new(
            VERSION_KEY.into(),
            graph_version.to_string(),
        )]))
        .build();
    let mut w = ArrowWriter::try_new(File::create(path)?, schema.clone(), Some(props))?;
    for (n, chunk) in keys.chunks(1_000_000).enumerate() {
        let base = (n * 1_000_000) as u32;
        let cols: Vec<Arc<dyn Array>> = vec![
            Arc::new(UInt32Array::from_iter_values(
                (0..chunk.len() as u32).map(|i| base + i),
            )),
            Arc::new(Int64Array::from_iter_values(chunk.iter().map(|k| k.way_id))),
            Arc::new(Int64Array::from_iter_values(
                chunk.iter().map(|k| k.from_node),
            )),
            Arc::new(Int64Array::from_iter_values(
                chunk.iter().map(|k| k.to_node),
            )),
            Arc::new(Float32Array::from_iter_values(
                chunk.iter().map(|k| k.way_from),
            )),
            Arc::new(Float32Array::from_iter_values(
                chunk.iter().map(|k| k.way_to),
            )),
            Arc::new(Float32Array::from_iter_values(
                chunk.iter().map(|k| k.way_length_m),
            )),
        ];
        w.write(&RecordBatch::try_new(schema.clone(), cols)?)?;
    }
    w.close()?;
    Ok(())
}

/// Reads keys and checks they belong to `graph_version` with `num_geoms` rows.
pub fn read(path: &Path, graph_version: &str, num_geoms: usize) -> Result<Vec<OsmKey>> {
    let f = File::open(path).with_context(|| path.display().to_string())?;
    let b = ParquetRecordBatchReaderBuilder::try_new(f)?;
    let ver = b
        .metadata()
        .file_metadata()
        .key_value_metadata()
        .and_then(|kv| kv.iter().find(|k| k.key == VERSION_KEY))
        .and_then(|k| k.value.clone())
        .unwrap_or_default();
    if ver != graph_version {
        bail!(
            "{} is for graph {ver:?}, not {graph_version:?}",
            path.display()
        );
    }
    let mut out = Vec::with_capacity(num_geoms);
    for batch in b.build()? {
        let batch = batch?;
        let col = |name: &str| batch.column_by_name(name).cloned();
        let get_i = |n: &str| -> Result<Int64Array> {
            col(n)
                .and_then(|c| c.as_any().downcast_ref::<Int64Array>().cloned())
                .with_context(|| format!("column {n}"))
        };
        let get_f = |n: &str| -> Result<Float32Array> {
            col(n)
                .and_then(|c| c.as_any().downcast_ref::<Float32Array>().cloned())
                .with_context(|| format!("column {n}"))
        };
        let (way, from, to) = (get_i("way_id")?, get_i("from_node")?, get_i("to_node")?);
        let (wf, wt, wl) = (get_f("way_from")?, get_f("way_to")?, get_f("way_length_m")?);
        for i in 0..batch.num_rows() {
            out.push(OsmKey {
                way_id: way.value(i),
                from_node: from.value(i),
                to_node: to.value(i),
                way_from: wf.value(i),
                way_to: wt.value(i),
                way_length_m: wl.value(i),
            });
        }
    }
    if out.len() != num_geoms {
        bail!(
            "{} has {} rows, graph has {num_geoms} geometries",
            path.display(),
            out.len()
        );
    }
    Ok(out)
}
