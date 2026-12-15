//! The link table: which part of which OSM way, in which direction, each
//! provider segment covers.
//!
//! Links are keyed by OSM (way id, part of the way as fractions of its
//! length, direction of travel along the way's node order), not by graph edge
//! ids, so they outlive a graph rebuild: [`OsmIndex::resolve`] places a link on
//! any graph built from an extract where that way still exists. A link that no
//! longer resolves (way deleted, re-split under a new id, one-way flipped) is
//! re-matched from the observation geometry.

use crate::obs::Dir;
use anyhow::{bail, Context, Result};
use arrow::array::{
    Array, ArrayRef, BooleanArray, Float32Array, Int64Array, RecordBatch, StringArray, UInt32Array,
};
use arrow::datatypes::{DataType, Field, Schema};
use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use parquet::arrow::ArrowWriter;
use parquet::basic::{Compression, ZstdLevel};
use parquet::file::properties::WriterProperties;
use std::collections::HashMap;
use std::fs::File;
use std::path::Path;
use std::sync::Arc;
use waypath_builder::osm_keys::OsmKey;
use waypath_core::graph::{EdgeId, NONE};
use waypath_core::{Graph, Mode};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Confidence {
    /// One clear match.
    High,
    /// Another path in the corridor fits about as well (stacked or parallel
    /// roads): not used for speeds unless asked.
    Low,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Method {
    /// Matched inside the OSM ways the provider named.
    OsmHint,
    /// Matched by geometry alone.
    Geometry,
    /// Set by hand; never re-matched, kept while it resolves.
    Manual,
}

impl Method {
    pub fn as_str(self) -> &'static str {
        match self {
            Method::OsmHint => "osm_hint",
            Method::Geometry => "geometry",
            Method::Manual => "manual",
        }
    }
    pub fn parse(s: &str) -> Result<Self> {
        Ok(match s {
            "osm_hint" => Method::OsmHint,
            "geometry" => Method::Geometry,
            "manual" => Method::Manual,
            x => bail!("unknown link method {x:?}"),
        })
    }
}

/// One piece of a provider segment on one OSM way.
#[derive(Clone, Debug, PartialEq)]
pub struct Link {
    pub source: String,
    pub release: String,
    pub segment_id: String,
    /// `Forward` or `Backward` relative to the provider geometry.
    pub direction: Dir,
    /// Order of this piece along the segment, from 0.
    pub seq: u32,
    pub way_id: i64,
    /// Covered part of the way as fractions of its length, `way_from < way_to`.
    pub way_from: f32,
    pub way_to: f32,
    /// Travel follows the way's node order.
    pub way_forward: bool,
    pub length_m: f32,
    /// Part of the provider segment this piece covers, in travel order.
    pub seg_from: f32,
    pub seg_to: f32,
    pub confidence: Confidence,
    pub method: Method,
    /// Mode whose access rules the match followed.
    pub mode: Mode,
    /// Graph the match was made on (for QA; resolution does not need it).
    pub graph_version: String,
}

impl Link {
    pub fn key(&self) -> (String, String, String, Dir) {
        (
            self.source.clone(),
            self.release.clone(),
            self.segment_id.clone(),
            self.direction,
        )
    }
}

/// A link placed on one graph: directed edge and the covered part of it
/// (fractions of the edge length, in travel order).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    pub edge: EdgeId,
    pub from: f64,
    pub to: f64,
}

/// OSM keys of one graph, indexed by way.
pub struct OsmIndex {
    keys: Vec<OsmKey>,
    by_way: HashMap<i64, Vec<u32>>,
}

impl OsmIndex {
    pub fn new(keys: Vec<OsmKey>) -> Self {
        let mut by_way: HashMap<i64, Vec<u32>> = HashMap::new();
        for (g, k) in keys.iter().enumerate() {
            by_way.entry(k.way_id).or_default().push(g as u32);
        }
        for v in by_way.values_mut() {
            v.sort_by(|a, b| {
                keys[*a as usize]
                    .way_from
                    .total_cmp(&keys[*b as usize].way_from)
            });
        }
        OsmIndex { keys, by_way }
    }

    pub fn key(&self, geom: u32) -> &OsmKey {
        &self.keys[geom as usize]
    }

    pub fn has_way(&self, way: i64) -> bool {
        self.by_way.contains_key(&way)
    }

    pub fn geoms_of_way(&self, way: i64) -> &[u32] {
        self.by_way.get(&way).map(Vec::as_slice).unwrap_or(&[])
    }

    /// Way fractions of a part `[a, b]` of geometry `geom` (digitisation order).
    pub fn way_part(&self, geom: u32, a: f64, b: f64) -> (f32, f32) {
        let k = &self.keys[geom as usize];
        let span = (k.way_to - k.way_from) as f64;
        (
            (k.way_from as f64 + a * span) as f32,
            (k.way_from as f64 + b * span) as f32,
        )
    }

    /// Places a link on `graph`. `None` if the way is gone, the covered part
    /// is no longer all there, or the needed direction is closed to `link.mode`.
    pub fn resolve(&self, graph: &Graph, link: &Link) -> Option<Vec<Placed>> {
        let geoms = self.by_way.get(&link.way_id)?;
        let (lf, lt) = (link.way_from as f64, link.way_to as f64);
        if lt <= lf {
            return None;
        }
        let mut out = Vec::new();
        let mut covered = 0.0;
        for &g in geoms {
            let k = &self.keys[g as usize];
            let (gf, gt) = (k.way_from as f64, k.way_to as f64);
            let (a, b) = (lf.max(gf), lt.min(gt));
            if b - a <= 1e-9 || gt <= gf {
                continue;
            }
            covered += b - a;
            // Part of the geometry, digitisation order.
            let (pa, pb) = ((a - gf) / (gt - gf), (b - gf) / (gt - gf));
            let e = graph.geom_edges(g)[usize::from(!link.way_forward)];
            if e == NONE || !graph.edge(e).allows(link.mode) {
                return None;
            }
            let (from, to) = if link.way_forward {
                (pa, pb)
            } else {
                (1.0 - pb, 1.0 - pa)
            };
            out.push(Placed { edge: e, from, to });
        }
        // The whole covered part must still exist on this graph.
        if covered < (lt - lf) * 0.98 {
            return None;
        }
        if !link.way_forward {
            out.reverse();
        }
        Some(out)
    }
}

fn schema() -> Arc<Schema> {
    let s = |n: &str| Field::new(n, DataType::Utf8, false);
    let f = |n: &str| Field::new(n, DataType::Float32, false);
    Arc::new(Schema::new(vec![
        s("source"),
        s("source_release"),
        s("segment_id"),
        s("direction"),
        Field::new("seq", DataType::UInt32, false),
        Field::new("osm_way_id", DataType::Int64, false),
        f("way_from"),
        f("way_to"),
        Field::new("way_forward", DataType::Boolean, false),
        f("length_m"),
        f("segment_from"),
        f("segment_to"),
        s("confidence"),
        s("method"),
        s("mode"),
        s("graph_version"),
    ]))
}

pub fn write(links: &[Link], path: &Path) -> Result<()> {
    let schema = schema();
    let props = WriterProperties::builder()
        .set_compression(Compression::ZSTD(ZstdLevel::default()))
        .build();
    let tmp = path.with_extension("tmp");
    let mut w = ArrowWriter::try_new(File::create(&tmp)?, schema.clone(), Some(props))?;
    for c in links.chunks(500_000) {
        let st = |f: &dyn Fn(&Link) -> String| -> ArrayRef {
            Arc::new(StringArray::from_iter_values(c.iter().map(f)))
        };
        let fl = |f: &dyn Fn(&Link) -> f32| -> ArrayRef {
            Arc::new(Float32Array::from_iter_values(c.iter().map(f)))
        };
        let cols: Vec<ArrayRef> = vec![
            st(&|l| l.source.clone()),
            st(&|l| l.release.clone()),
            st(&|l| l.segment_id.clone()),
            st(&|l| l.direction.as_str().into()),
            Arc::new(UInt32Array::from_iter_values(c.iter().map(|l| l.seq))),
            Arc::new(Int64Array::from_iter_values(c.iter().map(|l| l.way_id))),
            fl(&|l| l.way_from),
            fl(&|l| l.way_to),
            Arc::new(BooleanArray::from_iter(
                c.iter().map(|l| Some(l.way_forward)),
            )),
            fl(&|l| l.length_m),
            fl(&|l| l.seg_from),
            fl(&|l| l.seg_to),
            st(&|l| {
                match l.confidence {
                    Confidence::High => "high",
                    Confidence::Low => "low",
                }
                .into()
            }),
            st(&|l| l.method.as_str().into()),
            st(&|l| l.mode.to_string()),
            st(&|l| l.graph_version.clone()),
        ];
        w.write(&RecordBatch::try_new(schema.clone(), cols)?)?;
    }
    w.close()?;
    std::fs::rename(&tmp, path)?;
    Ok(())
}

pub fn read(path: &Path) -> Result<Vec<Link>> {
    let f = File::open(path).with_context(|| path.display().to_string())?;
    let mut out = Vec::new();
    for batch in ParquetRecordBatchReaderBuilder::try_new(f)?.build()? {
        let batch = batch?;
        macro_rules! typed {
            ($n:expr, $t:ty) => {
                batch
                    .column_by_name($n)
                    .and_then(|c| c.as_any().downcast_ref::<$t>().cloned())
                    .with_context(|| format!("{}: column {}", path.display(), $n))?
            };
        }
        let source = typed!("source", StringArray);
        let release = typed!("source_release", StringArray);
        let seg = typed!("segment_id", StringArray);
        let dir = typed!("direction", StringArray);
        let seq = typed!("seq", UInt32Array);
        let way = typed!("osm_way_id", Int64Array);
        let wf = typed!("way_from", Float32Array);
        let wt = typed!("way_to", Float32Array);
        let fwd = typed!("way_forward", BooleanArray);
        let len = typed!("length_m", Float32Array);
        let sf = typed!("segment_from", Float32Array);
        let stt = typed!("segment_to", Float32Array);
        let conf = typed!("confidence", StringArray);
        let method = typed!("method", StringArray);
        let mode = typed!("mode", StringArray);
        let gv = typed!("graph_version", StringArray);
        for i in 0..batch.num_rows() {
            out.push(Link {
                source: source.value(i).into(),
                release: release.value(i).into(),
                segment_id: seg.value(i).into(),
                direction: Dir::parse(dir.value(i))?,
                seq: seq.value(i),
                way_id: way.value(i),
                way_from: wf.value(i),
                way_to: wt.value(i),
                way_forward: fwd.value(i),
                length_m: len.value(i),
                seg_from: sf.value(i),
                seg_to: stt.value(i),
                confidence: if conf.value(i) == "low" {
                    Confidence::Low
                } else {
                    Confidence::High
                },
                method: Method::parse(method.value(i))?,
                mode: mode
                    .value(i)
                    .parse()
                    .map_err(|_| anyhow::anyhow!("bad mode {:?}", mode.value(i)))?,
                graph_version: gv.value(i).into(),
            });
        }
    }
    Ok(out)
}
