//! Per-road speed factors for one graph build.
//!
//! A factor is `our free-flow time / observed time` for one directed edge in
//! one weekly slot, so `speed = free-flow speed x factor`, the same meaning as
//! the factor table. Car and motorbike are stored separately; a motorbike
//! value of "none" means "derive it from the car value".
//!
//! File layout (little endian), built by `waypath-traffic build-speeds`:
//!
//! ```text
//! magic     b"WPRDSPD1"
//! u32       length of the JSON header
//! JSON      { graph_version, num_edges, rows, slots, min_factor, max_factor, sources, ... }
//! u32[rows] edge ids, ascending
//! u8[rows * slots]  car factors   (0 = none, else log-scaled, see [`decode`])
//! u8[rows * slots]  motorbike factors
//! ```
//!
//! The file is tied to a graph version: edge ids change on every rebuild, so
//! it is rebuilt from the OSM-keyed link table each time (see
//! docs/design/traffic-import.md).

use crate::SpeedsError;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;
use waypath_core::graph::{EdgeId, NONE};
use waypath_core::{Graph, Slot};

const MAGIC: &[u8; 8] = b"WPRDSPD1";
/// Factors are stored in one byte on a log scale between these bounds:
/// 254 steps of about 1.6%, so any value is within 0.8% (a linear byte
/// would lose 5% at heavy congestion). The top end leaves room for night
/// speeds above Waypath's default free-flow.
pub const MIN_FACTOR: f64 = 0.05;
pub const MAX_FACTOR: f64 = 2.55;

/// One source that contributed to a file.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct SourceInfo {
    pub source: String,
    pub release: String,
    pub licence: String,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Header {
    pub version: String,
    pub graph_version: String,
    pub num_edges: usize,
    pub rows: usize,
    pub slots: usize,
    pub min_factor: f64,
    pub max_factor: f64,
    pub sources: Vec<SourceInfo>,
}

/// Factors per slot for one edge; 0 = no value.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeFactors {
    pub car: [u8; Slot::COUNT],
    pub moto: [u8; Slot::COUNT],
}

impl Default for EdgeFactors {
    fn default() -> Self {
        EdgeFactors {
            car: [0; Slot::COUNT],
            moto: [0; Slot::COUNT],
        }
    }
}

/// Encodes a factor (clamped to [MIN_FACTOR, MAX_FACTOR]) as 1..=255.
pub fn encode(f: f64) -> u8 {
    let t = (f.clamp(MIN_FACTOR, MAX_FACTOR) / MIN_FACTOR).ln() / (MAX_FACTOR / MIN_FACTOR).ln();
    (1.0 + t * 254.0).round().clamp(1.0, 255.0) as u8
}

/// Inverse of [`encode`] for a non-zero byte.
pub fn decode(v: u8) -> f64 {
    MIN_FACTOR * (MAX_FACTOR / MIN_FACTOR).powf((v.max(1) - 1) as f64 / 254.0)
}

fn lut() -> [f32; 256] {
    let mut t = [0.0f32; 256];
    for (v, x) in t.iter_mut().enumerate().skip(1) {
        *x = decode(v as u8) as f32;
    }
    t
}

pub struct RoadSpeeds {
    header: Header,
    /// Decoded factor per byte value.
    lut: [f32; 256],
    /// Per edge of the graph: row index, or NONE.
    index: Vec<u32>,
    car: Vec<u8>,
    moto: Vec<u8>,
}

impl std::fmt::Debug for RoadSpeeds {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RoadSpeeds")
            .field("header", &self.header)
            .finish()
    }
}

impl RoadSpeeds {
    pub fn header(&self) -> &Header {
        &self.header
    }

    pub fn version(&self) -> &str {
        &self.header.version
    }

    pub fn rows(&self) -> usize {
        self.header.rows
    }

    /// Whether edge `e` has values of its own.
    #[inline]
    pub fn has(&self, e: EdgeId) -> bool {
        self.index.get(e as usize).is_some_and(|&r| r != NONE)
    }

    /// Car factor of edge `e` in `slot`, if measured.
    #[inline]
    pub fn car(&self, e: EdgeId, slot: Slot) -> Option<f32> {
        self.get(&self.car, e, slot)
    }

    /// Motorbike factor of edge `e` in `slot`, if measured for motorbikes.
    #[inline]
    pub fn moto(&self, e: EdgeId, slot: Slot) -> Option<f32> {
        self.get(&self.moto, e, slot)
    }

    #[inline]
    fn get(&self, table: &[u8], e: EdgeId, slot: Slot) -> Option<f32> {
        let row = *self.index.get(e as usize)?;
        if row == NONE {
            return None;
        }
        let v = table[row as usize * Slot::COUNT + slot.ordinal()];
        (v != 0).then(|| self.lut[v as usize])
    }

    /// Builds from per-edge factors (in memory; used by the builder and tests).
    pub fn from_rows(
        version: &str,
        graph: &Graph,
        rows: &BTreeMap<EdgeId, EdgeFactors>,
        sources: Vec<SourceInfo>,
    ) -> Self {
        let mut index = vec![NONE; graph.num_edges()];
        let mut car = Vec::with_capacity(rows.len() * Slot::COUNT);
        let mut moto = Vec::with_capacity(rows.len() * Slot::COUNT);
        for (i, (e, f)) in rows.iter().enumerate() {
            index[*e as usize] = i as u32;
            car.extend_from_slice(&f.car);
            moto.extend_from_slice(&f.moto);
        }
        RoadSpeeds {
            lut: lut(),
            header: Header {
                version: version.to_string(),
                graph_version: graph.version().to_string(),
                num_edges: graph.num_edges(),
                rows: rows.len(),
                slots: Slot::COUNT,
                min_factor: MIN_FACTOR,
                max_factor: MAX_FACTOR,
                sources,
            },
            index,
            car,
            moto,
        }
    }

    pub fn write(&self, path: &Path) -> Result<(), SpeedsError> {
        let mut edges: Vec<(u32, u32)> = self
            .index
            .iter()
            .enumerate()
            .filter(|(_, r)| **r != NONE)
            .map(|(e, r)| (*r, e as u32))
            .collect();
        edges.sort_unstable();
        let header =
            serde_json::to_vec(&self.header).map_err(|e| SpeedsError::Invalid(e.to_string()))?;
        let mut out = Vec::with_capacity(16 + header.len() + edges.len() * (4 + 2 * Slot::COUNT));
        out.extend_from_slice(MAGIC);
        out.extend_from_slice(&(header.len() as u32).to_le_bytes());
        out.extend_from_slice(&header);
        for (_, e) in &edges {
            out.extend_from_slice(&e.to_le_bytes());
        }
        out.extend_from_slice(&self.car);
        out.extend_from_slice(&self.moto);
        let tmp = path.with_extension("tmp");
        std::fs::write(&tmp, &out)?;
        std::fs::rename(&tmp, path)?;
        Ok(())
    }

    /// Reads a file and checks it belongs to `graph`.
    pub fn load(path: &Path, graph: &Graph) -> Result<Self, SpeedsError> {
        let bad = |m: &str| SpeedsError::Invalid(format!("{}: {m}", path.display()));
        let b = std::fs::read(path)?;
        if b.len() < 12 || &b[..8] != MAGIC {
            return Err(bad("not a road speeds file"));
        }
        let hl = u32::from_le_bytes(b[8..12].try_into().unwrap()) as usize;
        let hend = 12 + hl;
        let header: Header =
            serde_json::from_slice(b.get(12..hend).ok_or_else(|| bad("truncated header"))?)
                .map_err(|e| bad(&format!("header: {e}")))?;
        if header.graph_version != graph.version() || header.num_edges != graph.num_edges() {
            return Err(bad(&format!(
                "built for graph {} ({} edges), but the loaded graph is {} ({} edges); rebuild it with waypath-traffic build-speeds",
                header.graph_version,
                header.num_edges,
                graph.version(),
                graph.num_edges()
            )));
        }
        if header.slots != Slot::COUNT
            || header.min_factor != MIN_FACTOR
            || header.max_factor != MAX_FACTOR
        {
            return Err(bad("unsupported slots or factor encoding"));
        }
        let n = header.rows;
        let need = hend + n * 4 + 2 * n * Slot::COUNT;
        if b.len() != need {
            return Err(bad(&format!("size {} != expected {need}", b.len())));
        }
        let mut index = vec![NONE; graph.num_edges()];
        for i in 0..n {
            let o = hend + i * 4;
            let e = u32::from_le_bytes(b[o..o + 4].try_into().unwrap());
            if e as usize >= index.len() {
                return Err(bad("edge id out of range"));
            }
            index[e as usize] = i as u32;
        }
        let cs = hend + n * 4;
        let ms = cs + n * Slot::COUNT;
        Ok(RoadSpeeds {
            lut: lut(),
            car: b[cs..ms].to_vec(),
            moto: b[ms..ms + n * Slot::COUNT].to_vec(),
            header,
            index,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::travel_time::{SpeedBounds, SpeedConfig, TrafficMode, TravelTime};
    use waypath_core::search::{TimeSource, Weighting};
    use waypath_core::types::{RoadClass, ZoneType, ACCESS_ALL};
    use waypath_core::{DayType, GraphBuilder, LatLng, Mode, RoadSpec};

    fn graph(version: &str) -> Graph {
        let mut b = GraphBuilder::new();
        let a = b.add_node(LatLng::new(-6.2, 106.8));
        let c = b.add_node(LatLng::new(-6.2, 106.81));
        b.add_road(&RoadSpec {
            from: a,
            to: c,
            shape: vec![LatLng::new(-6.2, 106.8), LatLng::new(-6.2, 106.81)],
            road_class: RoadClass::Arterial,
            zone: ZoneType::MetroCore,
            access_fwd: ACCESS_ALL,
            access_bwd: ACCESS_ALL,
            car_kmh: 40,
            moto_kmh: 40,
            width_dm: 70,
            flags: 0,
        });
        b.finish(version).unwrap()
    }

    #[test]
    fn encoding_keeps_relative_precision() {
        for f in [0.05, 0.08, 0.1, 0.17, 0.5, 0.93, 1.0, 1.4, 2.5] {
            let d = decode(encode(f));
            assert!((d / f - 1.0).abs() < 0.008, "{f} -> {d}");
        }
        assert_eq!(decode(encode(9.0)), MAX_FACTOR);
        assert!((decode(encode(0.01)) - MIN_FACTOR).abs() < 1e-12);
    }

    #[test]
    fn roundtrip_lookup_and_priority() {
        let g = graph("g1");
        let slot = Slot::new(DayType::MonThu, 4).unwrap();
        let mut f = EdgeFactors::default();
        f.car[slot.ordinal()] = encode(0.5);
        let rows: BTreeMap<EdgeId, EdgeFactors> = [(1, f)].into_iter().collect();
        let rs = RoadSpeeds::from_rows("t1", &g, &rows, vec![]);
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("rs.bin");
        rs.write(&p).unwrap();
        let rs = RoadSpeeds::load(&p, &g).unwrap();
        assert!((rs.car(1, slot).unwrap() - 0.5).abs() < 0.004);
        assert_eq!(rs.car(0, slot), None);
        assert_eq!(rs.moto(1, slot), None);
        assert_eq!(rs.car(1, Slot::new(DayType::Sun, 4).unwrap()), None);

        // A different graph build is refused.
        assert!(RoadSpeeds::load(&p, &graph("g2")).is_err());

        // Weighting: road speed wins; motorbike derives from car; others fall back.
        let cfg = SpeedConfig::default();
        let w = |mode| TravelTime {
            mode,
            cfg: &cfg,
            bounds: SpeedBounds::from_graph(&g),
            traffic: TrafficMode::Slot {
                factors: None,
                roads: Some(&rs),
                slot,
            },
        };
        let rec = *g.edge(1);
        let free = rec.length_m / (40.0 / 3.6);
        let car = w(Mode::Car);
        assert!((car.edge_time(1, &rec) / (free * 2.0) - 1.0).abs() < 0.008);
        assert_eq!(car.time_source(1, &rec), TimeSource::RoadSpeed);
        let moto = w(Mode::Motorbike);
        assert!((moto.edge_time(1, &rec) / (free / 0.7) - 1.0).abs() < 0.008);
        assert_eq!(car.time_source(0, g.edge(0)), TimeSource::Fallback);
        assert_eq!(w(Mode::Walk).time_source(1, &rec), TimeSource::Constant);
    }
}
