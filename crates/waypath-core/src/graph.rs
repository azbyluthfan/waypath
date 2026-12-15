//! Routing graph: a directed edge graph stored as flat arrays, memory-mapped at
//! runtime.
//!
//! Each road segment between two intersections has one shared geometry and up
//! to two directed edges (forward and backward). Every directed edge has its
//! own access mask, so one-way rules can differ per mode (for example a
//! one-way street that allows bicycles in both directions).
//!
//! File layout (`graph_<ver>.bin`): a fixed [`Header`] followed by sections,
//! each 8-byte aligned. See `docs/design/graph-format.md`.

use crate::geo::{haversine_m, lerp, LatLng};
use crate::types::{AccessMask, Mode, RoadClass, ZoneType};
use crate::CoreError;
use bytemuck::{Pod, Zeroable};
use std::fs::File;
use std::io::Write;
use std::ops::Range;
use std::path::Path;

pub type NodeId = u32;
pub type EdgeId = u32;
pub type GeomId = u32;
pub const NONE: u32 = u32::MAX;

const MAGIC: [u8; 8] = *b"WAYPATH\0";
const FORMAT_VERSION: u32 = 1;
const GEOM_REVERSED: u32 = 1 << 31;

/// Edge flag: car speed was reduced because the road is narrow.
pub const FLAG_NARROW: u8 = 1 << 0;
/// Edge flag: width came from an explicit OSM tag rather than a class default.
pub const FLAG_WIDTH_TAGGED: u8 = 1 << 1;

/// Coordinate in 1e-7 degrees (about 1 cm).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Pod, Zeroable)]
pub struct Coord {
    pub lat_e7: i32,
    pub lng_e7: i32,
}

impl Coord {
    pub fn from_latlng(p: LatLng) -> Self {
        Coord {
            lat_e7: (p.lat * 1e7).round() as i32,
            lng_e7: (p.lng * 1e7).round() as i32,
        }
    }
    #[inline]
    pub fn to_latlng(self) -> LatLng {
        LatLng::new(self.lat_e7 as f64 * 1e-7, self.lng_e7 as f64 * 1e-7)
    }
}

/// One directed edge. 28 bytes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Pod, Zeroable)]
pub struct EdgeRecord {
    pub tail: NodeId,
    pub head: NodeId,
    pub length_m: f32,
    /// Geometry id; the high bit marks that the geometry runs against this edge.
    pub geom: u32,
    /// Opposite-direction edge of the same segment, or [`NONE`].
    pub twin: EdgeId,
    pub road_class: u8,
    pub zone: u8,
    /// Modes allowed to traverse in this direction.
    pub access: AccessMask,
    pub flags: u8,
    /// Free-flow car speed (km/h), already reduced for narrow roads.
    pub car_kmh: u8,
    /// Free-flow motorbike speed (km/h).
    pub moto_kmh: u8,
    /// Estimated usable width in decimetres (0 = unknown).
    pub width_dm: u16,
}

impl EdgeRecord {
    #[inline]
    pub fn allows(&self, mode: Mode) -> bool {
        self.access & mode.bit() != 0
    }
    #[inline]
    pub fn geom_id(&self) -> GeomId {
        self.geom & !GEOM_REVERSED
    }
    #[inline]
    pub fn geom_reversed(&self) -> bool {
        self.geom & GEOM_REVERSED != 0
    }
    pub fn road_class(&self) -> RoadClass {
        RoadClass::from_u8(self.road_class).unwrap_or(RoadClass::Minor)
    }
    pub fn zone(&self) -> ZoneType {
        ZoneType::from_u8(self.zone).unwrap_or(ZoneType::Rural)
    }
}

/// A banned turn from the owning edge to `to_edge`, for the modes in `modes`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Pod, Zeroable)]
pub struct TurnBan {
    pub to_edge: EdgeId,
    pub modes: AccessMask,
    pub _pad: [u8; 3],
}

const SECTIONS: usize = 9;
const S_COORDS: usize = 0;
const S_FIRST_OUT: usize = 1;
const S_EDGES: usize = 2;
const S_FIRST_IN: usize = 3;
const S_IN_EDGES: usize = 4;
const S_GEOM_FIRST: usize = 5;
const S_SHAPE: usize = 6;
const S_BAN_FIRST: usize = 7;
const S_BANS: usize = 8;

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
struct Header {
    magic: [u8; 8],
    format: u32,
    num_nodes: u32,
    num_edges: u32,
    num_geoms: u32,
    num_shape: u32,
    num_bans: u32,
    /// min_lat, min_lng, max_lat, max_lng
    bbox: [f64; 4],
    version: [u8; 64],
    /// (byte offset, byte length) per section.
    sections: [[u64; 2]; SECTIONS],
}

enum Backing {
    Mmap(memmap2::Mmap),
    Owned(Vec<u64>),
}

impl Backing {
    fn bytes(&self) -> &[u8] {
        match self {
            Backing::Mmap(m) => m,
            Backing::Owned(v) => bytemuck::cast_slice(v),
        }
    }
}

/// Bounding box of the graph, used as the coverage check.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BBox {
    pub min: LatLng,
    pub max: LatLng,
}

impl BBox {
    pub fn contains(&self, p: LatLng) -> bool {
        (self.min.lat..=self.max.lat).contains(&p.lat)
            && (self.min.lng..=self.max.lng).contains(&p.lng)
    }
}

/// The routing graph. Cheap to share behind an `Arc`.
pub struct Graph {
    backing: Backing,
    header: Header,
    /// For each geometry: [forward edge, backward edge] (either may be NONE).
    geom_edges: Vec<[EdgeId; 2]>,
}

impl std::fmt::Debug for Graph {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Graph")
            .field("version", &self.version())
            .field("nodes", &self.num_nodes())
            .field("edges", &self.num_edges())
            .finish()
    }
}

impl Graph {
    /// Memory-map a graph file.
    pub fn open(path: impl AsRef<Path>) -> Result<Self, CoreError> {
        let file = File::open(path.as_ref())?;
        // SAFETY: the file is treated as read-only; callers must not modify it
        // while it is mapped (graph files are immutable, versioned artefacts).
        let mmap = unsafe { memmap2::Mmap::map(&file)? };
        Self::from_backing(Backing::Mmap(mmap))
    }

    fn from_backing(backing: Backing) -> Result<Self, CoreError> {
        let bytes = backing.bytes();
        let hsize = std::mem::size_of::<Header>();
        if bytes.len() < hsize {
            return Err(CoreError::InvalidGraph("file shorter than header".into()));
        }
        let header: Header = bytemuck::pod_read_unaligned(&bytes[..hsize]);
        if header.magic != MAGIC {
            return Err(CoreError::InvalidGraph("bad magic".into()));
        }
        if header.format != FORMAT_VERSION {
            return Err(CoreError::InvalidGraph(format!(
                "format {} not supported (expected {FORMAT_VERSION})",
                header.format
            )));
        }
        for (i, [off, len]) in header.sections.iter().enumerate() {
            if off % 8 != 0
                || off
                    .checked_add(*len)
                    .is_none_or(|end| end > bytes.len() as u64)
            {
                return Err(CoreError::InvalidGraph(format!("section {i} out of range")));
            }
        }
        let mut g = Graph {
            backing,
            header,
            geom_edges: Vec::new(),
        };
        g.validate()?;
        let mut geom_edges = vec![[NONE, NONE]; g.header.num_geoms as usize];
        for (e, rec) in g.edges().iter().enumerate() {
            geom_edges[rec.geom_id() as usize][rec.geom_reversed() as usize] = e as EdgeId;
        }
        g.geom_edges = geom_edges;
        Ok(g)
    }

    fn section<T: Pod>(&self, idx: usize) -> &[T] {
        let [off, len] = self.header.sections[idx];
        bytemuck::cast_slice(&self.backing.bytes()[off as usize..(off + len) as usize])
    }

    fn validate(&self) -> Result<(), CoreError> {
        let h = &self.header;
        let bad = |m: &str| Err(CoreError::InvalidGraph(m.to_string()));
        let (n, m, ng) = (
            h.num_nodes as usize,
            h.num_edges as usize,
            h.num_geoms as usize,
        );
        if self.coords().len() != n
            || self.edges().len() != m
            || self.first_out().len() != n + 1
            || self.first_in().len() != n + 1
            || self.in_edge_list().len() != m
            || self.geom_first().len() != ng + 1
            || self.shape().len() != h.num_shape as usize
            || self.ban_first().len() != m + 1
            || self.bans().len() != h.num_bans as usize
        {
            return bad("section sizes do not match header");
        }
        let csr_ok = |first: &[u32], total: usize| {
            first.first() == Some(&0)
                && first.last().map(|&x| x as usize) == Some(total)
                && first.windows(2).all(|w| w[0] <= w[1])
        };
        if !csr_ok(self.first_out(), m)
            || !csr_ok(self.first_in(), m)
            || !csr_ok(self.geom_first(), h.num_shape as usize)
            || !csr_ok(self.ban_first(), h.num_bans as usize)
        {
            return bad("corrupt offset arrays");
        }
        for (e, r) in self.edges().iter().enumerate() {
            let out = self.out_edges(r.tail);
            if r.tail as usize >= n
                || r.head as usize >= n
                || !out.contains(&(e as u32))
                || r.geom_id() as usize >= ng
                || (r.twin != NONE && r.twin as usize >= m)
                || !(r.length_m.is_finite() && r.length_m >= 0.0)
            {
                return bad(&format!("edge {e} invalid"));
            }
            let g = self.geom_first();
            if g[r.geom_id() as usize + 1] - g[r.geom_id() as usize] < 2 {
                return bad(&format!("geometry of edge {e} has fewer than 2 points"));
            }
        }
        if self.in_edge_list().iter().any(|&e| e as usize >= m)
            || self.bans().iter().any(|b| b.to_edge as usize >= m)
        {
            return bad("edge reference out of range");
        }
        Ok(())
    }

    fn coords(&self) -> &[Coord] {
        self.section(S_COORDS)
    }
    fn first_out(&self) -> &[u32] {
        self.section(S_FIRST_OUT)
    }
    /// All directed edges, sorted by tail node.
    pub fn edges(&self) -> &[EdgeRecord] {
        self.section(S_EDGES)
    }
    fn first_in(&self) -> &[u32] {
        self.section(S_FIRST_IN)
    }
    fn in_edge_list(&self) -> &[u32] {
        self.section(S_IN_EDGES)
    }
    fn geom_first(&self) -> &[u32] {
        self.section(S_GEOM_FIRST)
    }
    fn shape(&self) -> &[Coord] {
        self.section(S_SHAPE)
    }
    fn ban_first(&self) -> &[u32] {
        self.section(S_BAN_FIRST)
    }
    fn bans(&self) -> &[TurnBan] {
        self.section(S_BANS)
    }

    pub fn num_nodes(&self) -> usize {
        self.header.num_nodes as usize
    }
    pub fn num_edges(&self) -> usize {
        self.header.num_edges as usize
    }
    pub fn num_geoms(&self) -> usize {
        self.header.num_geoms as usize
    }
    pub fn num_turn_bans(&self) -> usize {
        self.header.num_bans as usize
    }

    pub fn version(&self) -> &str {
        let v = &self.header.version;
        let end = v.iter().position(|&b| b == 0).unwrap_or(v.len());
        std::str::from_utf8(&v[..end]).unwrap_or("")
    }

    pub fn bbox(&self) -> BBox {
        let b = self.header.bbox;
        BBox {
            min: LatLng::new(b[0], b[1]),
            max: LatLng::new(b[2], b[3]),
        }
    }

    #[inline]
    pub fn node(&self, n: NodeId) -> LatLng {
        self.coords()[n as usize].to_latlng()
    }

    #[inline]
    pub fn edge(&self, e: EdgeId) -> &EdgeRecord {
        &self.edges()[e as usize]
    }

    /// Outgoing edges of a node (edge ids are contiguous).
    #[inline]
    pub fn out_edges(&self, n: NodeId) -> Range<EdgeId> {
        let f = self.first_out();
        f[n as usize]..f[n as usize + 1]
    }

    /// Incoming edges of a node (the reverse adjacency).
    #[inline]
    pub fn in_edges(&self, n: NodeId) -> &[EdgeId] {
        let f = self.first_in();
        &self.in_edge_list()[f[n as usize] as usize..f[n as usize + 1] as usize]
    }

    /// Directed edges of a geometry: [forward, backward], NONE if absent.
    #[inline]
    pub fn geom_edges(&self, g: GeomId) -> [EdgeId; 2] {
        self.geom_edges[g as usize]
    }

    /// Raw points of a geometry, in digitisation order.
    pub fn geom_points(&self, g: GeomId) -> &[Coord] {
        let f = self.geom_first();
        &self.shape()[f[g as usize] as usize..f[g as usize + 1] as usize]
    }

    /// Points of an edge in its direction of travel.
    pub fn edge_points(&self, e: EdgeId) -> Vec<LatLng> {
        let r = self.edge(e);
        let mut pts: Vec<LatLng> = self
            .geom_points(r.geom_id())
            .iter()
            .map(|c| c.to_latlng())
            .collect();
        if r.geom_reversed() {
            pts.reverse();
        }
        pts
    }

    /// Points of the part of edge `e` between fractional positions `a <= b`
    /// (fractions of length, in the edge's direction).
    pub fn edge_sub_points(&self, e: EdgeId, a: f64, b: f64) -> Vec<LatLng> {
        let pts = self.edge_points(e);
        sub_polyline(&pts, a, b)
    }

    /// Point at fractional position along edge `e`.
    pub fn point_on_edge(&self, e: EdgeId, pos: f64) -> LatLng {
        let pts = self.edge_points(e);
        sub_polyline(&pts, pos, pos)[0]
    }

    /// Whether `mode` may turn from edge `from` into edge `to` (where
    /// `head(from) == tail(to)`). Turn restrictions apply to car and motorbike;
    /// U-turns onto the twin edge are allowed for motorized modes only at dead ends.
    pub fn turn_allowed(&self, from: EdgeId, to: EdgeId, mode: Mode) -> bool {
        if !mode.is_motorized() {
            return true;
        }
        let f = self.ban_first();
        let bans = &self.bans()[f[from as usize] as usize..f[from as usize + 1] as usize];
        if bans
            .iter()
            .any(|b| b.to_edge == to && b.modes & mode.bit() != 0)
        {
            return false;
        }
        let rec = self.edge(from);
        if rec.twin == to {
            // Dead end: no other way out for this mode.
            return !self
                .out_edges(rec.head)
                .any(|o| o != to && self.edge(o).allows(mode));
        }
        true
    }

    /// Raw bytes of the graph file.
    pub fn as_bytes(&self) -> &[u8] {
        self.backing.bytes()
    }

    pub fn write_to(&self, path: impl AsRef<Path>) -> Result<(), CoreError> {
        let tmp = path.as_ref().with_extension("bin.tmp");
        {
            let mut f = File::create(&tmp)?;
            f.write_all(self.as_bytes())?;
            f.sync_all()?;
        }
        std::fs::rename(tmp, path)?;
        Ok(())
    }
}

/// Sub-polyline between fractions `a <= b` of the total length.
pub fn sub_polyline(pts: &[LatLng], a: f64, b: f64) -> Vec<LatLng> {
    let (a, b) = (a.clamp(0.0, 1.0), b.clamp(0.0, 1.0));
    let seg: Vec<f64> = pts.windows(2).map(|w| haversine_m(w[0], w[1])).collect();
    let total: f64 = seg.iter().sum();
    if total <= 0.0 || pts.len() < 2 {
        return vec![pts[0]];
    }
    let point_at = |d: f64| -> (usize, LatLng) {
        let mut acc = 0.0;
        for (i, &l) in seg.iter().enumerate() {
            if acc + l >= d || i == seg.len() - 1 {
                let t = if l > 0.0 {
                    ((d - acc) / l).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                return (i, lerp(pts[i], pts[i + 1], t));
            }
            acc += l;
        }
        unreachable!()
    };
    let (ia, pa) = point_at(a * total);
    let (ib, pb) = point_at(b * total);
    let mut out = vec![pa];
    out.extend_from_slice(&pts[ia + 1..=ib]);
    out.push(pb);
    out.dedup();
    out
}

/// Input for one road segment between two graph nodes.
#[derive(Clone, Debug)]
pub struct RoadSpec {
    pub from: NodeId,
    pub to: NodeId,
    /// Full geometry including both end nodes.
    pub shape: Vec<LatLng>,
    pub road_class: RoadClass,
    pub zone: ZoneType,
    /// Modes allowed from `from` to `to`.
    pub access_fwd: AccessMask,
    /// Modes allowed from `to` to `from`.
    pub access_bwd: AccessMask,
    pub car_kmh: u8,
    pub moto_kmh: u8,
    pub width_dm: u16,
    pub flags: u8,
}

/// In-memory builder used by `waypath-builder` and by tests.
#[derive(Default)]
pub struct GraphBuilder {
    nodes: Vec<Coord>,
    geoms: Vec<Vec<Coord>>,
    edges: Vec<EdgeRecord>,
    bans: Vec<(EdgeId, EdgeId, AccessMask)>,
}

impl GraphBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_node(&mut self, p: LatLng) -> NodeId {
        self.nodes.push(Coord::from_latlng(p));
        (self.nodes.len() - 1) as NodeId
    }

    pub fn num_nodes(&self) -> usize {
        self.nodes.len()
    }

    /// Adds a road; returns provisional ids of the (forward, backward) directed
    /// edges. Provisional ids are only meaningful for [`Self::add_turn_ban`].
    pub fn add_road(&mut self, s: &RoadSpec) -> (Option<EdgeId>, Option<EdgeId>) {
        if s.access_fwd == 0 && s.access_bwd == 0 || s.shape.len() < 2 {
            return (None, None);
        }
        let length: f64 = s.shape.windows(2).map(|w| haversine_m(w[0], w[1])).sum();
        let g = self.geoms.len() as u32;
        self.geoms
            .push(s.shape.iter().map(|&p| Coord::from_latlng(p)).collect());
        let base = EdgeRecord {
            length_m: length as f32,
            twin: NONE,
            road_class: s.road_class as u8,
            zone: s.zone as u8,
            flags: s.flags,
            car_kmh: s.car_kmh,
            moto_kmh: s.moto_kmh,
            width_dm: s.width_dm,
            ..Default::default()
        };
        let mut push = |tail, head, access, geom| {
            self.edges.push(EdgeRecord {
                tail,
                head,
                access,
                geom,
                ..base
            });
            (self.edges.len() - 1) as EdgeId
        };
        let f = (s.access_fwd != 0).then(|| push(s.from, s.to, s.access_fwd, g));
        let b = (s.access_bwd != 0).then(|| push(s.to, s.from, s.access_bwd, g | GEOM_REVERSED));
        if let (Some(f), Some(b)) = (f, b) {
            self.edges[f as usize].twin = b;
            self.edges[b as usize].twin = f;
        }
        (f, b)
    }

    /// Bans the turn `from -> to` (provisional ids) for `modes`.
    pub fn add_turn_ban(&mut self, from: EdgeId, to: EdgeId, modes: AccessMask) {
        self.bans.push((from, to, modes));
    }

    /// Edges added so far, indexed by provisional id.
    pub fn provisional_edges(&self) -> &[EdgeRecord] {
        &self.edges
    }

    /// Sorts edges, builds the offset arrays and serialises the graph.
    pub fn finish(self, version: &str) -> Result<Graph, CoreError> {
        let GraphBuilder {
            nodes,
            geoms,
            edges,
            bans,
        } = self;
        let n = nodes.len();
        let m = edges.len();
        if n >= NONE as usize || m >= NONE as usize || geoms.len() >= GEOM_REVERSED as usize {
            return Err(CoreError::InvalidGraph("graph too large".into()));
        }

        // Sort edges by tail; build old -> new id map.
        let mut order: Vec<u32> = (0..m as u32).collect();
        order.sort_by_key(|&e| (edges[e as usize].tail, e));
        let mut new_id = vec![0u32; m];
        for (new, &old) in order.iter().enumerate() {
            new_id[old as usize] = new as u32;
        }
        let sorted: Vec<EdgeRecord> = order
            .iter()
            .map(|&old| {
                let mut r = edges[old as usize];
                if r.twin != NONE {
                    r.twin = new_id[r.twin as usize];
                }
                r
            })
            .collect();

        let mut first_out = vec![0u32; n + 1];
        let mut first_in = vec![0u32; n + 1];
        for r in &sorted {
            first_out[r.tail as usize + 1] += 1;
            first_in[r.head as usize + 1] += 1;
        }
        for i in 0..n {
            first_out[i + 1] += first_out[i];
            first_in[i + 1] += first_in[i];
        }
        let mut in_edges = vec![0u32; m];
        let mut fill = first_in.clone();
        for (e, r) in sorted.iter().enumerate() {
            in_edges[fill[r.head as usize] as usize] = e as u32;
            fill[r.head as usize] += 1;
        }

        let mut geom_first = Vec::with_capacity(geoms.len() + 1);
        let mut shape = Vec::new();
        geom_first.push(0u32);
        for g in &geoms {
            shape.extend_from_slice(g);
            geom_first.push(shape.len() as u32);
        }

        let mut remapped: Vec<(u32, TurnBan)> = bans
            .iter()
            .map(|&(f, t, modes)| {
                (
                    new_id[f as usize],
                    TurnBan {
                        to_edge: new_id[t as usize],
                        modes,
                        _pad: [0; 3],
                    },
                )
            })
            .collect();
        remapped.sort_by_key(|(f, b)| (*f, b.to_edge));
        remapped.dedup_by(|a, b| {
            if a.0 == b.0 && a.1.to_edge == b.1.to_edge {
                b.1.modes |= a.1.modes;
                true
            } else {
                false
            }
        });
        let mut ban_first = vec![0u32; m + 1];
        for (f, _) in &remapped {
            ban_first[*f as usize + 1] += 1;
        }
        for i in 0..m {
            ban_first[i + 1] += ban_first[i];
        }
        let ban_list: Vec<TurnBan> = remapped.into_iter().map(|(_, b)| b).collect();

        let mut bbox = [
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        ];
        for c in &shape {
            let p = c.to_latlng();
            bbox = [
                bbox[0].min(p.lat),
                bbox[1].min(p.lng),
                bbox[2].max(p.lat),
                bbox[3].max(p.lng),
            ];
        }
        if shape.is_empty() {
            bbox = [0.0; 4];
        }

        let mut ver = [0u8; 64];
        let vb = version.as_bytes();
        if vb.len() > 63 {
            return Err(CoreError::InvalidGraph(
                "version string longer than 63 bytes".into(),
            ));
        }
        ver[..vb.len()].copy_from_slice(vb);

        let mut header = Header {
            magic: MAGIC,
            format: FORMAT_VERSION,
            num_nodes: n as u32,
            num_edges: m as u32,
            num_geoms: geoms.len() as u32,
            num_shape: shape.len() as u32,
            num_bans: ban_list.len() as u32,
            bbox,
            version: ver,
            sections: [[0; 2]; SECTIONS],
        };

        let parts: [&[u8]; SECTIONS] = [
            bytemuck::cast_slice(&nodes),
            bytemuck::cast_slice(&first_out),
            bytemuck::cast_slice(&sorted),
            bytemuck::cast_slice(&first_in),
            bytemuck::cast_slice(&in_edges),
            bytemuck::cast_slice(&geom_first),
            bytemuck::cast_slice(&shape),
            bytemuck::cast_slice(&ban_first),
            bytemuck::cast_slice(&ban_list),
        ];
        let align = |x: usize| x.div_ceil(8) * 8;
        let mut off = align(std::mem::size_of::<Header>());
        for (i, p) in parts.iter().enumerate() {
            header.sections[i] = [off as u64, p.len() as u64];
            off = align(off + p.len());
        }
        let mut words = vec![0u64; off / 8];
        {
            let buf: &mut [u8] = bytemuck::cast_slice_mut(&mut words);
            buf[..std::mem::size_of::<Header>()].copy_from_slice(bytemuck::bytes_of(&header));
            for (i, p) in parts.iter().enumerate() {
                let o = header.sections[i][0] as usize;
                buf[o..o + p.len()].copy_from_slice(p);
            }
        }
        Graph::from_backing(Backing::Owned(words))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::ACCESS_ALL;

    fn road(from: u32, to: u32, a: LatLng, b: LatLng, fwd: u8, bwd: u8) -> RoadSpec {
        RoadSpec {
            from,
            to,
            shape: vec![a, b],
            road_class: RoadClass::Local,
            zone: ZoneType::Rural,
            access_fwd: fwd,
            access_bwd: bwd,
            car_kmh: 30,
            moto_kmh: 30,
            width_dm: 50,
            flags: 0,
        }
    }

    #[test]
    fn build_roundtrip_and_mmap() {
        let mut b = GraphBuilder::new();
        let p = [
            LatLng::new(-6.2, 106.8),
            LatLng::new(-6.2, 106.81),
            LatLng::new(-6.21, 106.81),
        ];
        let n: Vec<_> = p.iter().map(|&x| b.add_node(x)).collect();
        let (f0, b0) = b.add_road(&road(n[0], n[1], p[0], p[1], ACCESS_ALL, ACCESS_ALL));
        let (f1, _) = b.add_road(&road(n[1], n[2], p[1], p[2], ACCESS_ALL, Mode::Walk.bit()));
        b.add_turn_ban(f0.unwrap(), f1.unwrap(), Mode::Car.bit());
        let g = b.finish("test-1").unwrap();
        assert_eq!(g.num_nodes(), 3);
        assert_eq!(g.num_edges(), 4);
        assert_eq!(g.version(), "test-1");

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("g.bin");
        g.write_to(&path).unwrap();
        let g2 = Graph::open(&path).unwrap();
        assert_eq!(g2.as_bytes(), g.as_bytes());

        // Find the remapped ids through topology.
        let e01 = g2.out_edges(0).find(|&e| g2.edge(e).head == 1).unwrap();
        let e12 = g2.out_edges(1).find(|&e| g2.edge(e).head == 2).unwrap();
        assert!(!g2.turn_allowed(e01, e12, Mode::Car));
        assert!(g2.turn_allowed(e01, e12, Mode::Motorbike));
        assert_eq!(
            g2.edge(e01).twin,
            g2.out_edges(1).find(|&e| g2.edge(e).head == 0).unwrap()
        );
        let back = g2.out_edges(2).next().unwrap();
        assert!(g2.edge(back).allows(Mode::Walk) && !g2.edge(back).allows(Mode::Car));
        assert_eq!(g2.in_edges(1).len(), 2);
        let _ = b0;
        let pts = g2.edge_points(back);
        assert_eq!(pts[0], g2.node(2));
    }

    #[test]
    fn sub_polyline_cuts() {
        let pts = vec![
            LatLng::new(0.0, 0.0),
            LatLng::new(0.0, 1.0),
            LatLng::new(0.0, 2.0),
        ];
        let s = sub_polyline(&pts, 0.25, 0.75);
        assert_eq!(s.len(), 3);
        assert!((s[0].lng - 0.5).abs() < 1e-9 && (s[2].lng - 1.5).abs() < 1e-9);
        assert_eq!(sub_polyline(&pts, 0.5, 0.5).len(), 1);
    }
}
