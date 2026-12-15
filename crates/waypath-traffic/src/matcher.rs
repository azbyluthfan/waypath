//! Places provider segments on the graph.
//!
//! For one segment and one travel direction:
//!
//! 1. **Corridor.** Road geometries that lie entirely within `buffer_m` of the
//!    segment's line, plus the roads its two ends snap to. With OSM way ids
//!    from the provider, only those ways are used first; if that fails the
//!    match is retried on geometry alone.
//! 2. **Ends.** Candidates near the first and last point whose direction of
//!    travel agrees with the segment's heading there (this keeps the two
//!    carriageways of a divided road apart).
//! 3. **Path.** Shortest path by distance inside the corridor, obeying the
//!    mode's access, one-way and turn rules. Roads of another class than the
//!    provider's class hint cost `class_mismatch` times their length.
//! 4. **Checks.** Matched length within `[min_len_ratio, max_len_ratio]` of the
//!    segment's length (or within `len_slack_m` metres), else rejected. A second path that avoids the first one's
//!    roads and costs no more than `ambiguity` times as much (a toll road over
//!    an arterial, a service road beside a main road) makes the match
//!    low-confidence. With a class hint, a path mostly on a clearly different
//!    class (toll vs non-toll, or two classes apart) is rejected.

use crate::links::{Confidence, Link, Method, OsmIndex};
use crate::obs::{Dir, Observation, Vehicle};
use rayon::prelude::*;
use std::cell::RefCell;
use std::collections::{BTreeMap, HashMap, HashSet};
use waypath_core::geo::{haversine_m, lerp};
use waypath_core::graph::{EdgeId, EdgeRecord};
use waypath_core::search::{shortest_path, Endpoint, RoutePath, Weighting, Workspace};
use waypath_core::snap::SnapIndex;
use waypath_core::{Graph, LatLng, Mode, RoadClass};

#[derive(Clone, Debug)]
pub struct MatchConfig {
    /// Half-width of the corridor around the provider line.
    pub buffer_m: f64,
    /// Search radius for the segment's first and last point.
    pub end_radius_m: f64,
    /// Largest heading difference at the ends.
    pub heading_tol_deg: f64,
    pub min_len_ratio: f64,
    pub max_len_ratio: f64,
    /// Length differences up to this many metres pass whatever the ratio
    /// (short segments, where a few metres of offset is a large ratio).
    pub len_slack_m: f64,
    /// A second path within this cost ratio makes the match low-confidence.
    pub ambiguity: f64,
    /// Cost multiplier for roads not of the hinted class.
    pub class_mismatch: f64,
}

impl Default for MatchConfig {
    fn default() -> Self {
        MatchConfig {
            buffer_m: 20.0,
            end_radius_m: 25.0,
            heading_tol_deg: 50.0,
            min_len_ratio: 0.85,
            max_len_ratio: 1.2,
            len_slack_m: 5.0,
            ambiguity: 1.15,
            class_mismatch: 2.0,
        }
    }
}

/// One provider segment in one direction, ready to match.
#[derive(Clone, Debug)]
pub struct Segment {
    pub source: String,
    pub release: String,
    pub segment_id: String,
    /// `Forward` or `Backward` relative to the provider geometry.
    pub direction: Dir,
    /// Points in travel order.
    pub line: Vec<LatLng>,
    pub osm_way_ids: Vec<i64>,
    pub road_class: Option<RoadClass>,
    pub mode: Mode,
    /// Mixed-traffic data (no car-only rows): if no car match exists, match
    /// for motorbike (gangs closed to cars).
    pub motorbike_fallback: bool,
}

pub type SegKey = (String, String, String, Dir);

impl Segment {
    pub fn key(&self) -> SegKey {
        (
            self.source.clone(),
            self.release.clone(),
            self.segment_id.clone(),
            self.direction,
        )
    }
}

/// Distinct segments (one per direction) in a set of observations. A segment
/// is matched for motorbike only when every row of it is motorbike data;
/// otherwise for car.
pub fn segments(obs: &[Observation]) -> Vec<Segment> {
    let mut by: BTreeMap<SegKey, Segment> = BTreeMap::new();
    let mut car: HashSet<(String, String, String)> = HashSet::new();
    let mut car_only: HashSet<(String, String, String)> = HashSet::new();
    for o in obs {
        let k = (o.source.clone(), o.release.clone(), o.segment_id.clone());
        if o.vehicle != Vehicle::Motorbike {
            car.insert(k.clone());
        }
        if o.vehicle == Vehicle::Car {
            car_only.insert(k);
        }
    }
    for o in obs {
        for &d in o.direction.split() {
            let key = (o.source.clone(), o.release.clone(), o.segment_id.clone(), d);
            by.entry(key).or_insert_with(|| {
                let mut line = o.geometry.clone();
                if d == Dir::Backward {
                    line.reverse();
                }
                let k = (o.source.clone(), o.release.clone(), o.segment_id.clone());
                let is_car = car.contains(&k);
                Segment {
                    source: o.source.clone(),
                    release: o.release.clone(),
                    segment_id: o.segment_id.clone(),
                    direction: d,
                    line,
                    osm_way_ids: o.osm_way_ids.clone(),
                    road_class: o.road_class,
                    mode: if is_car { Mode::Car } else { Mode::Motorbike },
                    motorbike_fallback: is_car && !car_only.contains(&k),
                }
            });
        }
    }
    by.into_values().collect()
}

/// Why a segment could not be matched.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Unmatched {
    /// No road usable by the mode near the first or last point, heading
    /// included (often: the provider has the road two-way, OSM one-way).
    NoEndCandidates,
    /// No path between the ends inside the corridor.
    NoPathInCorridor,
    /// A path exists but its length differs too much from the segment's.
    LengthMismatch,
    /// The path runs mostly on roads of a clearly different class than the
    /// provider's hint (toll vs non-toll, or two or more classes apart).
    ClassMismatch,
}

impl Unmatched {
    pub fn as_str(self) -> &'static str {
        match self {
            Unmatched::NoEndCandidates => "no_end_candidates",
            Unmatched::NoPathInCorridor => "no_path_in_corridor",
            Unmatched::LengthMismatch => "length_mismatch",
            Unmatched::ClassMismatch => "class_mismatch",
        }
    }
}

/// Local planar projection in metres (fine for one segment).
struct Proj {
    lat0: f64,
    lng0: f64,
    kx: f64,
}

impl Proj {
    fn new(p: LatLng) -> Self {
        Proj {
            lat0: p.lat,
            lng0: p.lng,
            kx: 111_320.0 * p.lat.to_radians().cos(),
        }
    }
    fn xy(&self, p: LatLng) -> [f64; 2] {
        [
            (p.lng - self.lng0) * self.kx,
            (p.lat - self.lat0) * 110_574.0,
        ]
    }
}

fn seg_dist(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (x, y) = (a[0] + t * dx - p[0], a[1] + t * dy - p[1]);
    (x * x + y * y).sqrt()
}

fn dist_to_line(p: [f64; 2], line: &[[f64; 2]]) -> f64 {
    line.windows(2)
        .map(|w| seg_dist(p, w[0], w[1]))
        .fold(f64::INFINITY, f64::min)
}

/// Points along `pts` every `step` metres (both ends included).
fn sample(pts: &[LatLng], step: f64) -> Vec<LatLng> {
    let mut out = vec![pts[0]];
    for w in pts.windows(2) {
        let d = haversine_m(w[0], w[1]);
        let n = (d / step).ceil().max(1.0) as usize;
        for i in 1..=n {
            out.push(lerp(w[0], w[1], i as f64 / n as f64));
        }
    }
    out
}

fn bearing(a: LatLng, b: LatLng) -> f64 {
    let dx = (b.lng - a.lng) * a.lat.to_radians().cos();
    let dy = b.lat - a.lat;
    dx.atan2(dy).to_degrees()
}

fn angle_diff(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(360.0);
    d.min(360.0 - d)
}

/// Heading of a polyline at fraction `t` of its length.
fn heading_at(pts: &[LatLng], t: f64) -> f64 {
    let lens: Vec<f64> = pts.windows(2).map(|w| haversine_m(w[0], w[1])).collect();
    let total: f64 = lens.iter().sum();
    let target = t.clamp(0.0, 1.0) * total;
    let mut acc = 0.0;
    for (i, l) in lens.iter().enumerate() {
        if acc + l >= target && *l > 0.0 {
            return bearing(pts[i], pts[i + 1]);
        }
        acc += l;
    }
    bearing(pts[pts.len() - 2], pts[pts.len() - 1])
}

/// Heading of the line over its first (or last) `d` metres.
fn end_heading(line: &[LatLng], at_end: bool, d: f64) -> f64 {
    let pts: Vec<LatLng> = if at_end {
        line.iter().rev().copied().collect()
    } else {
        line.to_vec()
    };
    // The point exactly `d` metres back along the line (or its far end):
    // taking the next vertex instead would swing the heading round a corner
    // just before the end.
    let mut acc = 0.0;
    let mut far = pts[1];
    for w in pts.windows(2) {
        let l = haversine_m(w[0], w[1]);
        if acc + l >= d && l > 0.0 {
            far = lerp(w[0], w[1], (d - acc) / l);
            break;
        }
        far = w[1];
        acc += l;
    }
    let b = bearing(pts[0], far);
    if at_end {
        (b + 180.0).rem_euclid(360.0)
    } else {
        b
    }
}

struct Corridor<'a> {
    mode: Mode,
    allowed: &'a HashSet<u32>,
    class: Option<RoadClass>,
    mismatch: f64,
}

impl Weighting for Corridor<'_> {
    fn mode(&self) -> Mode {
        self.mode
    }
    fn edge_time(&self, _e: EdgeId, rec: &EdgeRecord) -> f32 {
        if !rec.allows(self.mode) || !self.allowed.contains(&rec.geom_id()) {
            return f32::INFINITY;
        }
        let m = match self.class {
            Some(c) if c != rec.road_class() => self.mismatch,
            _ => 1.0,
        };
        (rec.length_m as f64 * m) as f32
    }
    fn max_speed_mps(&self) -> f64 {
        1.0 // cost is metres, so the straight-line distance is a lower bound
    }
}

thread_local! {
    static WS: RefCell<Option<Workspace>> = const { RefCell::new(None) };
}

pub struct Matcher<'a> {
    pub graph: &'a Graph,
    pub snap: &'a SnapIndex,
    pub osm: &'a OsmIndex,
    pub cfg: MatchConfig,
}

/// A successful match before it is turned into links.
struct Found {
    path: RoutePath,
    confidence: Confidence,
}

impl Matcher<'_> {
    /// Matches one segment: with the provider's OSM ways first (if any), then
    /// by geometry alone; mixed-traffic segments that find no car match are
    /// retried for motorbike.
    pub fn match_segment(&self, seg: &Segment) -> Result<Vec<Link>, Unmatched> {
        match self.match_mode(seg) {
            Err(e) if seg.motorbike_fallback && e != Unmatched::LengthMismatch => {
                let mut s = seg.clone();
                s.mode = Mode::Motorbike;
                s.motorbike_fallback = false;
                self.match_mode(&s).map_err(|_| e)
            }
            r => r,
        }
    }

    /// Matches a bare line (no provider id, class or OSM hints) for `mode`:
    /// the path on our roads, with its confidence. Used for whole provider
    /// routes, cut into pieces by the caller.
    pub fn match_line(
        &self,
        line: &[LatLng],
        mode: Mode,
    ) -> Result<(RoutePath, Confidence), Unmatched> {
        self.match_line_from(line, mode, None)
    }

    /// As [`Matcher::match_line`], but starting on a given edge and position
    /// (where the previous piece of the same route ended), so consecutive
    /// pieces stay on the same road, e.g. on an elevated road rather than
    /// the one beneath it.
    pub fn match_line_from(
        &self,
        line: &[LatLng],
        mode: Mode,
        start: Option<(EdgeId, f64)>,
    ) -> Result<(RoutePath, Confidence), Unmatched> {
        if line.len() < 2 {
            return Err(Unmatched::NoEndCandidates);
        }
        let seg = Segment {
            source: String::new(),
            release: String::new(),
            segment_id: String::new(),
            direction: Dir::Forward,
            line: line.to_vec(),
            osm_way_ids: Vec::new(),
            road_class: None,
            mode,
            motorbike_fallback: false,
        };
        WS.with(|cell| {
            let mut slot = cell.borrow_mut();
            let ws = slot.get_or_insert_with(|| Workspace::new(self.graph.num_edges()));
            self.try_match_from(&seg, None, start, ws)
                .map(|f| (f.path, f.confidence))
        })
    }

    fn match_mode(&self, seg: &Segment) -> Result<Vec<Link>, Unmatched> {
        WS.with(|cell| {
            let mut slot = cell.borrow_mut();
            let ws = slot.get_or_insert_with(|| Workspace::new(self.graph.num_edges()));
            let ways: HashSet<i64> = seg.osm_way_ids.iter().copied().collect();
            let hinted = if ways.is_empty() {
                None
            } else {
                Some(self.try_match(seg, Some(&ways), ws))
            };
            let (found, method) = match hinted {
                Some(Ok(f)) => (f, Method::OsmHint),
                _ => (self.try_match(seg, None, ws)?, Method::Geometry),
            };
            Ok(self.links(seg, &found, method))
        })
    }

    fn line_length(line: &[LatLng]) -> f64 {
        line.windows(2).map(|w| haversine_m(w[0], w[1])).sum()
    }

    fn way_ok(&self, ways: Option<&HashSet<i64>>, g: u32) -> bool {
        ways.is_none_or(|w| w.contains(&self.osm.key(g).way_id))
    }

    /// Endpoint candidates at one end of the line.
    fn ends(
        &self,
        seg: &Segment,
        ways: Option<&HashSet<i64>>,
        at_end: bool,
        allowed: &mut HashSet<u32>,
    ) -> Endpoint {
        let line = &seg.line;
        let (p, other) = if at_end {
            (line[line.len() - 1], line[0])
        } else {
            (line[0], line[line.len() - 1])
        };
        let want = end_heading(line, at_end, 30.0);
        let mut edges = Vec::new();
        for s in self
            .snap
            .candidates(self.graph, p, seg.mode, self.cfg.end_radius_m)
        {
            // On a short segment the radius reaches the other end too; a
            // candidate belongs to the end it is nearer to.
            if !self.way_ok(ways, s.geom) || haversine_m(s.point, other) < s.dist_m {
                continue;
            }
            for (e, pos) in s.edges(self.graph, seg.mode) {
                let h = heading_at(&self.graph.edge_points(e), pos);
                if angle_diff(h, want) <= self.cfg.heading_tol_deg {
                    edges.push((e, pos));
                    allowed.insert(s.geom);
                }
            }
        }
        Endpoint {
            edges,
            offroad_s: 0.0,
            point: p,
        }
    }

    fn try_match(
        &self,
        seg: &Segment,
        ways: Option<&HashSet<i64>>,
        ws: &mut Workspace,
    ) -> Result<Found, Unmatched> {
        self.try_match_from(seg, ways, None, ws)
    }

    fn try_match_from(
        &self,
        seg: &Segment,
        ways: Option<&HashSet<i64>>,
        start: Option<(EdgeId, f64)>,
        ws: &mut Workspace,
    ) -> Result<Found, Unmatched> {
        let g = self.graph;
        let line = &seg.line;
        let proj = Proj::new(line[0]);
        let line_xy: Vec<[f64; 2]> = line.iter().map(|p| proj.xy(*p)).collect();
        let buffer = self.cfg.buffer_m;

        // Roads entirely inside the corridor.
        let mut near: HashSet<u32> = HashSet::new();
        for p in sample(line, buffer) {
            for s in self.snap.candidates(g, p, seg.mode, buffer) {
                if self.way_ok(ways, s.geom) {
                    near.insert(s.geom);
                }
            }
        }
        let mut allowed: HashSet<u32> = near
            .into_iter()
            .filter(|&gid| {
                let pts: Vec<LatLng> = g.geom_points(gid).iter().map(|c| c.to_latlng()).collect();
                sample(&pts, 10.0)
                    .iter()
                    .all(|p| dist_to_line(proj.xy(*p), &line_xy) <= buffer)
            })
            .collect();

        let src = match start {
            Some((e, pos)) if g.edge(e).allows(seg.mode) => {
                allowed.insert(g.edge(e).geom_id());
                Endpoint {
                    edges: vec![(e, pos)],
                    offroad_s: 0.0,
                    point: line[0],
                }
            }
            _ => self.ends(seg, ways, false, &mut allowed),
        };
        let dst = self.ends(seg, ways, true, &mut allowed);
        if src.edges.is_empty() || dst.edges.is_empty() {
            return Err(Unmatched::NoEndCandidates);
        }
        let w = Corridor {
            mode: seg.mode,
            allowed: &allowed,
            class: seg.road_class,
            mismatch: self.cfg.class_mismatch,
        };
        let none = HashMap::new();
        let path = shortest_path(g, &w, ws, &src, &dst, &none, None)
            .ok()
            .flatten()
            .ok_or(Unmatched::NoPathInCorridor)?;

        let length = path_length(g, &path);
        let line_len = Self::line_length(line);
        let ratio = length / line_len.max(1e-6);
        let close = length > 0.0 && (length - line_len).abs() <= self.cfg.len_slack_m;
        if !close && !(self.cfg.min_len_ratio..=self.cfg.max_len_ratio).contains(&ratio) {
            return Err(Unmatched::LengthMismatch);
        }

        if let Some(hint) = seg.road_class {
            if !class_compatible(g, &path, hint) {
                return Err(Unmatched::ClassMismatch);
            }
        }

        // Is there another path almost as good on other roads?
        let used: HashSet<u32> = path.edges.iter().map(|&e| g.edge(e).geom_id()).collect();
        let pen: HashMap<u32, f32> = used.iter().map(|&gid| (gid, 1000.0)).collect();
        let mut confidence = Confidence::High;
        if let Ok(Some(alt)) = shortest_path(g, &w, ws, &src, &dst, &pen, None) {
            let cost = |p: &RoutePath| -> f64 {
                p.pieces()
                    .map(|(e, a, b)| w.edge_time(e, g.edge(e)) as f64 * (b - a).max(0.0))
                    .sum()
            };
            let shared: f64 = alt
                .pieces()
                .filter(|(e, _, _)| used.contains(&g.edge(*e).geom_id()))
                .map(|(e, a, b)| g.edge(e).length_m as f64 * (b - a).max(0.0))
                .sum();
            let alt_len = path_length(g, &alt);
            let (c1, c2) = (cost(&path), cost(&alt));
            if c2.is_finite() && c2 <= c1 * self.cfg.ambiguity && shared < 0.5 * alt_len {
                confidence = Confidence::Low;
            }
        }
        Ok(Found { path, confidence })
    }

    fn links(&self, seg: &Segment, f: &Found, method: Method) -> Vec<Link> {
        let g = self.graph;
        let total = path_length(g, &f.path).max(1e-9);
        let mut out: Vec<Link> = Vec::new();
        let mut acc = 0.0;
        for (e, a, b) in f.path.pieces() {
            if b - a <= 1e-9 {
                continue;
            }
            let rec = g.edge(e);
            let gid = rec.geom_id();
            let rev = rec.geom_reversed();
            let (ga, gb) = if rev { (1.0 - b, 1.0 - a) } else { (a, b) };
            let (wf, wt) = self.osm.way_part(gid, ga, gb);
            let len = rec.length_m as f64 * (b - a);
            let (sf, st) = ((acc / total) as f32, ((acc + len) / total) as f32);
            acc += len;
            let way_id = self.osm.key(gid).way_id;
            // Merge with the previous piece when it continues on the same way.
            if let Some(last) = out.last_mut() {
                let joins = last.way_id == way_id
                    && last.way_forward == !rev
                    && if !rev {
                        (last.way_to - wf).abs() < 1e-5
                    } else {
                        (last.way_from - wt).abs() < 1e-5
                    };
                if joins {
                    if rev {
                        last.way_from = wf;
                    } else {
                        last.way_to = wt;
                    }
                    last.length_m += len as f32;
                    last.seg_to = st;
                    continue;
                }
            }
            out.push(Link {
                source: seg.source.clone(),
                release: seg.release.clone(),
                segment_id: seg.segment_id.clone(),
                direction: seg.direction,
                seq: out.len() as u32,
                way_id,
                way_from: wf,
                way_to: wt,
                way_forward: !rev,
                length_m: len as f32,
                seg_from: sf,
                seg_to: st,
                confidence: f.confidence,
                method,
                mode: seg.mode,
                graph_version: g.version().to_string(),
            });
        }
        out
    }
}

/// Whether the road class carrying most of the path's length is compatible
/// with the provider's hint: toll only with toll, others within one class
/// (provider and OSM classifications rarely agree exactly).
fn class_compatible(g: &Graph, p: &RoutePath, hint: RoadClass) -> bool {
    let mut by = [0.0f64; RoadClass::COUNT];
    for (e, a, b) in p.pieces() {
        let r = g.edge(e);
        by[r.road_class() as usize] += r.length_m as f64 * (b - a).max(0.0);
    }
    let main = RoadClass::ALL
        .iter()
        .copied()
        .max_by(|x, y| by[*x as usize].total_cmp(&by[*y as usize]))
        .unwrap_or(hint);
    if (main == RoadClass::Toll) != (hint == RoadClass::Toll) {
        return false;
    }
    (main as i32 - hint as i32).abs() <= 1
}

fn path_length(g: &Graph, p: &RoutePath) -> f64 {
    p.pieces()
        .map(|(e, a, b)| g.edge(e).length_m as f64 * (b - a).max(0.0))
        .sum()
}

/// Outcome of matching a set of observations on one graph.
#[derive(Debug, Default)]
pub struct MatchReport {
    pub segments: usize,
    /// Kept from a previous link table because they still resolve.
    pub reused: usize,
    /// Manual links that no longer resolve (need a person to look).
    pub manual_lost: Vec<SegKey>,
    pub matched_high: usize,
    pub matched_low: usize,
    pub by_method: BTreeMap<&'static str, usize>,
    pub unmatched: Vec<(SegKey, Unmatched)>,
}

/// (segment, links and whether they were reused, manual link lost).
type SegResult = (SegKey, Result<(Vec<Link>, bool), Unmatched>, bool);

/// Matches every segment of `obs`. Segments whose links in `previous` still
/// resolve on this graph keep them (manual links always win); the rest are
/// matched afresh, in parallel.
pub fn match_all(m: &Matcher, obs: &[Observation], previous: &[Link]) -> (Vec<Link>, MatchReport) {
    let segs = segments(obs);
    let mut prev: HashMap<SegKey, Vec<&Link>> = HashMap::new();
    for l in previous {
        prev.entry(l.key()).or_default().push(l);
    }
    let mut rep = MatchReport {
        segments: segs.len(),
        ..Default::default()
    };
    let results: Vec<SegResult> = segs
        .par_iter()
        .map(|s| {
            let key = s.key();
            if let Some(old) = prev.get(&key) {
                let manual = old.iter().any(|l| l.method == Method::Manual);
                let resolves = old.iter().all(|l| m.osm.resolve(m.graph, l).is_some());
                if resolves {
                    let mut v: Vec<Link> = old.iter().map(|l| (*l).clone()).collect();
                    v.sort_by_key(|l| l.seq);
                    return (key, Ok((v, true)), false);
                }
                if manual {
                    return (key, Err(Unmatched::NoPathInCorridor), true);
                }
            }
            (key, m.match_segment(s).map(|v| (v, false)), false)
        })
        .collect();
    let mut links = Vec::new();
    for (key, r, manual_lost) in results {
        if manual_lost {
            rep.manual_lost.push(key);
            continue;
        }
        match r {
            Ok((v, reused)) => {
                if reused {
                    rep.reused += 1;
                } else {
                    match v.first().map(|l| l.confidence) {
                        Some(Confidence::Low) => rep.matched_low += 1,
                        _ => rep.matched_high += 1,
                    }
                }
                if let Some(l) = v.first() {
                    *rep.by_method.entry(l.method.as_str()).or_default() += 1;
                }
                links.extend(v);
            }
            Err(u) => rep.unmatched.push((key, u)),
        }
    }
    (links, rep)
}
