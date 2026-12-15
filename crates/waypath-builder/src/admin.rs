//! Zones derived from OSM administrative boundaries.
//!
//! Reads `boundary=administrative` relations at one admin level (5 =
//! kabupaten/kota in Indonesia), assembles their member ways into polygons,
//! gives each area a zone type from [`ZoneRules`], and writes the zones
//! GeoParquet that `build --zones` reads.
//!
//! Areas are matched by a key: `kota:<base>` or `kabupaten:<base>`, lower
//! case, with the "Kota", "Kabupaten", "Kota Administrasi" etc. prefix
//! removed. For example "Kota Administrasi Jakarta Pusat" is
//! `kota:jakarta pusat` and "Kabupaten Bogor" is `kabupaten:bogor`.
//!
//! Most OSM `name` tags in Java have no prefix ("Blitar" is both a kota and a
//! kabupaten), so the key comes from the first tag that says which it is; see
//! [`area_key_from_tags`].

use crate::geoparquet::{geo_metadata, GEO_KEY};
use anyhow::{Context, Result};
use arrow::array::{ArrayRef, BinaryBuilder, Int32Builder, Int64Builder, StringBuilder};
use arrow::datatypes::{DataType, Field, Schema};
use arrow::record_batch::RecordBatch;
use geo::{BoundingRect, Contains};
use geo_types::{Coord, LineString, MultiPolygon, Point, Polygon};
use osmpbf::{Element, ElementReader, RelMemberType};
use parquet::arrow::ArrowWriter;
use parquet::basic::{Compression, ZstdLevel};
use parquet::file::metadata::KeyValue;
use parquet::file::properties::WriterProperties;
use serde::Deserialize;
use std::collections::HashMap;
use std::fs::File;
use std::path::Path;
use std::sync::Arc;
use waypath_core::ZoneType;

/// How admin areas map to zone types. Keys are `kota:<name>` or
/// `kabupaten:<name>` (see the module docs).
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct ZoneRules {
    /// OSM `admin_level` of the areas to classify (5 = kabupaten/kota).
    pub admin_level: u8,
    pub metro_core: Vec<String>,
    pub metro_periphery: Vec<String>,
    pub secondary_city: Vec<String>,
    /// Zone for any other kota (city) not listed above.
    pub other_kota: ZoneType,
    /// Zone for everything else (kabupaten not listed above).
    pub default: ZoneType,
}

/// Empty lists: only `other_kota` and `default` apply. Missing fields in a
/// rules file take these values.
impl Default for ZoneRules {
    fn default() -> Self {
        ZoneRules {
            admin_level: 5,
            metro_core: Vec::new(),
            metro_periphery: Vec::new(),
            secondary_city: Vec::new(),
            other_kota: ZoneType::SecondaryCity,
            default: ZoneType::Rural,
        }
    }
}

impl ZoneRules {
    /// The built-in rules: `config/zones.example.toml`, compiled in.
    pub fn builtin() -> Self {
        toml::from_str(include_str!("../../../config/zones.example.toml"))
            .expect("config/zones.example.toml parses")
    }

    /// Every key named in the rules, with its zone (for checking that each
    /// matched an area).
    pub fn listed(&self) -> impl Iterator<Item = (&str, ZoneType)> {
        fn tag(v: &[String], z: ZoneType) -> impl Iterator<Item = (&str, ZoneType)> {
            v.iter().map(move |k| (k.as_str(), z))
        }
        tag(&self.metro_core, ZoneType::MetroCore)
            .chain(tag(&self.metro_periphery, ZoneType::MetroPeriphery))
            .chain(tag(&self.secondary_city, ZoneType::SecondaryCity))
    }

    pub fn classify(&self, key: &str) -> ZoneType {
        if let Some((_, z)) = self.listed().find(|(k, _)| *k == key) {
            return z;
        }
        if key.starts_with("kota:") {
            self.other_kota
        } else {
            self.default
        }
    }
}

/// `kota:<base>` / `kabupaten:<base>`, or `area:<name>` when the name has
/// neither prefix.
pub fn area_key(name: &str) -> String {
    let n = name.trim().to_lowercase();
    let n = n.split_whitespace().collect::<Vec<_>>().join(" ");
    const PREFIXES: [(&str, &str); 7] = [
        ("kota administrasi ", "kota"),
        ("kabupaten administrasi ", "kabupaten"),
        ("kotamadya ", "kota"),
        ("kabupaten ", "kabupaten"),
        ("kab. ", "kabupaten"),
        ("kab ", "kabupaten"),
        ("kota ", "kota"),
    ];
    for (p, kind) in PREFIXES {
        if let Some(rest) = n.strip_prefix(p) {
            return format!("{kind}:{rest}");
        }
    }
    format!("area:{n}")
}

/// English Wikipedia style: "Batang Regency", "Blitar City".
fn english_key(title: &str) -> Option<String> {
    let t = title.trim().to_lowercase();
    if let Some(b) = t.strip_suffix(" regency") {
        return Some(format!("kabupaten:{b}"));
    }
    t.strip_suffix(" city").map(|b| format!("kota:{b}"))
}

/// Key for a relation from its tags. Sources, first usable wins:
/// `official_name`, `name`, `name:id`, `official_name:id`, the Wikipedia
/// title (`id:Kota Blitar`, `en:Batang Regency`), `border_type:id`, then the
/// kemendagri code (second part 71 or above is a kota). Falls back to
/// `area:<name>`.
pub fn area_key_from_tags(tags: &HashMap<String, String>) -> String {
    let get = |k: &str| tags.get(k).map(String::as_str);
    let split = |key: String| -> Option<(String, String)> {
        let (kind, base) = key.split_once(':')?;
        (kind != "area").then(|| (kind.to_string(), base.to_string()))
    };
    let from_names = ["official_name", "name", "name:id", "official_name:id"]
        .iter()
        .find_map(|k| get(k).and_then(|v| split(area_key(v))));
    let from_wiki = || {
        let w = get("wikipedia")?;
        let title = w.split_once(':').map_or(w, |(_, t)| t);
        split(area_key(title)).or_else(|| english_key(title).and_then(split))
    };
    let from_border = || match get("border_type:id") {
        Some(k @ ("kota" | "kabupaten")) => Some(k.to_string()),
        _ => None,
    };
    let from_code = || {
        let code = ["ref:kemendagri", "ref:ID:kemendagri"]
            .iter()
            .find_map(|k| get(k))?
            .split('.')
            .nth(1)?
            .parse::<u32>()
            .ok()?;
        Some(if code >= 71 { "kota" } else { "kabupaten" }.to_string())
    };
    let found = from_names.or_else(from_wiki);
    let kind = found
        .as_ref()
        .map(|(k, _)| k.clone())
        .or_else(from_border)
        .or_else(from_code);
    // The base name comes from `name` when there is one: official names carry
    // typos too ("Kota Tangeran Selatan").
    let base = match get("name") {
        Some(n) => {
            let k = area_key(n);
            k.split_once(':').map(|(_, b)| b.to_string()).unwrap_or(k)
        }
        None => found.map(|(_, b)| b).unwrap_or_default(),
    };
    format!("{}:{base}", kind.as_deref().unwrap_or("area"))
}

/// One admin area with its polygon.
#[derive(Debug, Clone)]
pub struct AdminArea {
    pub osm_id: i64,
    pub name: String,
    pub key: String,
    pub admin_level: u8,
    pub zone: ZoneType,
    pub geometry: MultiPolygon<f64>,
}

#[derive(Debug, Default, serde::Serialize)]
pub struct DeriveStats {
    pub relations: usize,
    pub areas: usize,
    /// Relations dropped because no closed ring could be made (usually cut by the extract edge).
    pub incomplete: Vec<String>,
    /// Rule keys that matched no area (typos, or areas outside the extract).
    pub unmatched_rules: Vec<String>,
    pub per_zone: HashMap<String, usize>,
}

struct RelInfo {
    id: i64,
    name: String,
    key: String,
    /// (way id, is_inner)
    members: Vec<(i64, bool)>,
}

/// Reads admin areas at `rules.admin_level` from a PBF and classifies them.
pub fn derive_from_pbf(path: &Path, rules: &ZoneRules) -> Result<(Vec<AdminArea>, DeriveStats)> {
    let level = rules.admin_level.to_string();
    let mut rels: Vec<RelInfo> = Vec::new();
    ElementReader::from_path(path)
        .with_context(|| format!("opening {}", path.display()))?
        .for_each(|el| {
            if let Element::Relation(r) = el {
                let tags: HashMap<String, String> = r
                    .tags()
                    .map(|(k, v)| (k.to_string(), v.to_string()))
                    .collect();
                let is = |k: &str, v: &str| tags.get(k).is_some_and(|x| x == v);
                if !(is("boundary", "administrative") && is("admin_level", &level)) {
                    return;
                }
                let name = tags
                    .get("official_name")
                    .or(tags.get("name"))
                    .cloned()
                    .unwrap_or_else(|| format!("relation {}", r.id()));
                let members = r
                    .members()
                    .filter(|m| m.member_type == RelMemberType::Way)
                    .map(|m| (m.member_id, m.role().unwrap_or("") == "inner"))
                    .collect();
                rels.push(RelInfo {
                    id: r.id(),
                    name,
                    key: area_key_from_tags(&tags),
                    members,
                });
            }
        })?;
    tracing::info!(relations = rels.len(), "admin relations");

    let mut way_ids: Vec<i64> = rels
        .iter()
        .flat_map(|r| r.members.iter().map(|m| m.0))
        .collect();
    way_ids.sort_unstable();
    way_ids.dedup();
    let mut ways: HashMap<i64, Vec<i64>> = HashMap::with_capacity(way_ids.len());
    ElementReader::from_path(path)?.for_each(|el| {
        if let Element::Way(w) = el {
            if way_ids.binary_search(&w.id()).is_ok() {
                ways.insert(w.id(), w.refs().collect());
            }
        }
    })?;

    let mut node_ids: Vec<i64> = ways.values().flatten().copied().collect();
    node_ids.sort_unstable();
    node_ids.dedup();
    let mut coords: HashMap<i64, Coord<f64>> = HashMap::with_capacity(node_ids.len());
    let mut visit = |id: i64, lat: f64, lng: f64| {
        if node_ids.binary_search(&id).is_ok() {
            coords.insert(id, Coord { x: lng, y: lat });
        }
    };
    ElementReader::from_path(path)?.for_each(|el| match el {
        Element::Node(n) => visit(n.id(), n.lat(), n.lon()),
        Element::DenseNode(n) => visit(n.id(), n.lat(), n.lon()),
        _ => {}
    })?;
    tracing::info!(
        ways = ways.len(),
        nodes = coords.len(),
        "boundary geometry read"
    );

    let mut stats = DeriveStats {
        relations: rels.len(),
        ..Default::default()
    };
    let mut areas = Vec::new();
    for r in &rels {
        let mut outer = Vec::new();
        let mut inner = Vec::new();
        let mut missing = false;
        for (wid, is_inner) in &r.members {
            match ways.get(wid) {
                Some(refs) => (if *is_inner { &mut inner } else { &mut outer }).push(refs.clone()),
                None => missing = true,
            }
        }
        let (outer_rings, open_o) = merge_rings(outer);
        let (inner_rings, _) = merge_rings(inner);
        let to_ls = |ring: &Vec<i64>| -> Option<LineString<f64>> {
            ring.iter()
                .map(|id| coords.get(id).copied())
                .collect::<Option<Vec<_>>>()
                .map(LineString)
        };
        let outers: Vec<LineString<f64>> = outer_rings.iter().filter_map(to_ls).collect();
        let inners: Vec<LineString<f64>> = inner_rings.iter().filter_map(to_ls).collect();
        if outers.is_empty() {
            stats.incomplete.push(r.name.clone());
            continue;
        }
        if open_o > 0 || missing {
            tracing::warn!(name = %r.name, open_rings = open_o, missing_ways = missing, "boundary partly incomplete; using the closed rings");
        }
        let geometry = build_multipolygon(outers, inners);
        let key = r.key.clone();
        let zone = rules.classify(&key);
        *stats.per_zone.entry(zone.as_str().to_string()).or_default() += 1;
        areas.push(AdminArea {
            osm_id: r.id,
            name: r.name.clone(),
            key,
            admin_level: rules.admin_level,
            zone,
            geometry,
        });
    }
    stats.areas = areas.len();
    stats.unmatched_rules = rules
        .listed()
        .filter(|(k, _)| !areas.iter().any(|a| a.key == *k))
        .map(|(k, _)| k.to_string())
        .collect();
    areas.sort_by(|a, b| a.key.cmp(&b.key));
    Ok((areas, stats))
}

/// Joins ways (node id lists) end to end into closed rings. Returns the rings
/// and the number of chains that could not be closed.
pub fn merge_rings(mut ways: Vec<Vec<i64>>) -> (Vec<Vec<i64>>, usize) {
    ways.retain(|w| w.len() >= 2);
    let mut by_end: HashMap<i64, Vec<usize>> = HashMap::new();
    for (i, w) in ways.iter().enumerate() {
        by_end.entry(w[0]).or_default().push(i);
        by_end.entry(*w.last().unwrap()).or_default().push(i);
    }
    let mut used = vec![false; ways.len()];
    let mut rings = Vec::new();
    let mut open = 0;
    for start in 0..ways.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let mut ring = ways[start].clone();
        while ring.first() != ring.last() {
            let end = *ring.last().unwrap();
            let next = by_end
                .get(&end)
                .and_then(|c| c.iter().copied().find(|&i| !used[i]));
            let Some(i) = next else { break };
            used[i] = true;
            let w = &ways[i];
            if w[0] == end {
                ring.extend_from_slice(&w[1..]);
            } else {
                ring.extend(w.iter().rev().skip(1));
            }
        }
        if ring.len() >= 4 && ring.first() == ring.last() {
            rings.push(ring);
        } else {
            open += 1;
        }
    }
    (rings, open)
}

/// Outer rings become polygons; each inner ring becomes a hole of the outer
/// polygon that contains it.
fn build_multipolygon(
    outers: Vec<LineString<f64>>,
    inners: Vec<LineString<f64>>,
) -> MultiPolygon<f64> {
    let mut polys: Vec<(Polygon<f64>, Vec<LineString<f64>>)> = outers
        .into_iter()
        .map(|o| (Polygon::new(o, vec![]), vec![]))
        .collect();
    for ring in inners {
        let p = Point(ring.0[0]);
        if let Some((_, holes)) = polys.iter_mut().find(|(poly, _)| poly.contains(&p)) {
            holes.push(ring);
        }
    }
    MultiPolygon(
        polys
            .into_iter()
            .map(|(p, holes)| Polygon::new(p.into_inner().0, holes))
            .collect(),
    )
}

/// Writes the zones GeoParquet (`zone_type` plus WKB geometry, with name,
/// key, admin level and OSM id for inspection).
pub fn write_geoparquet(areas: &[AdminArea], path: &Path) -> Result<()> {
    let schema = Arc::new(Schema::new(vec![
        Field::new("osm_id", DataType::Int64, false),
        Field::new("name", DataType::Utf8, false),
        Field::new("area_key", DataType::Utf8, false),
        Field::new("admin_level", DataType::Int32, false),
        Field::new("zone_type", DataType::Utf8, false),
        Field::new("geometry", DataType::Binary, false),
    ]));
    let mut id = Int64Builder::new();
    let mut name = StringBuilder::new();
    let mut key = StringBuilder::new();
    let mut lvl = Int32Builder::new();
    let mut zone = StringBuilder::new();
    let mut geom = BinaryBuilder::new();
    let mut bbox = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
    for a in areas {
        id.append_value(a.osm_id);
        name.append_value(&a.name);
        key.append_value(&a.key);
        lvl.append_value(a.admin_level as i32);
        zone.append_value(a.zone.as_str());
        geom.append_value(waypath_geometry::wkb::write_multipolygon(&a.geometry));
        if let Some(r) = a.geometry.bounding_rect() {
            bbox = [
                bbox[0].min(r.min().x),
                bbox[1].min(r.min().y),
                bbox[2].max(r.max().x),
                bbox[3].max(r.max().y),
            ];
        }
    }
    let cols: Vec<ArrayRef> = vec![
        Arc::new(id.finish()),
        Arc::new(name.finish()),
        Arc::new(key.finish()),
        Arc::new(lvl.finish()),
        Arc::new(zone.finish()),
        Arc::new(geom.finish()),
    ];
    let batch = RecordBatch::try_new(schema.clone(), cols)?;
    let props = WriterProperties::builder()
        .set_compression(Compression::ZSTD(ZstdLevel::try_new(3)?))
        .set_key_value_metadata(Some(vec![KeyValue::new(
            GEO_KEY.into(),
            geo_metadata(
                "geometry",
                &["MultiPolygon"],
                (!areas.is_empty()).then_some(bbox),
            ),
        )]))
        .build();
    let mut w = ArrowWriter::try_new(
        File::create(path).with_context(|| format!("creating {}", path.display()))?,
        schema,
        Some(props),
    )?;
    w.write(&batch)?;
    w.close()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys_strip_prefixes() {
        assert_eq!(
            area_key("Kota Administrasi Jakarta Pusat"),
            "kota:jakarta pusat"
        );
        assert_eq!(area_key("Kabupaten  Bogor"), "kabupaten:bogor");
        assert_eq!(area_key("Kota Bogor"), "kota:bogor");
        assert_eq!(area_key("Kab. Bandung Barat"), "kabupaten:bandung barat");
        assert_eq!(area_key("Sidoarjo"), "area:sidoarjo");
    }

    #[test]
    fn keys_from_tags() {
        let t = |kv: &[(&str, &str)]| -> HashMap<String, String> {
            kv.iter()
                .map(|(k, v)| (k.to_string(), v.to_string()))
                .collect()
        };
        assert_eq!(
            area_key_from_tags(&t(&[("name", "Blitar"), ("official_name", "Kota Blitar")])),
            "kota:blitar"
        );
        assert_eq!(
            area_key_from_tags(&t(&[("name", "Kota Yogyakarta"), ("wikipedia", "jv:x")])),
            "kota:yogyakarta"
        );
        assert_eq!(
            area_key_from_tags(&t(&[
                ("name", "Ngawi"),
                ("wikipedia", "id:Kabupaten Ngawi")
            ])),
            "kabupaten:ngawi"
        );
        assert_eq!(
            area_key_from_tags(&t(&[
                ("name", "Batang"),
                ("wikipedia", "en:Batang Regency")
            ])),
            "kabupaten:batang"
        );
        assert_eq!(
            area_key_from_tags(&t(&[("name", "Ngawi"), ("border_type:id", "kabupaten")])),
            "kabupaten:ngawi"
        );
        assert_eq!(
            area_key_from_tags(&t(&[("name", "Madiun"), ("ref:kemendagri", "35.77")])),
            "kota:madiun"
        );
        assert_eq!(
            area_key_from_tags(&t(&[
                ("name", "Tangerang Selatan"),
                ("official_name", "Kota Tangeran Selatan")
            ])),
            "kota:tangerang selatan"
        );
        assert_eq!(
            area_key_from_tags(&t(&[
                ("name", "Kab Bogor"),
                ("official_name", "Kabupaten Bogor")
            ])),
            "kabupaten:bogor"
        );
        assert_eq!(
            area_key_from_tags(&t(&[("name", "Nowhere")])),
            "area:nowhere"
        );
    }

    #[test]
    fn default_rules_classify() {
        let r = ZoneRules::builtin();
        assert_eq!(r.admin_level, 5);
        assert_eq!(r.classify("kota:jakarta selatan"), ZoneType::MetroCore);
        assert_eq!(r.classify("kota:depok"), ZoneType::MetroPeriphery);
        assert_eq!(r.classify("kabupaten:sidoarjo"), ZoneType::MetroPeriphery);
        assert_eq!(r.classify("kota:cirebon"), ZoneType::SecondaryCity);
        assert_eq!(r.classify("kabupaten:garut"), ZoneType::Rural);
    }

    #[test]
    fn rings_join_reversed_and_report_open() {
        // Square 1-2-3-4-1 split into three ways, one reversed; plus an open chain.
        let (rings, open) = merge_rings(vec![vec![1, 2], vec![4, 3, 2], vec![4, 1], vec![7, 8, 9]]);
        assert_eq!(open, 1);
        assert_eq!(rings.len(), 1);
        let r = &rings[0];
        assert_eq!(r.first(), r.last());
        assert_eq!(r.len(), 5);
        let mut ids = r[..4].to_vec();
        ids.sort();
        assert_eq!(ids, vec![1, 2, 3, 4]);
    }

    #[test]
    fn inner_ring_becomes_hole_and_roundtrips() {
        let sq = |x0: f64, s: f64| {
            LineString::from(vec![
                (x0, x0),
                (x0 + s, x0),
                (x0 + s, x0 + s),
                (x0, x0 + s),
                (x0, x0),
            ])
        };
        let mp = build_multipolygon(vec![sq(0.0, 10.0), sq(20.0, 1.0)], vec![sq(4.0, 2.0)]);
        assert_eq!(mp.0.len(), 2);
        assert_eq!(mp.0[0].interiors().len(), 1);
        assert!(!mp.contains(&Point::new(5.0, 5.0)));
        assert!(mp.contains(&Point::new(1.0, 1.0)));

        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("zones.parquet");
        let area = AdminArea {
            osm_id: 1,
            name: "Kota Test".into(),
            key: "kota:test".into(),
            admin_level: 5,
            zone: ZoneType::SecondaryCity,
            geometry: mp,
        };
        write_geoparquet(&[area], &p).unwrap();
        let idx = crate::zones::ZoneIndex::load_geoparquet(&p).unwrap();
        assert_eq!(
            idx.zone_at(waypath_core::LatLng::new(1.0, 1.0)),
            ZoneType::SecondaryCity
        );
        assert_eq!(
            idx.zone_at(waypath_core::LatLng::new(5.0, 5.0)),
            ZoneType::Rural
        );
    }
}
