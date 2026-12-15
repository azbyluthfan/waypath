//! Zone polygons from GeoParquet and point-in-zone lookup.
//!
//! Input: a GeoParquet file with a WKB (Multi)Polygon geometry column and a
//! `zone_type` string column (`metro_core`, `metro_periphery`,
//! `secondary_city`, `rural`). Optional `name` column for logging. Where
//! polygons overlap, the denser zone type wins; points outside every polygon
//! are `rural`.
//!
//! Lookup is exact: an R-tree over each polygon's boundary segments, and a
//! ray-crossing count (even-odd, so holes and multi-part polygons work).
//! Admin boundaries have thousands of vertices, and scanning them for each of
//! the millions of road segments took most of a Java build.

use crate::geoparquet::{primary_wkb_column, GEO_KEY};
use anyhow::{Context, Result};
use arrow::array::{Array, AsArray};
use arrow::compute::cast;
use arrow::datatypes::DataType;
use geo::BoundingRect;
use geo_types::MultiPolygon;
use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use rstar::primitives::{GeomWithData, Line, Rectangle};
use rstar::{RTree, AABB};
use std::fs::File;
use std::path::Path;
use waypath_core::{LatLng, ZoneType};

type Entry = GeomWithData<Rectangle<[f64; 2]>, usize>;

/// One zone polygon: its type, the east edge of its bbox, and its boundary.
struct Zone {
    zone: ZoneType,
    max_x: f64,
    edges: RTree<Line<[f64; 2]>>,
}

impl Zone {
    fn new(zone: ZoneType, mp: &MultiPolygon<f64>, max_x: f64) -> Self {
        let rings =
            mp.0.iter()
                .flat_map(|p| std::iter::once(p.exterior()).chain(p.interiors()));
        let segs = rings
            .flat_map(|r| r.lines())
            .filter(|l| l.start != l.end)
            .map(|l| Line::new([l.start.x, l.start.y], [l.end.x, l.end.y]))
            .collect();
        Zone {
            zone,
            max_x,
            edges: RTree::bulk_load(segs),
        }
    }

    /// Even-odd test: count boundary segments crossed by a ray going east.
    fn contains(&self, x: f64, y: f64) -> bool {
        let ray = AABB::from_corners([x, y], [self.max_x, y]);
        self.edges
            .locate_in_envelope_intersecting(ray)
            .filter(|l| {
                let (a, b) = (l.from, l.to);
                (a[1] > y) != (b[1] > y) && x < a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            })
            .count()
            % 2
            == 1
    }
}

pub struct ZoneIndex {
    zones: Vec<Zone>,
    tree: RTree<Entry>,
}

impl ZoneIndex {
    /// Everything rural.
    pub fn empty() -> Self {
        Self::new(Vec::new())
    }

    pub fn new(polys: Vec<(ZoneType, MultiPolygon<f64>)>) -> Self {
        let mut zones = Vec::with_capacity(polys.len());
        let mut entries = Vec::with_capacity(polys.len());
        for (zone, mp) in &polys {
            let Some(r) = mp.bounding_rect() else {
                continue;
            };
            entries.push(Entry::new(
                Rectangle::from_corners([r.min().x, r.min().y], [r.max().x, r.max().y]),
                zones.len(),
            ));
            zones.push(Zone::new(*zone, mp, r.max().x));
        }
        ZoneIndex {
            zones,
            tree: RTree::bulk_load(entries),
        }
    }

    pub fn len(&self) -> usize {
        self.zones.len()
    }

    pub fn is_empty(&self) -> bool {
        self.zones.is_empty()
    }

    pub fn zone_at(&self, p: LatLng) -> ZoneType {
        self.tree
            .locate_all_at_point([p.lng, p.lat])
            .map(|e| &self.zones[e.data])
            .filter(|z| z.contains(p.lng, p.lat))
            .map(|z| z.zone)
            .max_by_key(|z| z.priority())
            .unwrap_or(ZoneType::Rural)
    }

    pub fn load_geoparquet(path: &Path) -> Result<Self> {
        Ok(Self::new(read_zones_geoparquet(path)?))
    }
}

/// The zone polygons of a zones GeoParquet file, with their types.
pub fn read_zones_geoparquet(path: &Path) -> Result<Vec<(ZoneType, MultiPolygon<f64>)>> {
    {
        let builder = ParquetRecordBatchReaderBuilder::try_new(
            File::open(path).with_context(|| format!("opening {}", path.display()))?,
        )?;
        let geo = builder
            .metadata()
            .file_metadata()
            .key_value_metadata()
            .and_then(|kv| {
                kv.iter()
                    .find(|k| k.key == GEO_KEY)
                    .and_then(|k| k.value.clone())
            });
        let geom_col =
            primary_wkb_column(geo.as_deref()).with_context(|| path.display().to_string())?;

        let mut polys = Vec::new();
        for batch in builder.build()? {
            let batch = batch?;
            let zone = batch
                .column_by_name("zone_type")
                .context("zones file needs a 'zone_type' column")?;
            let zone = cast(zone, &DataType::Utf8)?;
            let zone = zone.as_string::<i32>();
            let geom = batch
                .column_by_name(&geom_col)
                .context("geometry column missing")?;
            let geom = cast(geom, &DataType::LargeBinary)?;
            let geom = geom.as_binary::<i64>();
            for i in 0..batch.num_rows() {
                if zone.is_null(i) || geom.is_null(i) {
                    continue;
                }
                let z: ZoneType = zone.value(i).parse().map_err(anyhow::Error::msg)?;
                let mp = waypath_geometry::wkb::read_multipolygon(geom.value(i))
                    .map_err(anyhow::Error::msg)
                    .with_context(|| format!("row {i} of {}", path.display()))?;
                polys.push((z, mp));
            }
        }
        Ok(polys)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::geoparquet::geo_metadata;
    use arrow::array::{BinaryArray, RecordBatch, StringArray};
    use arrow::datatypes::{Field, Schema};
    use geo_types::polygon;
    use parquet::arrow::ArrowWriter;
    use parquet::file::metadata::KeyValue;
    use parquet::file::properties::WriterProperties;
    use std::sync::Arc;

    pub fn square(lng0: f64, lat0: f64, size: f64) -> MultiPolygon<f64> {
        MultiPolygon(vec![polygon![
            (x: lng0, y: lat0), (x: lng0 + size, y: lat0), (x: lng0 + size, y: lat0 + size), (x: lng0, y: lat0 + size), (x: lng0, y: lat0)
        ]])
    }

    pub fn write_zones(path: &Path, zones: &[(ZoneType, MultiPolygon<f64>)]) {
        let schema = Arc::new(Schema::new(vec![
            Field::new("zone_type", DataType::Utf8, false),
            Field::new("geometry", DataType::Binary, false),
        ]));
        let wkb: Vec<Vec<u8>> = zones
            .iter()
            .map(|(_, g)| waypath_geometry::wkb::write_multipolygon(g))
            .collect();
        let batch = RecordBatch::try_new(
            schema.clone(),
            vec![
                Arc::new(StringArray::from_iter_values(
                    zones.iter().map(|(z, _)| z.as_str()),
                )),
                Arc::new(BinaryArray::from_iter_values(wkb.iter())),
            ],
        )
        .unwrap();
        let props = WriterProperties::builder()
            .set_key_value_metadata(Some(vec![KeyValue::new(
                GEO_KEY.into(),
                geo_metadata("geometry", &["MultiPolygon"], None),
            )]))
            .build();
        let mut w = ArrowWriter::try_new(File::create(path).unwrap(), schema, Some(props)).unwrap();
        w.write(&batch).unwrap();
        w.close().unwrap();
    }

    #[test]
    fn load_and_lookup_with_priority() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("zones.parquet");
        write_zones(
            &p,
            &[
                (ZoneType::MetroPeriphery, square(106.0, -7.0, 2.0)),
                (ZoneType::MetroCore, square(106.5, -6.5, 0.5)),
            ],
        );
        let z = ZoneIndex::load_geoparquet(&p).unwrap();
        assert_eq!(z.len(), 2);
        assert_eq!(z.zone_at(LatLng::new(-6.25, 106.75)), ZoneType::MetroCore);
        assert_eq!(
            z.zone_at(LatLng::new(-6.9, 106.1)),
            ZoneType::MetroPeriphery
        );
        assert_eq!(z.zone_at(LatLng::new(-8.0, 112.0)), ZoneType::Rural);
    }

    #[test]
    fn ray_crossing_matches_geo_contains() {
        use geo::Contains;
        use geo_types::{LineString, Point, Polygon};
        // A concave polygon with a hole, plus a second part.
        let outer = LineString::from(vec![
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (6.0, 10.0),
            (6.0, 4.0),
            (4.0, 4.0),
            (4.0, 10.0),
            (0.0, 10.0),
            (0.0, 0.0),
        ]);
        let hole = LineString::from(vec![
            (1.0, 1.0),
            (3.0, 1.0),
            (3.0, 3.0),
            (1.0, 3.0),
            (1.0, 1.0),
        ]);
        let part2 = LineString::from(vec![(20.0, 0.0), (22.0, 0.0), (21.0, 2.0), (20.0, 0.0)]);
        let mp = MultiPolygon(vec![
            Polygon::new(outer, vec![hole]),
            Polygon::new(part2, vec![]),
        ]);
        let idx = ZoneIndex::new(vec![(ZoneType::MetroCore, mp.clone())]);
        let mut state = 12345u64;
        let mut rnd = || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        for _ in 0..20_000 {
            let (x, y) = (rnd() * 24.0 - 1.0, rnd() * 12.0 - 1.0);
            let want = mp.contains(&Point::new(x, y));
            let got = idx.zone_at(LatLng::new(y, x)) == ZoneType::MetroCore;
            assert_eq!(got, want, "point ({x}, {y})");
        }
    }
}
