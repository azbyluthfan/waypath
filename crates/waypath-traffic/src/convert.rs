//! Generic converters into [`Observation`]s: CSV with WKT geometry, and
//! GeoJSON. Both use the same field names as the observations file, so a
//! provider export only needs its columns renamed (and its road classes
//! mapped) to come in. Provider-specific converters can be added next to
//! these once sample exports are available.
//!
//! Fields (CSV columns or GeoJSON properties):
//!
//! | field | required | notes |
//! |---|---|---|
//! | `segment_id` | yes | provider's id |
//! | `geometry` | yes (CSV) | WKT `LINESTRING(lon lat, ...)`; GeoJSON uses the feature geometry |
//! | `direction` | no | `forward`, `backward` or `both` (default) relative to the geometry |
//! | `days` | yes | `mon-thu`, `sat,sun`, `weekdays`, `daily`, or a 7-bit mask |
//! | `start`, `end` | yes | `HH:MM` local time (see `--utc-offset`) |
//! | `travel_time_s` or `speed_kmh` | one of | average over the segment |
//! | `vehicle_class` | no | `all` (default), `car`, `motorbike` |
//! | `samples`, `free_flow_kmh`, `length_m` | no | |
//! | `osm_way_ids` | no | comma-separated OSM way ids the segment lies on |
//! | `road_class` | no | Waypath class: toll, arterial, collector, local, minor |
//! | `date_from`, `date_to` | no | period covered |

use crate::obs::{parse_days, parse_hhmm, parse_way_ids, shift_window, Dir, Observation, Vehicle};
use anyhow::{bail, ensure, Context, Result};
use serde_json::Value;
use std::collections::HashMap;
use std::path::Path;
use waypath_core::{LatLng, RoadClass};

/// Applies to every row of one import.
#[derive(Clone, Debug)]
pub struct ImportMeta {
    pub source: String,
    pub release: String,
    pub licence: String,
    /// Minutes to add to the file's times to get WIB (420 for UTC input).
    pub utc_offset_min: i32,
}

/// Rows read and rows refused (with the reason), for the import report.
#[derive(Debug, Default)]
pub struct ImportReport {
    pub rows: usize,
    pub observations: usize,
    pub rejected: Vec<(usize, String)>,
}

/// Parses `LINESTRING [Z|M|ZM] (x y [z [m]], ...)` (also a one-part
/// `MULTILINESTRING`).
pub fn parse_wkt_linestring(s: &str) -> Result<Vec<LatLng>> {
    let t = s.trim();
    let upper = t.to_ascii_uppercase();
    let body = if upper.starts_with("MULTILINESTRING") {
        let inner = t[t.find('(').context("WKT without '('")? + 1
            ..t.rfind(')').context("WKT without ')'")?]
            .trim();
        ensure!(
            inner.matches('(').count() == 1,
            "MULTILINESTRING with more than one part"
        );
        inner
    } else if upper.starts_with("LINESTRING") {
        t
    } else {
        bail!("expected a WKT LINESTRING");
    };
    let a = body.find('(').context("WKT without '('")?;
    let b = body.rfind(')').context("WKT without ')'")?;
    body[a + 1..b]
        .split(',')
        .map(|p| {
            let mut it = p.split_whitespace().map(str::parse::<f64>);
            match (it.next(), it.next()) {
                (Some(Ok(x)), Some(Ok(y))) => Ok(LatLng::new(y, x)),
                _ => bail!("bad WKT point {p:?}"),
            }
        })
        .collect()
}

/// Builds observations from one record's fields.
fn from_fields(
    get: &dyn Fn(&str) -> Option<String>,
    geometry: Vec<LatLng>,
    meta: &ImportMeta,
) -> Result<Vec<Observation>> {
    let req = |k: &str| {
        get(k)
            .filter(|v| !v.trim().is_empty())
            .with_context(|| format!("missing {k}"))
    };
    let num = |k: &str| -> Result<Option<f64>> {
        match get(k).filter(|v| !v.trim().is_empty()) {
            None => Ok(None),
            Some(v) => Ok(Some(
                v.trim()
                    .parse()
                    .with_context(|| format!("{k}={v:?} is not a number"))?,
            )),
        }
    };
    let class = match get("road_class").filter(|v| !v.trim().is_empty()) {
        None => None,
        Some(v) => Some(
            v.trim()
                .parse::<RoadClass>()
                .map_err(|_| anyhow::anyhow!("road_class {v:?} is not a Waypath class"))?,
        ),
    };
    let o = Observation {
        source: meta.source.clone(),
        release: meta.release.clone(),
        licence: meta.licence.clone(),
        segment_id: req("segment_id")?.trim().to_string(),
        direction: Dir::parse(&get("direction").unwrap_or_default())?,
        geometry,
        osm_way_ids: get("osm_way_ids")
            .map(|s| parse_way_ids(&s))
            .transpose()?
            .unwrap_or_default(),
        road_class: class,
        days: parse_days(&req("days")?)?,
        start_min: parse_hhmm(&req("start")?)?,
        end_min: parse_hhmm(&req("end")?)?,
        date_from: get("date_from").filter(|v| !v.trim().is_empty()),
        date_to: get("date_to").filter(|v| !v.trim().is_empty()),
        vehicle: Vehicle::parse(&get("vehicle_class").unwrap_or_default())?,
        travel_time_s: num("travel_time_s")?,
        speed_kmh: num("speed_kmh")?,
        free_flow_kmh: num("free_flow_kmh")?,
        samples: num("samples")?.map(|v| v.max(0.0).round() as u32),
        length_m: num("length_m")?,
    };
    o.validate()?;
    let out = shift_window(&o, meta.utc_offset_min);
    Ok(out)
}

pub fn read_csv(path: &Path, meta: &ImportMeta) -> Result<(Vec<Observation>, ImportReport)> {
    let mut rd = csv::ReaderBuilder::new()
        .flexible(false)
        .trim(csv::Trim::Headers)
        .from_path(path)
        .with_context(|| path.display().to_string())?;
    let headers: HashMap<String, usize> = rd
        .headers()?
        .iter()
        .enumerate()
        .map(|(i, h)| (h.to_ascii_lowercase(), i))
        .collect();
    ensure!(
        headers.contains_key("geometry"),
        "CSV needs a 'geometry' column (WKT)"
    );
    let mut rep = ImportReport::default();
    let mut out = Vec::new();
    for (n, rec) in rd.records().enumerate() {
        rep.rows += 1;
        let line = n + 2;
        let rec = match rec {
            Ok(r) => r,
            Err(e) => {
                rep.rejected.push((line, e.to_string()));
                continue;
            }
        };
        let get = |k: &str| headers.get(k).and_then(|&i| rec.get(i)).map(str::to_string);
        let res = parse_wkt_linestring(&get("geometry").unwrap_or_default())
            .and_then(|g| from_fields(&get, g, meta));
        match res {
            Ok(v) => out.extend(v),
            Err(e) => rep.rejected.push((line, format!("{e:#}"))),
        }
    }
    rep.observations = out.len();
    Ok((out, rep))
}

pub fn read_geojson(path: &Path, meta: &ImportMeta) -> Result<(Vec<Observation>, ImportReport)> {
    let v: Value = serde_json::from_reader(std::io::BufReader::new(
        std::fs::File::open(path).with_context(|| path.display().to_string())?,
    ))
    .context("parsing GeoJSON")?;
    let feats = v["features"]
        .as_array()
        .context("not a FeatureCollection")?;
    let mut rep = ImportReport::default();
    let mut out = Vec::new();
    for (n, f) in feats.iter().enumerate() {
        rep.rows += 1;
        let props = &f["properties"];
        let get = |k: &str| match &props[k] {
            Value::Null => None,
            Value::String(s) => Some(s.clone()),
            x => Some(x.to_string()),
        };
        let geom = || -> Result<Vec<LatLng>> {
            let g = &f["geometry"];
            let coords = match g["type"].as_str() {
                Some("LineString") => &g["coordinates"],
                Some("MultiLineString") => {
                    let parts = g["coordinates"].as_array().context("bad coordinates")?;
                    ensure!(parts.len() == 1, "MultiLineString with more than one part");
                    &parts[0]
                }
                t => bail!("geometry type {t:?} is not a LineString"),
            };
            coords
                .as_array()
                .context("bad coordinates")?
                .iter()
                .map(|c| match (c[0].as_f64(), c[1].as_f64()) {
                    (Some(x), Some(y)) => Ok(LatLng::new(y, x)),
                    _ => bail!("bad coordinate {c}"),
                })
                .collect()
        };
        match geom().and_then(|g| from_fields(&get, g, meta)) {
            Ok(v) => out.extend(v),
            Err(e) => rep.rejected.push((n, format!("{e:#}"))),
        }
    }
    rep.observations = out.len();
    Ok((out, rep))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    fn meta(off: i32) -> ImportMeta {
        ImportMeta {
            source: "acme".into(),
            release: "2026.09".into(),
            licence: "acme-eval".into(),
            utc_offset_min: off,
        }
    }

    #[test]
    fn wkt() {
        let g = parse_wkt_linestring("LINESTRING (106.8 -6.2, 106.81 -6.21)").unwrap();
        assert_eq!(g[1], LatLng::new(-6.21, 106.81));
        assert_eq!(
            parse_wkt_linestring("linestring z(1 2 3,4 5 6)")
                .unwrap()
                .len(),
            2
        );
        assert_eq!(
            parse_wkt_linestring("MULTILINESTRING((1 2,3 4))")
                .unwrap()
                .len(),
            2
        );
        assert!(parse_wkt_linestring("POINT(1 2)").is_err());
        assert!(parse_wkt_linestring("MULTILINESTRING((1 2,3 4),(5 6,7 8))").is_err());
    }

    #[test]
    fn csv_rows_and_rejects() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("t.csv");
        let mut f = std::fs::File::create(&p).unwrap();
        writeln!(f, "segment_id,direction,geometry,days,start,end,speed_kmh,travel_time_s,vehicle_class,samples,road_class").unwrap();
        writeln!(f, "a,forward,\"LINESTRING(106.8 -6.2, 106.801 -6.2)\",mon-thu,07:00,08:00,20,,car,10,arterial").unwrap();
        writeln!(
            f,
            "b,both,\"LINESTRING(106.8 -6.2, 106.801 -6.2)\",weekend,00:00,24:00,,30,,,"
        )
        .unwrap();
        writeln!(
            f,
            "c,forward,\"LINESTRING(106.8 -6.2, 106.801 -6.2)\",mon,08:00,07:00,20,,,,"
        )
        .unwrap();
        writeln!(
            f,
            "d,sideways,\"LINESTRING(106.8 -6.2, 106.801 -6.2)\",mon,07:00,08:00,20,,,,"
        )
        .unwrap();
        writeln!(
            f,
            "e,forward,\"LINESTRING(106.8 -6.2, 106.801 -6.2)\",mon,07:00,08:00,,,,,"
        )
        .unwrap();
        drop(f);
        let (obs, rep) = read_csv(&p, &meta(0)).unwrap();
        assert_eq!(rep.rows, 5);
        assert_eq!(obs.len(), 2);
        assert_eq!(rep.rejected.len(), 3, "{:?}", rep.rejected);
        assert_eq!(obs[0].road_class, Some(RoadClass::Arterial));
        assert_eq!(obs[0].vehicle, Vehicle::Car);
        assert_eq!(obs[1].direction, Dir::Both);
        assert_eq!(obs[1].end_min, 1440);

        // UTC input: 00:00-24:00 on the weekend becomes two WIB windows.
        let (obs, _) = read_csv(&p, &meta(420)).unwrap();
        assert_eq!(obs.len(), 3);
    }

    #[test]
    fn geojson_rows() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("t.geojson");
        std::fs::write(
            &p,
            r#"{"type":"FeatureCollection","features":[
              {"type":"Feature","geometry":{"type":"LineString","coordinates":[[106.8,-6.2],[106.801,-6.2]]},
               "properties":{"segment_id":7,"days":"daily","start":"17:00","end":"19:00","speed_kmh":12.5,"osm_way_ids":"w5,6"}},
              {"type":"Feature","geometry":{"type":"Point","coordinates":[106.8,-6.2]},
               "properties":{"segment_id":"x","days":"daily","start":"17:00","end":"19:00","speed_kmh":12.5}}]}"#,
        )
        .unwrap();
        let (obs, rep) = read_geojson(&p, &meta(0)).unwrap();
        assert_eq!(obs.len(), 1);
        assert_eq!(rep.rejected.len(), 1);
        assert_eq!(obs[0].segment_id, "7");
        assert_eq!(obs[0].osm_way_ids, vec![5, 6]);
    }
}
