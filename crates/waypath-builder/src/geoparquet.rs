//! GeoParquet helpers: the `geo` file metadata (spec 1.1, WKB encoding).

use anyhow::{bail, Context, Result};
use serde_json::{json, Value};

pub const GEO_KEY: &str = "geo";

/// Builds the `geo` metadata value for one WKB geometry column in OGC:CRS84.
pub fn geo_metadata(column: &str, geometry_types: &[&str], bbox: Option<[f64; 4]>) -> String {
    let mut col = json!({ "encoding": "WKB", "geometry_types": geometry_types });
    if let Some(b) = bbox {
        col["bbox"] = json!(b);
    }
    json!({ "version": "1.1.0", "primary_column": column, "columns": { column: col } }).to_string()
}

/// Returns the primary geometry column, after checking encoding and CRS.
pub fn primary_wkb_column(geo_json: Option<&str>) -> Result<String> {
    let Some(s) = geo_json else {
        bail!("not a GeoParquet file: no 'geo' metadata");
    };
    let v: Value = serde_json::from_str(s).context("parsing 'geo' metadata")?;
    let primary = v["primary_column"]
        .as_str()
        .context("'geo' metadata has no primary_column")?
        .to_string();
    let col = &v["columns"][&primary];
    let enc = col["encoding"].as_str().unwrap_or("");
    if !enc.eq_ignore_ascii_case("WKB") {
        bail!("geometry column '{primary}' uses encoding '{enc}'; only WKB is supported");
    }
    match &col["crs"] {
        Value::Null => {} // absent or null: OGC:CRS84 by spec (null = unknown; assume lon/lat)
        crs => {
            let id = &crs["id"];
            let ok = matches!(
                (id["authority"].as_str(), id["code"].as_str().map(str::to_string).or_else(|| id["code"].as_i64().map(|c| c.to_string()))),
                (Some("OGC"), Some(ref c)) if c == "CRS84"
            ) || matches!(
                (id["authority"].as_str(), id["code"].as_i64()),
                (Some("EPSG"), Some(4326))
            );
            if !ok {
                bail!("geometry column '{primary}' is not in WGS84 lon/lat (crs id {id}); reproject first");
            }
        }
    }
    Ok(primary)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn metadata_roundtrip() {
        let m = geo_metadata("geometry", &["MultiPolygon"], None);
        assert_eq!(primary_wkb_column(Some(&m)).unwrap(), "geometry");
        assert!(primary_wkb_column(None).is_err());
        let utm = r#"{"version":"1.1.0","primary_column":"g","columns":{"g":{"encoding":"WKB","crs":{"id":{"authority":"EPSG","code":32749}}}}}"#;
        assert!(primary_wkb_column(Some(utm)).is_err());
        let wgs = r#"{"version":"1.0.0","primary_column":"g","columns":{"g":{"encoding":"WKB","crs":{"id":{"authority":"EPSG","code":4326}}}}}"#;
        assert_eq!(primary_wkb_column(Some(wgs)).unwrap(), "g");
        let arrow =
            r#"{"version":"1.1.0","primary_column":"g","columns":{"g":{"encoding":"polygon"}}}"#;
        assert!(primary_wkb_column(Some(arrow)).is_err());
    }
}
