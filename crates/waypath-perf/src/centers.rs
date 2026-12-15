//! Centre points for a load test: uniform random points inside chosen zone
//! polygons (an address a user might click, not a point on a road), kept
//! only when a road the mode can use is within the snap radius, as the
//! server requires. Points are written to CSV so the load client needs no
//! graph.

use crate::rng::Rng;
use anyhow::{bail, Context, Result};
use geo::{Area, BoundingRect, Contains};
use geo_types::{MultiPolygon, Point};
use std::io::Write;
use std::path::Path;
use waypath_core::snap::SnapIndex;
use waypath_core::{Graph, LatLng, Mode, ZoneType};

pub struct Center {
    pub p: LatLng,
    pub zone: ZoneType,
}

pub struct Report {
    pub kept: usize,
    /// Points with no road within the snap radius (water, parks, fields).
    pub no_road: usize,
    /// Distance from the point to its road, metres: p50, p90, max.
    pub snap_m: (f64, f64, f64),
}

#[allow(clippy::too_many_arguments)]
pub fn sample(
    graph: &Graph,
    zones: &[(ZoneType, MultiPolygon<f64>)],
    types: &[ZoneType],
    n: usize,
    seed: u64,
    snap_radius_m: f64,
    mode: Mode,
) -> Result<(Vec<Center>, Report)> {
    let polys: Vec<_> = zones.iter().filter(|(z, _)| types.contains(z)).collect();
    if polys.is_empty() {
        bail!("no zone polygons of types {types:?}");
    }
    // Area weights in square degrees, corrected for latitude.
    let weights: Vec<f64> = polys
        .iter()
        .map(|(_, mp)| {
            let lat = mp.bounding_rect().map(|r| r.center().y).unwrap_or(0.0);
            mp.unsigned_area() * lat.to_radians().cos()
        })
        .collect();
    let snap = SnapIndex::new(graph);
    let mut rng = Rng::new(seed);
    let (mut out, mut no_road, mut dists) = (Vec::with_capacity(n), 0usize, Vec::with_capacity(n));
    let mut tries = 0usize;
    while out.len() < n {
        tries += 1;
        if tries > n * 1000 {
            bail!("could not place {n} points (kept {})", out.len());
        }
        let (zone, mp) = polys[rng.weighted(&weights)];
        let r = mp.bounding_rect().context("empty polygon")?;
        let x = r.min().x + rng.f64() * r.width();
        let y = r.min().y + rng.f64() * r.height();
        if !mp.contains(&Point::new(x, y)) {
            continue;
        }
        let p = LatLng::new(y, x);
        match snap.snap(graph, p, mode, snap_radius_m) {
            Some(s) => {
                dists.push(s.dist_m);
                out.push(Center { p, zone: *zone });
            }
            None => no_road += 1,
        }
    }
    dists.sort_by(f64::total_cmp);
    let q = |f: f64| dists[((dists.len() - 1) as f64 * f).round() as usize];
    let rep = Report {
        kept: out.len(),
        no_road,
        snap_m: (q(0.5), q(0.9), *dists.last().unwrap_or(&0.0)),
    };
    Ok((out, rep))
}

pub fn write_csv(path: &Path, centers: &[Center]) -> Result<()> {
    if let Some(d) = path.parent() {
        std::fs::create_dir_all(d)?;
    }
    let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
    writeln!(f, "lat,lng,zone")?;
    for c in centers {
        writeln!(f, "{:.6},{:.6},{}", c.p.lat, c.p.lng, c.zone.as_str())?;
    }
    Ok(())
}

pub fn read_csv(path: &Path) -> Result<Vec<LatLng>> {
    let text = std::fs::read_to_string(path).with_context(|| path.display().to_string())?;
    let mut out = Vec::new();
    for (i, line) in text.lines().enumerate().skip(1) {
        let mut it = line.split(',');
        let (Some(a), Some(b)) = (it.next(), it.next()) else {
            bail!("{}:{}: expected lat,lng", path.display(), i + 1);
        };
        out.push(LatLng::new(a.trim().parse()?, b.trim().parse()?));
    }
    if out.is_empty() {
        bail!("{}: no centres", path.display());
    }
    Ok(out)
}
