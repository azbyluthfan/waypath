//! Turns reached edge pieces into isochrone geometry: H3 cells or contour
//! polygons. Multiple durations share one search and come out nested (each
//! band contains everything reachable within that duration).

use contour::ContourBuilder;
use geo::Simplify;
use geo_types::{Coord, LineString, MultiPolygon, Polygon};
use h3o::Resolution;
use std::collections::HashMap;
use waypath_core::geo::{haversine_m, lerp, LatLng, LocalProjection};
use waypath_core::search::ReachedPiece;
use waypath_core::Graph;

/// Calls `f(point, time)` at points spaced about `step_m` along each piece,
/// including both ends. Points at or beyond `max_s` are skipped.
pub fn sample_pieces(
    g: &Graph,
    pieces: &[ReachedPiece],
    step_m: f64,
    max_s: f32,
    mut f: impl FnMut(LatLng, f32),
) {
    for p in pieces {
        if p.min_time() >= max_s {
            continue;
        }
        let pts = g.edge_points(p.edge);
        let seg: Vec<f64> = pts.windows(2).map(|w| haversine_m(w[0], w[1])).collect();
        let total: f64 = seg.iter().sum();
        if total <= 0.0 {
            f(pts[0], p.t_a);
            continue;
        }
        let (da, db) = (p.pos_a * total, p.pos_b * total);
        let n = (((db - da) / step_m).ceil() as usize).max(1);
        let mut si = 0;
        let mut acc = 0.0;
        for k in 0..=n {
            let d = da + (db - da) * k as f64 / n as f64;
            while si + 1 < seg.len() && acc + seg[si] < d {
                acc += seg[si];
                si += 1;
            }
            let t_seg = if seg[si] > 0.0 {
                ((d - acc) / seg[si]).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let t = p.time_at(d / total);
            if t < max_s {
                f(lerp(pts[si], pts[si + 1], t_seg), t);
            }
        }
    }
}

/// H3 cells per duration (sorted cell ids, nested bands).
pub fn h3_bands(
    g: &Graph,
    pieces: &[ReachedPiece],
    durations_s: &[u32],
    resolution: u8,
) -> Result<Vec<Vec<u64>>, String> {
    let res =
        Resolution::try_from(resolution).map_err(|e| format!("h3 resolution {resolution}: {e}"))?;
    let max = durations_s.iter().copied().max().unwrap_or(0) as f32;
    let step = (res.edge_length_m() / 3.0).max(5.0);
    let mut best: HashMap<u64, f32> = HashMap::new();
    sample_pieces(g, pieces, step, max, |p, t| {
        if let Ok(ll) = h3o::LatLng::new(p.lat, p.lng) {
            let c = u64::from(ll.to_cell(res));
            let e = best.entry(c).or_insert(f32::INFINITY);
            *e = e.min(t);
        }
    });
    Ok(durations_s
        .iter()
        .map(|&d| {
            let mut v: Vec<u64> = best
                .iter()
                .filter(|(_, &t)| t <= d as f32)
                .map(|(&c, _)| c)
                .collect();
            v.sort_unstable();
            v
        })
        .collect())
}

#[derive(Clone, Copy, Debug)]
pub struct PolygonOptions {
    /// Raster cell size in metres (design: 50 m metro, 100 m elsewhere).
    pub cell_m: f64,
    /// Max off-road buffer around reached roads, in metres.
    pub buffer_m: f64,
    /// Off-road speed for the buffer (walking).
    pub walk_mps: f64,
    /// Douglas-Peucker tolerance in metres (0 = none).
    pub simplify_m: f64,
    /// Upper bound on raster cells; the cell size grows to respect it.
    pub max_cells: usize,
}

impl Default for PolygonOptions {
    fn default() -> Self {
        PolygonOptions {
            cell_m: 100.0,
            buffer_m: 150.0,
            walk_mps: 4.4 / 3.6,
            simplify_m: 20.0,
            max_cells: 4_000_000,
        }
    }
}

/// Contour polygons per duration (lon/lat), nested.
pub fn polygon_bands(
    g: &Graph,
    pieces: &[ReachedPiece],
    center: LatLng,
    durations_s: &[u32],
    o: &PolygonOptions,
) -> Vec<MultiPolygon<f64>> {
    let max = durations_s.iter().copied().max().unwrap_or(0) as f32;
    let proj = LocalProjection::new(center);
    let mut cell = o.cell_m.max(1.0);

    let mut samples: Vec<([f64; 2], f32)> = Vec::new();
    sample_pieces(g, pieces, cell / 2.0, max, |p, t| {
        samples.push((proj.project(p), t))
    });
    if samples.is_empty() {
        return durations_s.iter().map(|_| MultiPolygon(vec![])).collect();
    }
    let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for (p, _) in &samples {
        x0 = x0.min(p[0]);
        y0 = y0.min(p[1]);
        x1 = x1.max(p[0]);
        y1 = y1.max(p[1]);
    }
    let pad = o.buffer_m;
    let dims = |cell: f64| {
        (
            ((x1 - x0 + 2.0 * pad) / cell).ceil() as usize + 4,
            ((y1 - y0 + 2.0 * pad) / cell).ceil() as usize + 4,
        )
    };
    while {
        let (nx, ny) = dims(cell);
        nx * ny > o.max_cells
    } {
        cell *= 1.5;
    }
    let (nx, ny) = dims(cell);
    let gx0 = x0 - pad - 2.0 * cell;
    let gy0 = y0 - pad - 2.0 * cell;

    const UNREACHED: f64 = 1e9;
    let mut grid = vec![UNREACHED; nx * ny];
    for (p, t) in &samples {
        let r = o
            .buffer_m
            .min((max - t) as f64 * o.walk_mps)
            .max(cell * 0.75);
        let (ci, cj) = ((p[0] - gx0) / cell, (p[1] - gy0) / cell);
        let k = (r / cell).ceil() as isize + 1;
        for dj in -k..=k {
            for di in -k..=k {
                let (i, j) = (ci.floor() as isize + di, cj.floor() as isize + dj);
                if i < 1 || j < 1 || i >= nx as isize - 1 || j >= ny as isize - 1 {
                    continue; // keep a border of unreached cells so rings close
                }
                let (cx, cy) = (gx0 + (i as f64 + 0.5) * cell, gy0 + (j as f64 + 0.5) * cell);
                let d = ((cx - p[0]).powi(2) + (cy - p[1]).powi(2)).sqrt();
                if d <= r {
                    let v = *t as f64 + d / o.walk_mps;
                    let slot = &mut grid[j as usize * nx + i as usize];
                    if v < *slot {
                        *slot = v;
                    }
                }
            }
        }
    }

    // contour computes regions where value >= threshold: negate times.
    let neg: Vec<f64> = grid.iter().map(|v| -v).collect();
    let thresholds: Vec<f64> = durations_s.iter().map(|&d| -(d as f64)).collect();
    let builder = ContourBuilder::new(nx, ny, true)
        .x_origin(gx0)
        .y_origin(gy0)
        .x_step(cell)
        .y_step(cell);
    let contours = match builder.contours(&neg, &thresholds) {
        Ok(c) => c,
        Err(_) => return durations_s.iter().map(|_| MultiPolygon(vec![])).collect(),
    };
    contours
        .into_iter()
        .map(|c| {
            let (mp, _) = c.into_inner();
            let mp = if o.simplify_m > 0.0 {
                mp.simplify(o.simplify_m)
            } else {
                mp
            };
            let unproj = |ls: &LineString<f64>| {
                LineString::new(
                    ls.0.iter()
                        .map(|c| {
                            let p = proj.unproject([c.x, c.y]);
                            Coord { x: p.lng, y: p.lat }
                        })
                        .collect(),
                )
            };
            MultiPolygon(
                mp.0.iter()
                    .filter(|p| p.exterior().0.len() >= 4)
                    .map(|p| {
                        Polygon::new(
                            unproj(p.exterior()),
                            p.interiors().iter().map(unproj).collect(),
                        )
                    })
                    .collect(),
            )
        })
        .collect()
}

/// GeoJSON geometry object for a MultiPolygon.
pub fn to_geojson(mp: &MultiPolygon<f64>) -> String {
    let ring = |ls: &LineString<f64>| {
        ls.0.iter()
            .map(|c| [round6(c.x), round6(c.y)])
            .collect::<Vec<_>>()
    };
    let coords: Vec<Vec<Vec<[f64; 2]>>> =
        mp.0.iter()
            .map(|p| {
                std::iter::once(ring(p.exterior()))
                    .chain(p.interiors().iter().map(ring))
                    .collect()
            })
            .collect();
    serde_json::json!({ "type": "MultiPolygon", "coordinates": coords }).to_string()
}

fn round6(x: f64) -> f64 {
    (x * 1e6).round() / 1e6
}

#[cfg(test)]
mod tests {
    use super::*;
    use geo::{Area, Contains};
    use waypath_core::types::*;
    use waypath_core::{GraphBuilder, RoadSpec};

    /// A straight east-west road 2 km long, reached from its west end at 10 m/s.
    fn line() -> (Graph, Vec<ReachedPiece>, LatLng) {
        let mut b = GraphBuilder::new();
        let a = LatLng::new(-6.2, 106.8);
        let z = LatLng::new(
            -6.2,
            106.8 + 2000.0 / 110_574.0 / (6.2f64.to_radians().cos()),
        );
        let (na, nz) = (b.add_node(a), b.add_node(z));
        b.add_road(&RoadSpec {
            from: na,
            to: nz,
            shape: vec![a, z],
            road_class: RoadClass::Local,
            zone: ZoneType::Rural,
            access_fwd: ACCESS_ALL,
            access_bwd: 0,
            car_kmh: 36,
            moto_kmh: 36,
            width_dm: 50,
            flags: 0,
        });
        let g = b.finish("t").unwrap();
        let len = g.edge(0).length_m;
        (
            g,
            vec![ReachedPiece {
                edge: 0,
                pos_a: 0.0,
                pos_b: 1.0,
                t_a: 0.0,
                t_b: len / 10.0,
            }],
            a,
        )
    }

    #[test]
    fn h3_bands_nest_and_cut() {
        let (g, pieces, a) = line();
        let bands = h3_bands(&g, &pieces, &[60, 120], 10).unwrap();
        assert!(!bands[0].is_empty());
        assert!(bands[0].len() < bands[1].len());
        assert!(bands[0].iter().all(|c| bands[1].binary_search(c).is_ok()));
        let start = u64::from(
            h3o::LatLng::new(a.lat, a.lng)
                .unwrap()
                .to_cell(Resolution::Ten),
        );
        assert!(bands[0].contains(&start));
        assert!(h3_bands(&g, &pieces, &[60], 99).is_err());
    }

    #[test]
    fn polygons_follow_the_road() {
        let (g, pieces, a) = line();
        let o = PolygonOptions {
            cell_m: 25.0,
            buffer_m: 50.0,
            simplify_m: 0.0,
            ..Default::default()
        };
        let bands = polygon_bands(&g, &pieces, a, &[60, 120], &o);
        assert_eq!(bands.len(), 2);
        // 60 s at 10 m/s = 600 m of road: a point 300 m along is inside, 900 m is not.
        let at = |m: f64| {
            geo_types::Point::new(a.lng + m / 110_574.0 / (6.2f64.to_radians().cos()), a.lat)
        };
        assert!(bands[0].contains(&at(300.0)));
        assert!(!bands[0].contains(&at(900.0)));
        assert!(bands[1].contains(&at(900.0)));
        assert!(bands[1].unsigned_area() > bands[0].unsigned_area());
        let gj = to_geojson(&bands[0]);
        assert!(gj.starts_with("{\"coordinates\"") || gj.contains("\"MultiPolygon\""));
    }
}
