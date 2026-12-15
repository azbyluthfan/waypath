//! Minimal WKB reading and writing (2D; Z/M ordinates are read and dropped).
//! Coordinates are (x = longitude, y = latitude), as GeoParquet and GeoJSON expect.

use geo_types::{Coord, LineString, MultiPolygon, Polygon};

struct Reader<'a> {
    b: &'a [u8],
    pos: usize,
    le: bool,
}

impl Reader<'_> {
    fn bytes<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let s = self.b.get(self.pos..self.pos + N).ok_or("truncated WKB")?;
        self.pos += N;
        Ok(s.try_into().unwrap())
    }
    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.bytes::<1>()?[0])
    }
    fn u32(&mut self) -> Result<u32, String> {
        let b = self.bytes::<4>()?;
        Ok(if self.le {
            u32::from_le_bytes(b)
        } else {
            u32::from_be_bytes(b)
        })
    }
    fn f64(&mut self) -> Result<f64, String> {
        let b = self.bytes::<8>()?;
        Ok(if self.le {
            f64::from_le_bytes(b)
        } else {
            f64::from_be_bytes(b)
        })
    }

    /// Reads a geometry header; returns (base type, dimensions).
    fn header(&mut self) -> Result<(u32, usize), String> {
        self.le = match self.u8()? {
            0 => false,
            1 => true,
            x => return Err(format!("bad WKB byte order {x}")),
        };
        let t = self.u32()?;
        let (mut z, mut m) = (t & 0x8000_0000 != 0, t & 0x4000_0000 != 0);
        if t & 0x2000_0000 != 0 {
            self.u32()?; // EWKB SRID
        }
        let iso = t & 0x0FFF_FFFF;
        match iso / 1000 {
            1 => z = true,
            2 => m = true,
            3 => (z, m) = (true, true),
            _ => {}
        }
        Ok((iso % 1000, 2 + z as usize + m as usize))
    }

    fn ring(&mut self, dims: usize) -> Result<LineString<f64>, String> {
        let n = self.u32()? as usize;
        if n > self.b.len() / 16 {
            return Err("WKB point count exceeds buffer".into());
        }
        let mut pts = Vec::with_capacity(n);
        for _ in 0..n {
            let x = self.f64()?;
            let y = self.f64()?;
            for _ in 2..dims {
                self.f64()?;
            }
            pts.push(Coord { x, y });
        }
        Ok(LineString::new(pts))
    }

    fn polygon_body(&mut self, dims: usize) -> Result<Polygon<f64>, String> {
        let n = self.u32()? as usize;
        if n == 0 {
            return Ok(Polygon::new(LineString::new(vec![]), vec![]));
        }
        let ext = self.ring(dims)?;
        let mut holes = Vec::with_capacity(n - 1);
        for _ in 1..n {
            holes.push(self.ring(dims)?);
        }
        Ok(Polygon::new(ext, holes))
    }
}

/// Reads a LineString (a MultiLineString with exactly one part is accepted too).
pub fn read_linestring(b: &[u8]) -> Result<LineString<f64>, String> {
    let mut r = Reader {
        b,
        pos: 0,
        le: true,
    };
    let (t, dims) = r.header()?;
    match t {
        2 => r.ring(dims),
        5 => {
            if r.u32()? != 1 {
                return Err("MultiLineString with more than one part".into());
            }
            let (t, dims) = r.header()?;
            if t != 2 {
                return Err(format!("expected LineString part, got WKB type {t}"));
            }
            r.ring(dims)
        }
        t => Err(format!("expected LineString, got WKB type {t}")),
    }
}

/// Reads a Polygon or MultiPolygon as a MultiPolygon.
pub fn read_multipolygon(b: &[u8]) -> Result<MultiPolygon<f64>, String> {
    let mut r = Reader {
        b,
        pos: 0,
        le: true,
    };
    let (t, dims) = r.header()?;
    match t {
        3 => Ok(MultiPolygon(vec![r.polygon_body(dims)?])),
        6 => {
            let n = r.u32()? as usize;
            let mut polys = Vec::with_capacity(n.min(1 << 16));
            for _ in 0..n {
                let (t2, d2) = r.header()?;
                if t2 != 3 {
                    return Err(format!("MultiPolygon member of type {t2}"));
                }
                polys.push(r.polygon_body(d2)?);
            }
            Ok(MultiPolygon(polys))
        }
        other => Err(format!(
            "expected Polygon or MultiPolygon, got WKB type {other}"
        )),
    }
}

fn put_coords(out: &mut Vec<u8>, ls: &LineString<f64>) {
    out.extend_from_slice(&(ls.0.len() as u32).to_le_bytes());
    for c in &ls.0 {
        out.extend_from_slice(&c.x.to_le_bytes());
        out.extend_from_slice(&c.y.to_le_bytes());
    }
}

pub fn write_linestring(ls: &LineString<f64>) -> Vec<u8> {
    let mut out = vec![1u8];
    out.extend_from_slice(&2u32.to_le_bytes());
    put_coords(&mut out, ls);
    out
}

fn write_polygon_into(out: &mut Vec<u8>, p: &Polygon<f64>) {
    out.push(1);
    out.extend_from_slice(&3u32.to_le_bytes());
    let rings = 1 + p.interiors().len();
    out.extend_from_slice(&(rings as u32).to_le_bytes());
    put_coords(out, p.exterior());
    for h in p.interiors() {
        put_coords(out, h);
    }
}

pub fn write_polygon(p: &Polygon<f64>) -> Vec<u8> {
    let mut out = Vec::new();
    write_polygon_into(&mut out, p);
    out
}

pub fn write_multipolygon(mp: &MultiPolygon<f64>) -> Vec<u8> {
    let mut out = vec![1u8];
    out.extend_from_slice(&6u32.to_le_bytes());
    out.extend_from_slice(&(mp.0.len() as u32).to_le_bytes());
    for p in &mp.0 {
        write_polygon_into(&mut out, p);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use geo_types::polygon;

    #[test]
    fn roundtrip() {
        let p = polygon![(x: 0.0, y: 0.0), (x: 1.0, y: 0.0), (x: 1.0, y: 1.0), (x: 0.0, y: 0.0)];
        let mp = MultiPolygon(vec![p.clone(), p.clone()]);
        assert_eq!(read_multipolygon(&write_multipolygon(&mp)).unwrap(), mp);
        assert_eq!(
            read_multipolygon(&write_polygon(&p)).unwrap(),
            MultiPolygon(vec![p])
        );
        assert!(read_multipolygon(&write_linestring(&LineString::new(vec![]))).is_err());
        assert!(read_multipolygon(&[1, 3, 0]).is_err());
    }

    #[test]
    fn reads_iso_z_polygon() {
        let mut b = vec![1u8];
        b.extend_from_slice(&1003u32.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        b.extend_from_slice(&4u32.to_le_bytes());
        for (x, y) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (0.0, 0.0)] {
            for v in [x, y, 9.0f64] {
                b.extend_from_slice(&v.to_le_bytes());
            }
        }
        let mp = read_multipolygon(&b).unwrap();
        assert_eq!(mp.0[0].exterior().0.len(), 4);
        assert_eq!(mp.0[0].exterior().0[1], Coord { x: 1.0, y: 0.0 });
    }
}
