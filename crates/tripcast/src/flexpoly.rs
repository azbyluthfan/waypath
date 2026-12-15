//! Decoder for HERE's flexible polyline encoding (used by Routing v8).
//!
//! Format: a version varint (1), a header varint (precision in bits 0-3,
//! third-dimension type in bits 4-6, its precision in bits 7-10), then
//! zigzag-encoded deltas of lat, lng (and the third dimension if present).
//! Varints use 5 data bits per character of a URL-safe base64 alphabet.

use waypath_core::LatLng;

const ALPHABET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";

fn value(c: u8) -> Option<u64> {
    ALPHABET.iter().position(|&a| a == c).map(|p| p as u64)
}

struct Reader<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl Reader<'_> {
    fn unsigned(&mut self) -> Result<u64, String> {
        let (mut result, mut shift) = (0u64, 0u32);
        loop {
            let c = *self
                .bytes
                .get(self.pos)
                .ok_or("flexible polyline: truncated value")?;
            self.pos += 1;
            let v = value(c)
                .ok_or_else(|| format!("flexible polyline: bad character {:?}", c as char))?;
            if shift > 60 {
                return Err("flexible polyline: value too long".into());
            }
            result |= (v & 0x1F) << shift;
            if v & 0x20 == 0 {
                return Ok(result);
            }
            shift += 5;
        }
    }

    fn signed(&mut self) -> Result<i64, String> {
        let u = self.unsigned()?;
        Ok(if u & 1 == 1 {
            !((u >> 1) as i64)
        } else {
            (u >> 1) as i64
        })
    }

    fn done(&self) -> bool {
        self.pos >= self.bytes.len()
    }
}

/// Decodes to lat/lng points (any third dimension is dropped).
pub fn decode(s: &str) -> Result<Vec<LatLng>, String> {
    let mut r = Reader {
        bytes: s.as_bytes(),
        pos: 0,
    };
    let version = r.unsigned()?;
    if version != 1 {
        return Err(format!(
            "flexible polyline: version {version} not supported"
        ));
    }
    let header = r.unsigned()?;
    let precision = (header & 15) as i32;
    let third = (header >> 4) & 7;
    let scale = 10f64.powi(precision);
    let (mut lat, mut lng) = (0i64, 0i64);
    let mut out = Vec::new();
    while !r.done() {
        lat += r.signed()?;
        lng += r.signed()?;
        if third != 0 {
            r.signed()?;
        }
        out.push(LatLng::new(lat as f64 / scale, lng as f64 / scale));
    }
    Ok(out)
}

/// Encodes lat/lng points (2D) at `precision` decimal digits; for tests and
/// the simulated provider.
pub fn encode(points: &[LatLng], precision: u32) -> String {
    fn unsigned(mut v: u64, out: &mut String) {
        while v >= 0x20 {
            out.push(ALPHABET[((v & 0x1F) | 0x20) as usize] as char);
            v >>= 5;
        }
        out.push(ALPHABET[v as usize] as char);
    }
    fn signed(v: i64, out: &mut String) {
        let u = if v < 0 {
            !((v as u64) << 1)
        } else {
            (v as u64) << 1
        };
        unsigned(u, out);
    }
    let mut out = String::new();
    unsigned(1, &mut out);
    unsigned(precision as u64 & 15, &mut out);
    let scale = 10f64.powi(precision as i32);
    let (mut plat, mut plng) = (0i64, 0i64);
    for p in points {
        let (lat, lng) = (
            (p.lat * scale).round() as i64,
            (p.lng * scale).round() as i64,
        );
        signed(lat - plat, &mut out);
        signed(lng - plng, &mut out);
        (plat, plng) = (lat, lng);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_reference_example() {
        // Example from HERE's flexible-polyline README.
        let pts = decode("BFoz5xJ67i1B1B7PzIhaxL7Y").unwrap();
        let want = [
            (50.10228, 8.69821),
            (50.10201, 8.69567),
            (50.10063, 8.69150),
            (50.09878, 8.68752),
        ];
        assert_eq!(pts.len(), want.len());
        for (p, (la, ln)) in pts.iter().zip(want) {
            assert!(
                (p.lat - la).abs() < 1e-9 && (p.lng - ln).abs() < 1e-9,
                "{p:?}"
            );
        }
        assert_eq!(encode(&pts, 5), "BFoz5xJ67i1B1B7PzIhaxL7Y");
    }

    #[test]
    fn roundtrip_and_errors() {
        let pts = vec![
            LatLng::new(-6.175392, 106.827153),
            LatLng::new(-6.2, 106.8),
            LatLng::new(-7.25, 112.75),
        ];
        let back = decode(&encode(&pts, 6)).unwrap();
        for (a, b) in pts.iter().zip(&back) {
            assert!((a.lat - b.lat).abs() < 1e-9 && (a.lng - b.lng).abs() < 1e-9);
        }
        assert!(decode("").is_err());
        assert!(decode("B!").is_err());
        assert!(decode("CF").is_err()); // version 2
    }
}
