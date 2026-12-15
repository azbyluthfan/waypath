//! Encoded polyline (Google algorithm) at precision 6.

use waypath_core::LatLng;

pub fn encode6(points: &[LatLng]) -> String {
    let mut out = String::with_capacity(points.len() * 8);
    let (mut plat, mut plng) = (0i64, 0i64);
    for p in points {
        let lat = (p.lat * 1e6).round() as i64;
        let lng = (p.lng * 1e6).round() as i64;
        push(&mut out, lat - plat);
        push(&mut out, lng - plng);
        plat = lat;
        plng = lng;
    }
    out
}

fn push(out: &mut String, v: i64) {
    let mut v = if v < 0 { !(v << 1) } else { v << 1 } as u64;
    while v >= 0x20 {
        out.push(char::from((0x20 | (v & 0x1f)) as u8 + 63));
        v >>= 5;
    }
    out.push(char::from(v as u8 + 63));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_vector() {
        // Classic example from the polyline spec, scaled to precision 6.
        let pts = [
            LatLng::new(38.5, -120.2),
            LatLng::new(40.7, -120.95),
            LatLng::new(43.252, -126.453),
        ];
        assert_eq!(encode6(&pts), "_izlhA~rlgdF_{geC~ywl@_kwzCn`{nI");
    }
}
