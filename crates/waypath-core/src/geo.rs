//! Small geodesy helpers. Java spans about 6-9 degrees south, so a local
//! equirectangular projection is accurate to well under 1% for snapping and
//! rasterisation.

pub const EARTH_RADIUS_M: f64 = 6_371_008.8;

/// A WGS84 coordinate in degrees.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct LatLng {
    pub lat: f64,
    pub lng: f64,
}

impl LatLng {
    pub const fn new(lat: f64, lng: f64) -> Self {
        LatLng { lat, lng }
    }

    pub fn is_valid(&self) -> bool {
        self.lat.is_finite()
            && self.lng.is_finite()
            && (-90.0..=90.0).contains(&self.lat)
            && (-180.0..=180.0).contains(&self.lng)
    }
}

/// Great-circle distance in metres.
pub fn haversine_m(a: LatLng, b: LatLng) -> f64 {
    let (la1, la2) = (a.lat.to_radians(), b.lat.to_radians());
    let dlat = la2 - la1;
    let dlng = (b.lng - a.lng).to_radians();
    let h = (dlat / 2.0).sin().powi(2) + la1.cos() * la2.cos() * (dlng / 2.0).sin().powi(2);
    2.0 * EARTH_RADIUS_M * h.sqrt().min(1.0).asin()
}

/// Linear interpolation between two coordinates (fine at edge scale).
pub fn lerp(a: LatLng, b: LatLng, t: f64) -> LatLng {
    LatLng::new(a.lat + (b.lat - a.lat) * t, a.lng + (b.lng - a.lng) * t)
}

/// Local equirectangular projection to metres around a reference latitude.
#[derive(Clone, Copy, Debug)]
pub struct LocalProjection {
    pub origin: LatLng,
    m_per_deg_lat: f64,
    m_per_deg_lng: f64,
}

impl LocalProjection {
    pub fn new(origin: LatLng) -> Self {
        let m_per_deg_lat = EARTH_RADIUS_M.to_radians();
        LocalProjection {
            origin,
            m_per_deg_lat,
            m_per_deg_lng: m_per_deg_lat * origin.lat.to_radians().cos(),
        }
    }

    #[inline]
    pub fn project(&self, p: LatLng) -> [f64; 2] {
        [
            (p.lng - self.origin.lng) * self.m_per_deg_lng,
            (p.lat - self.origin.lat) * self.m_per_deg_lat,
        ]
    }

    #[inline]
    pub fn unproject(&self, xy: [f64; 2]) -> LatLng {
        LatLng::new(
            self.origin.lat + xy[1] / self.m_per_deg_lat,
            self.origin.lng + xy[0] / self.m_per_deg_lng,
        )
    }
}

/// Closest point on segment `a`-`b` to `p` (all projected); returns (t in 0..=1, squared distance).
pub fn project_on_segment(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> (f64, f64) {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (cx, cy) = (a[0] + t * dx, a[1] + t * dy);
    (t, (p[0] - cx).powi(2) + (p[1] - cy).powi(2))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn haversine_known() {
        // Monas to Bundaran HI, Jakarta: about 2.0 km.
        let d = haversine_m(
            LatLng::new(-6.1754, 106.8272),
            LatLng::new(-6.1950, 106.8230),
        );
        assert!((d - 2_225.0).abs() < 30.0, "{d}");
    }

    #[test]
    fn projection_roundtrip() {
        let p = LocalProjection::new(LatLng::new(-7.0, 110.0));
        let q = LatLng::new(-7.2, 110.3);
        let back = p.unproject(p.project(q));
        assert!((back.lat - q.lat).abs() < 1e-9 && (back.lng - q.lng).abs() < 1e-9);
        let xy = p.project(q);
        let approx = (xy[0].powi(2) + xy[1].powi(2)).sqrt();
        assert!((approx - haversine_m(p.origin, q)).abs() / approx < 0.005);
    }
}
