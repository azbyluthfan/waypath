//! How job results are stored in Redis: smaller than the protobuf the
//! client receives, and decoded back to exactly the same message.
//!
//! - H3 results: the protobuf without its cells, then each band's ring
//!   (cells not in the band inside it), compacted to coarser H3 parents
//!   where a whole parent is in the ring, as sorted delta varints; then zstd.
//! - Polygon results: zstd of the protobuf.
//!
//! On 100 metro centres (car 10/20/30 min at peak, H3 res 9) this is
//! 1.0 KB per result against 18.3 KB of protobuf; 2.4 KB with zstd alone.
//!
//! Layout: one tag byte, then the zstd frame. A value that starts with no
//! known tag is read as plain protobuf (results stored before this format).

use h3o::{CellIndex, Resolution};
use prost::Message;
use std::collections::HashSet;
use waypath_proto::v1 as pb;

const TAG_PROTO: u8 = 1;
const TAG_H3_RINGS: u8 = 2;
const ZSTD_LEVEL: i32 = 3;
/// Decompressed size limit, far above any allowed isochrone.
const MAX_DECODED: usize = 256 << 20;

fn put_varint(mut v: u64, out: &mut Vec<u8>) {
    while v >= 0x80 {
        out.push((v as u8) | 0x80);
        v >>= 7;
    }
    out.push(v as u8);
}

fn get_varint(buf: &[u8], pos: &mut usize) -> Option<u64> {
    let mut v = 0u64;
    for shift in (0..64).step_by(7) {
        let b = *buf.get(*pos)?;
        *pos += 1;
        v |= ((b & 0x7f) as u64) << shift;
        if b < 0x80 {
            return Some(v);
        }
    }
    None
}

/// Encodes a response for storage.
pub fn encode(r: &pb::IsochroneResponse) -> Vec<u8> {
    let has_cells = r.contours.iter().any(|c| !c.h3_cells.is_empty());
    let has_geometry = r.contours.iter().any(|c| !c.geometry.is_empty());
    if has_cells && !has_geometry {
        if let Some(v) = encode_rings(r) {
            return v;
        }
    }
    let mut out = vec![TAG_PROTO];
    out.extend(zstd::bulk::compress(&r.encode_to_vec(), ZSTD_LEVEL).expect("zstd"));
    out
}

fn encode_rings(r: &pb::IsochroneResponse) -> Option<Vec<u8>> {
    let first = r.contours.iter().find_map(|c| c.h3_cells.first())?;
    let res = CellIndex::try_from(*first).ok()?.resolution();
    let mut head = r.clone();
    for c in &mut head.contours {
        c.h3_cells.clear();
    }
    let head = head.encode_to_vec();
    let mut body = Vec::with_capacity(head.len() + 4096);
    put_varint(head.len() as u64, &mut body);
    body.extend(&head);
    body.push(u8::from(res));
    let mut inner: HashSet<u64> = HashSet::new();
    for c in &r.contours {
        let mut ring = Vec::with_capacity(c.h3_cells.len());
        for &x in &c.h3_cells {
            if !inner.contains(&x) {
                let cell = CellIndex::try_from(x).ok()?;
                if cell.resolution() != res {
                    return None; // mixed resolutions: store as protobuf
                }
                ring.push(cell);
            }
        }
        inner.extend(c.h3_cells.iter().copied());
        CellIndex::compact(&mut ring).ok()?;
        let mut ids: Vec<u64> = ring.into_iter().map(u64::from).collect();
        ids.sort_unstable();
        put_varint(ids.len() as u64, &mut body);
        let mut prev = 0u64;
        for x in ids {
            put_varint(x - prev, &mut body);
            prev = x;
        }
    }
    let mut out = vec![TAG_H3_RINGS];
    out.extend(zstd::bulk::compress(&body, ZSTD_LEVEL).ok()?);
    Some(out)
}

/// Decodes a stored value; `None` when it is unreadable.
pub fn decode(v: &[u8]) -> Option<pb::IsochroneResponse> {
    match v.first() {
        Some(&TAG_PROTO) => {
            let raw = zstd::bulk::decompress(&v[1..], MAX_DECODED).ok()?;
            pb::IsochroneResponse::decode(raw.as_slice()).ok()
        }
        Some(&TAG_H3_RINGS) => decode_rings(&zstd::bulk::decompress(&v[1..], MAX_DECODED).ok()?),
        // Protobuf never starts with 0x01 or 0x02 (field number 0).
        _ => pb::IsochroneResponse::decode(v).ok(),
    }
}

fn decode_rings(body: &[u8]) -> Option<pb::IsochroneResponse> {
    let mut pos = 0;
    let n = get_varint(body, &mut pos)? as usize;
    let mut r = pb::IsochroneResponse::decode(body.get(pos..pos + n)?).ok()?;
    pos += n;
    let res = Resolution::try_from(*body.get(pos)?).ok()?;
    pos += 1;
    let mut acc: Vec<u64> = Vec::new();
    for c in &mut r.contours {
        let k = get_varint(body, &mut pos)? as usize;
        let mut prev = 0u64;
        let mut ring = Vec::with_capacity(k);
        for _ in 0..k {
            prev = prev.checked_add(get_varint(body, &mut pos)?)?;
            ring.push(CellIndex::try_from(prev).ok()?);
        }
        acc.extend(CellIndex::uncompact(ring, res).map(u64::from));
        acc.sort_unstable();
        c.h3_cells = acc.clone();
    }
    (pos == body.len()).then_some(r)
}

#[cfg(test)]
mod tests {
    use super::*;
    use h3o::LatLng;

    fn disk(lat: f64, lng: f64, k: u32) -> Vec<u64> {
        let c = LatLng::new(lat, lng).unwrap().to_cell(Resolution::Nine);
        let mut v: Vec<u64> = c
            .grid_disk::<Vec<_>>(k)
            .into_iter()
            .map(u64::from)
            .collect();
        v.sort_unstable();
        v
    }

    fn sample() -> pb::IsochroneResponse {
        pb::IsochroneResponse {
            request_id: "r1".into(),
            contours: [(600, 6), (1200, 15), (1800, 30)]
                .into_iter()
                .map(|(d, k)| pb::Contour {
                    duration_s: d,
                    geometry: vec![],
                    h3_cells: disk(-6.2, 106.82, k),
                })
                .collect(),
            versions: Some(pb::Versions {
                graph_version: "g".into(),
                factor_version: "f".into(),
                road_speeds_version: String::new(),
            }),
            ..Default::default()
        }
    }

    #[test]
    fn h3_results_round_trip_exactly_and_shrink() {
        let r = sample();
        let v = encode(&r);
        assert_eq!(v[0], TAG_H3_RINGS);
        assert_eq!(decode(&v).unwrap(), r);
        assert!(v.len() * 10 < r.encode_to_vec().len(), "{} bytes", v.len());
    }

    #[test]
    fn empty_bands_and_polygons_round_trip() {
        let mut r = sample();
        r.contours[0].h3_cells.clear();
        assert_eq!(decode(&encode(&r)).unwrap(), r);
        let p = pb::IsochroneResponse {
            contours: vec![pb::Contour {
                duration_s: 600,
                geometry: br#"{"type":"MultiPolygon","coordinates":[]}"#.to_vec(),
                h3_cells: vec![],
            }],
            ..Default::default()
        };
        let v = encode(&p);
        assert_eq!(v[0], TAG_PROTO);
        assert_eq!(decode(&v).unwrap(), p);
    }

    #[test]
    fn plain_protobuf_from_before_still_reads() {
        let r = sample();
        assert_eq!(decode(&r.encode_to_vec()).unwrap(), r);
        assert!(decode(&[TAG_H3_RINGS, 1, 2, 3]).is_none());
    }
}
