# Graph file format (`graph_<ver>.bin`, format 1)

## Summary

The file is a fixed header followed by 9 flat arrays, each 8-byte aligned and little-endian. The server memory-maps it and reads the arrays in place, with no parsing step. The file is validated on open: section bounds, offset arrays, and edge references. Code: `crates/waypath-core/src/graph.rs`.

## Header

| Field | Type |
|---|---|
| magic | `b"WAYPATH\0"` |
| format | u32 (= 1) |
| num_nodes, num_edges, num_geoms, num_shape, num_bans | u32 |
| bbox | f64 x 4 (min_lat, min_lng, max_lat, max_lng) |
| version | 64 bytes, NUL-padded UTF-8 |
| sections | 9 x (offset u64, byte length u64) |

## Sections

| # | Name | Element | Meaning |
|---|---|---|---|
| 0 | coords | `Coord {lat_e7: i32, lng_e7: i32}` | node positions |
| 1 | first_out | u32 x (nodes+1) | out-edges of node n are edge ids `first_out[n]..first_out[n+1]` (edges are sorted by tail) |
| 2 | edges | `EdgeRecord` (28 bytes) | directed edges |
| 3 | first_in | u32 x (nodes+1) | offsets into `in_edges` |
| 4 | in_edges | u32 x edges | reverse adjacency (edge ids by head) |
| 5 | geom_first | u32 x (geoms+1) | offsets into `shape` |
| 6 | shape | `Coord` | geometry points, digitisation order |
| 7 | ban_first | u32 x (edges+1) | offsets into `bans`, by from-edge |
| 8 | bans | `TurnBan {to_edge: u32, modes: u8, pad: [u8;3]}` | banned turns |

## EdgeRecord

| Field | Type | Notes |
|---|---|---|
| tail, head | u32 | node ids |
| length_m | f32 | |
| geom | u32 | geometry id; high bit = geometry runs against this edge |
| twin | u32 | opposite edge of the same segment, or `u32::MAX` |
| road_class, zone | u8 | enum codes (see `core/src/types.rs`) |
| access | u8 | bit per mode: walk 1, cycle 2, motorbike 4, car 8 |
| flags | u8 | bit 0 narrow, bit 1 width tagged |
| car_kmh, moto_kmh | u8 | free-flow speeds |
| width_dm | u16 | estimated width in decimetres |

**Compatibility:** changing any of this means bumping `FORMAT_VERSION`. Older servers will then refuse the file instead of misreading it.
