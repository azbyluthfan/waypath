# Traffic import

How purchased traffic data (TomTom, HERE, any provider) gets into Waypath. Code: `crates/waypath-traffic`. Commands: [operations](../operations/README.md#5-import-traffic-data).

## 1. Summary

```
provider export ──import──> observations.parquet ──match──> links.parquet ──build-speeds──> road_speeds.bin ──> server
 (CSV / GeoJSON)            durable, provider-neutral        keyed by OSM way,               one graph build     per road, per slot
                            GeoParquet                       part and direction                                 + factors.parquet (refit)
```

- **Observations** are the durable copy: the provider's speeds in one provider-neutral format, with each segment's geometry. Everything after them can be rebuilt.
- **Links** say which part of which OSM way, in which direction, each provider segment covers. They do not use graph ids, so they survive graph rebuilds.
- **Road speeds** are a speed factor per directed edge and weekly slot, for one graph build. The server uses them first, then the factor table, then free-flow.

There is no standard traffic data format to adopt: every provider has its own export, segment ids and road network. So Waypath defines one input format, matches it onto its own graph, and keeps per-road speeds, the closest thing to the raw data.

## 2. Identity: why links are keyed by OSM way

| Id | Stable across | Used for |
|---|---|---|
| Graph edge / geometry id | nothing: array positions, they change on every build | the server's lookups (road speeds file) |
| OSM `(way id, part of the way, direction)` | graph rebuilds and OSM updates where that way still exists | links |
| Provider segment id | that provider's map release | observations |
| Geometry | any map | re-matching when a link no longer resolves |

A link records the covered part of a way as fractions of the way's length (`way_from`, `way_to`) plus `way_forward` (travel follows the way's node order). [`OsmIndex::resolve`](../../crates/waypath-traffic/src/links.rs) places it on any graph whose OSM keys file has that way: it collects the way's geometries overlapping the range and picks the edge in the travel direction. A link stops resolving when the way is gone, the covered part no longer exists in full, or the direction is closed to the mode (a one-way flipped). Those segments are matched again from their geometry.

The graph builder writes `<graph>.osmkeys.parquet` next to every graph: one row per geometry with `way_id`, `from_node`, `to_node`, `way_from`, `way_to`, `way_length_m`.

**Deferred: a Waypath-owned stable id.** A registry of Waypath road ids, linked to each source's ids (OSM, provider X, provider Y), is the end state when a second base map is used or matches are corrected by hand at scale. Until then the OSM key is the stable id. Overture's GERS ids were tested as that id on Jakarta and rejected for now: in Jakarta about 1,000-1,500 of 389 k segment ids were removed or added per month, and Overture publishes no lineage linking old ids to new ones (see [deviations](../reference/deviations.md)).

## 3. Observations

One row = one provider segment, one direction, one weekly time window, one vehicle class. The format is GeoParquet; columns in [data-formats.md](data-formats.md#traffic-observations-geoparquet).

- **Time windows** are local WIB. A day mask (Mon..Sun) plus `[start_min, end_min)`. `import --utc-offset-hours 7` converts UTC input, rotating days and splitting windows that cross midnight.
- **Value:** a travel time over the segment or a speed; a time wins if both are given. `samples` is the evidence behind it (missing counts as 1).
- **Vehicle class:** `all` (mixed traffic, used as car), `car`, `motorbike`.
- **Hints:** `road_class` (the provider's class mapped to Waypath's) and `osm_way_ids` (when the provider's map is OSM-based, as TomTom's Orbis and Overture are). Both make matching much more reliable (section 4).
- **Licence:** every row carries `source`, `source_release` and `licence_id`. `purge --source X` removes a source; rebuilding links and road speeds then removes every trace of it. The road speeds file lists the sources it was built from.

The generic converter reads CSV (WKT geometry) or GeoJSON whose fields have these names. A provider export only needs its columns renamed and its road classes mapped. Provider-specific converters (TomTom Traffic Stats, HERE Traffic Patterns) wait for sample exports.

## 4. Matching

Per segment and direction ([`matcher.rs`](../../crates/waypath-traffic/src/matcher.rs)):

1. **Corridor:** road geometries lying entirely within `buffer_m` (20 m) of the provider line, plus the roads its two ends snap to. With `osm_way_ids`, only those ways are tried first.
2. **Ends:** roads within 25 m of the first and last point whose travel direction at that point is within 50° of the segment's heading (taken from the point exactly 30 m along the line, so a turn just before the end does not swing it). A candidate must be nearer its own end than the other end (short segments). The heading keeps the two carriageways of a divided road apart.
3. **Path:** shortest path by distance inside the corridor, obeying the mode's access, one-way and turn rules. Roads not of the hinted class cost twice their length.
4. **Checks:**
   - Length within 0.85-1.2 of the segment's (or within 5 m): else `length_mismatch`.
   - With a class hint, the class carrying most of the path must be compatible: toll only with toll, others within one class. Else `class_mismatch`. This stops a toll segment's closed direction from landing on the road under it.
   - **Ambiguity:** a second search avoids the first path's roads. If it costs at most 1.15x as much, the match is `low` confidence. Low-confidence links are kept but not used for speeds unless `--include-low-confidence`.
5. **Mode:** `car` rows match for car; `motorbike` rows for motorbike; `all` rows for car, falling back to motorbike where no car road exists (gangs). A mixed-traffic observation matched for motorbike counts as motorbike data.

Matching runs in parallel. `match --previous links.parquet` keeps every segment whose links still resolve on the new graph (manual links always win) and matches the rest afresh.

### Measured: Jakarta, Overture segments as stand-in provider data

Overture road segments for DKI Jakarta (376 k segments, 753 k segment-directions, every one sent as two-way) were matched onto the Java graph of 2026-12-12. Their geometry comes from another pipeline and their splits differ from ours; the speeds were made up.

| | Value |
|---|---|
| Time | 28-37 s, 4 GB, Apple Silicon |
| Segment-directions matched | 76% (high 73.5%, low 3%) |
| Unmatched: `no_end_candidates` | 122 k. Sampled cases: segments with no road usable by car or motorbike nearby in Waypath (not routable in OSM, or newer than the extract), and the closed direction of one-way roads |
| Unmatched: `length_mismatch` / `no_path_in_corridor` / `class_mismatch` | 47 k / 8 k / 1 k |
| `build-speeds` | 5 s; 454 k edges with car values, 130 k with motorbike values; file 96 MB |

Share of segments matched in at least one direction, and share of length matched with high confidence, on a 29 k sample:

| Class hint | none | class | class + OSM way ids |
|---|---|---|---|
| toll | 87% / 81% | 87% / 84% | 88% / 91% |
| arterial | 85% / 71% | 87% / 82% | 89% / 95% |
| collector | 89% / 86% | 90% / 90% | 91% / 91% |
| local | 81% / 78% | 81% / 78% | 82% / 82% |

Without OSM ids, a quarter to half of toll segments come out low-confidence. These are real ambiguities: elevated toll roads stacked over at-grade ones (Jakarta-Cikampek and the elevated MBZ, Cawang), where both are toll and in the same direction. OSM way ids resolve them; without ids, road level (z-level / OSM `layer`) is the missing signal ([roadmap](../reference/roadmap.md)).

## 5. Aggregation

[`aggregate.rs`](../../crates/waypath-traffic/src/aggregate.rs), per observation row:

- **Segment factor** = Waypath free-flow seconds per metre over the matched roads / observed seconds per metre. Using per-metre rates means a length difference between the provider's segment and the matched roads does not bias it. Factors are relative to **Waypath's** free-flow, so the server's meaning of a factor is unchanged.
- Every edge the segment covers gets that factor in every slot its window overlaps, with weight `samples x covered share of the edge x hours of the slot`.
- **Combining:** per edge and slot, a weighted harmonic mean of factors, which equals averaging travel times rather than speeds.
- **Thresholds:** an edge needs at least 50% of its length covered by matched segments (`min_edge_coverage`). An edge-slot needs at least `--min-samples` samples (default 1; raise it for providers that report sample counts).
- **Encoding:** one byte per edge and slot on a log scale from 0.05 to 2.55 (every value within 0.8%). Values outside are clamped and counted (`values_clamped`).
- **Factor table refit:** car values are averaged into zone x class x slot cells (length-weighted harmonic mean), plus all-zone `*` rows. A cell needs 10 edges to be high-confidence. Pass `--factors-out` to write it, and load it as the server's factor table for roads the provider does not cover.

## 6. In the server

Per edge, for car and motorbike with a time given ([travel-time.md](travel-time.md#where-a-factor-comes-from)):

1. The road's own factor for the slot (motorbike: its own value, else derived from the car value).
2. The factor table.
3. Free-flow.

`road_speeds` in the server config is loaded at startup and refused if it was built for another graph (the reason shows in `Info.factor_status`). Responses report `road_speed_share` next to `free_flow_share`, and `Versions.road_speeds_version`.

## 7. Limits and next steps

- **No provider-specific converter yet**: TomTom and HERE exports need sample files to map their columns and time sets exactly.
- **No road level:** stacked roads of the same class need OSM ids or a manual link.
- **Time windows are mapped to slots by overlap**, and the search uses one slot per request (design v1), so a 2-hour trip uses the departure slot throughout.
- **Validation against held-out trips** (are routes with road speeds closer to real travel times?) needs real data; it belongs with Tripcast's holdout validator.
- **Manual links:** links with `method = manual` are honoured and never re-matched, but there is no tool to write them yet; edit the links Parquet.
