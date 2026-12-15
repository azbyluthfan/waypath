# Deviations from the design spec

| Spec | Implementation | Why |
|---|---|---|
| B3: one shared topology with one-way flags | A separate access mask per **direction** of each segment | One-way rules differ by mode (walk ignores them, cycle has exceptions, motorbike contraflow is optional). See [road-rules.md](../design/road-rules.md#4-one-way-per-mode) |
| B3: access rules by tag only | Also road **width** (tagged, lanes, alley, `maxwidth`) and **barriers** | Gangs: car vs motorbike road choice. See [road-rules.md](../design/road-rules.md#3-road-width) |
| B3: edge-based graph for turn restrictions | Edge-based **search** over the plain directed graph | Same exactness, no expanded graph to build or store |
| B3: restrictions | Per-mode variants (`restriction:motorcar`, `restriction:motorcycle`, `except=`); the direction of `no_left_turn` etc. is resolved by angle when the to-way continues through the junction | OSM tagging in practice |
| Crates: snapping with an R-tree (`rstar`) | A packed R-tree of one box per road geometry, written for Waypath; exact distance from the mapped points | An `rstar` tree of 25 M segments took 1.8 GB of heap and most of a 30 s startup for Java; this takes 132 MB and 2 s, at about 7.5 µs per snap |
| B5: bidirectional A* | Unidirectional A* | Simpler and exact with turn bans; CCH or bidirectional search comes later if benchmarks need it |
| A3: zone lookup via H3 res-7 cells | Point-in-polygon at edge midpoints, from GeoParquet polygons (exact, with an R-tree over boundary segments) | Offline only; avoids a separate cell table and fuzzy edges at boundaries |
| A3: zones from kota/kabupaten, "kecamatan where needed" | Whole kabupaten/kota from OSM `admin_level=5`, mapped by a rules file | No kecamatan split yet: big kabupaten such as Bogor are one zone |
| B4: fallback "parent cell as published by the fitter" | Parent = `zone_type="*"` rows, then adjacent slots, resolved at load time | Defines the contract with Tripcast |
| B7: `TrafficStatus` | Added `TRAFFIC_NOT_APPLICABLE` (walk, cycle) | Avoids reporting "free-flow requested" when it wasn't |
| B7: `IsochroneResponse` | Added `error` (BatchIsochrone items) | One bad center must not end the stream |
| B7: `InfoResponse` | Added `factor_status`, coverage, limits | The spec asks for load failures to be visible in `Info` |
| B7: `GeometryFormat` unspecified | Treated as H3 | Cheapest format and the natural one for grid scoring |
| A6 [1], [5]: Valhalla | Not used | Waypath's own graph is the baseline: Tripcast matches provider routes onto it with the traffic importer's corridor matcher (whole route first, then the longest matching runs around spots that disagree with our map), not an HMM. See [tripcast.md](../design/tripcast.md#24-decompose-a6-5) |
| A7: PostgreSQL or DuckDB tables | Files: `pairs.parquet` (GeoParquet), `jobs.parquet`, append-only `calls.jsonl`, factor table + manifest | Small volume; an append-only log is the simplest crash-safe record of paid calls |
| A6 [3]: next occurrence of the day type | Also skips configured dates (holidays) and spreads Mon-Thu jobs over the four days | Holiday traffic is not typical |
| A6 [6]: constrained least squares with smoothness and parent fallback | Two stages (class over all zones, then zone cells pulled to it), Huber weights, penalties in units of one whole-route observation | Collinear and sparse cells, and odd provider routes ([why](../design/tripcast.md#25-fit-a6-6)) |
| A4: Google Routes for spot checks | No adapter | Spot checks only, never factor input; not needed to run the pipeline |
| A6 [9]: ping pipeline | Not built | No ping data |
| Not in spec: purchased traffic data | `waypath-traffic` imports provider exports, matches them onto OSM ways and builds per-road speeds; the server uses them before the factor table | Lets owners of TomTom/HERE data use it without Tripcast. See [traffic-import.md](../design/traffic-import.md) |
| B7: `TrafficInfo`, `Versions` | Added `road_speed_share` and `road_speeds_version` | Shows how much of a route used per-road speeds |
| Stable road ids | Traffic links keyed by OSM (way, part, direction), not by Overture GERS or a Waypath registry | GERS ids churn (about 1,000-1,500 of 389 k Jakarta segments a month) with no published lineage; a registry is deferred until a second base map exists |
| A9: walking speed 4.8 km/h | 4.4 km/h (`walk_kmh`, `offroad_kmh`) | Closer to Google's walking times in Jakarta and Surabaya spot checks |
| A9: motorbike speeds | Builder multiplies every motorbike free-flow speed by `motorbike_calibration` (0.83) | Calibrated against HERE scooter routes; the uncalibrated table was too fast |
