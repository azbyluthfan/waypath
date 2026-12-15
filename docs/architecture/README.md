# Architecture

## Crates

The dependency order runs top to bottom: each crate depends only on crates above it.

| Crate | Responsibility | Key modules |
|---|---|---|
| `waypath-core` | Domain types, graph (mmap), snapping, search | `types`, `graph`, `snap`, `search` |
| `waypath-speeds` | Factor table (Parquet), fallback, hot swap, per-road speeds file, per-mode travel time | `factors`, `store`, `road_speeds`, `travel_time` |
| `waypath-geometry` | Isochrone output (H3, contour polygons), per-road H3 cell index, polyline, WKB | `isochrone`, `h3index`, `polyline`, `wkb` |
| `waypath-proto` | `waypath.v1` gRPC definitions; vendored `protoc`, so no system install | `proto/waypath/v1/waypath.proto` |
| `waypath-builder` | OSM admin boundaries to zones; OSM + zones to graph and its OSM keys; edge export; stats | `admin`, `tags`, `osm`, `assemble`, `osm_keys`, `zones`, `export`, `stats` |
| `tripcast` | Part A: OD sampler, planner, provider adapters (HERE, TomTom, simulated), runner, route decomposition, factor fitter, validator, publisher | `sample`, `plan`, `provider`, `flexpoly`, `run`, `decompose`, `fit`, `validate`, `publish`, `store` |
| `waypath-traffic` | Purchased traffic data: import to observations, match onto OSM ways, build per-road speeds | `convert`, `obs`, `matcher`, `links`, `aggregate` |
| `waypath-server` | Validation, traffic planning, tonic service; a synthetic test grid | `config`, `engine`, `service`, `testgrid` |
| `waypath-perf` | Load test over gRPC: centre points in zones, request profiles, closed-loop and open-loop runs, JSON reports | `centers`, `profile`, `run`, `stats` |
| `waypath-viewer` | Map page and route test cases, over the gRPC API; roads layer from the graph file | `web`, `api`, `cases`, `roads`, `static/index.html` |

## Request flow

```
gRPC request
  -> service: reads grpc-timeout, takes a permit (backpressure), runs on the search pool
  -> engine:
       validate (mode, limits, coordinates)  ── errors map to gRPC codes
       plan traffic (free-flow / no data / slot + factor snapshot + road speeds)
       snap to the nearest road usable by the mode
       search (A* + alternatives, or bounded Dijkstra)
       build the response (stats, polyline, H3 / polygons, traffic status, versions)
```

## Runtime

- **Threads:** tokio handles I/O; searches run on a dedicated rayon pool (`search_threads`, defaulting to the core count). Each thread keeps one reusable search workspace whose labels are reset by a generation counter rather than reallocated.
- **Backpressure:** at most `4 x threads` searches can be queued or running; later requests wait.
- **Job queue (optional):** with `[jobs]` set, submissions go to a Redis stream and return at once; each replica pulls a job only when one of its job workers is free, and runs it on the same search pool. See [design/job-queue.md](../design/job-queue.md).
- **Graph:** memory-mapped and immutable, so processes on the same host share pages. At startup the server builds the snapping index (a packed R-tree of road geometry boxes, 132 MB for Java) and, for each mode, finds the largest strongly connected part of the network; with the H3 road index it is ready in about 5 s for Java, and builds its landmarks in the background in about 12 s more. Heap in use once ready: about 0.6 GB besides the mapped graph.
- **Snapping:** points snap to the nearest road on the mode's main network. A disconnected road (inside a park, a gated estate, a one-way trap) is used only when nothing on the main network is within `snap_radius_m`. Code: `core/src/components.rs`, `core/src/snap.rs`.
- **H3 road index:** the H3 cells of every road at the configured resolutions, built at startup (Java, resolution 9: 2.4 s, 122 MB). H3 isochrones at those resolutions look cells up instead of sampling; other resolutions sample.
- **Road speeds:** loaded at startup and checked against the graph version; a file built for another graph is refused. See [traffic-import.md](../design/traffic-import.md).
- **Factors:** held in an `ArcSwap`. Each request takes a snapshot, so a reload never changes a search that is already running. See [operations](../operations/README.md#traffic-factors).
- **Observability:** one structured log line per request (RPC, mode, edges settled, latency). A metrics exporter is not done yet ([roadmap](../reference/roadmap.md)).

## Deeper

- Job queue for bursts: [design/job-queue.md](../design/job-queue.md)
- Road and access rules: [design/road-rules.md](../design/road-rules.md)
- Search algorithms: [design/algorithms.md](../design/algorithms.md)
- Graph file layout: [design/graph-format.md](../design/graph-format.md)
