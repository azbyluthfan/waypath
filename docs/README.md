# Waypath documentation

Read top-down: each level summarises what is below it.

## 1. What it is

Waypath is a routing engine for Java (Part B of the Tripcast/Waypath design). An offline **builder** turns OpenStreetMap data and zone polygons into a compact graph file. A **server** memory-maps that graph and answers gRPC requests for routes and isochrones. Car and motorbike times become traffic-aware by hour of the week from two optional inputs: **per-road speeds** imported from purchased traffic data, and a zone x class **factor table**, fitted by **Tripcast** (Part A) from routing-provider travel times, or refit from imported data.

```
 OSM PBF ─┐
 zones ───┼─> waypath-builder ──> graph_<ver>.bin + osmkeys ──┐
 (GeoParquet)                                                 ├─> waypath-server ──gRPC──> clients
 provider traffic export ─> waypath-traffic ─> road_speeds ───┤
                                             └> factors ───────┤   (both optional)
 routing provider (HERE, TomTom) ─> tripcast ─> factors ───────┘
```

## 2. Where to go next

| You want to... | Read |
|---|---|
| Understand the moving parts | [architecture/](architecture/README.md) |
| Know which roads each mode may use (width, one-way, turns) | [design/road-rules.md](design/road-rules.md) |
| Know how travel times and traffic work | [design/travel-time.md](design/travel-time.md) |
| Fit traffic factors from a routing provider (Part A) | [design/tripcast.md](design/tripcast.md), then [operations: fit traffic factors](operations/README.md#6-fit-traffic-factors-tripcast) |
| Plug in purchased traffic data (TomTom, HERE, ...) | [design/traffic-import.md](design/traffic-import.md), then [operations: import traffic data](operations/README.md#5-import-traffic-data) |
| Absorb request bursts with a queue (Redis) | [design/job-queue.md](design/job-queue.md), then [operations: job queue](operations/README.md#8-job-queue-for-bursts) |
| See what results look like, with screenshots | [guides: map viewer](guides/viewer.md) |
| Integrate a client over gRPC (examples in Rust and Python) | [guides: gRPC client](guides/grpc-client.md) |
| Look up every API field and error | [api/](api/README.md) |
| Build a graph and run the server | [operations/](operations/README.md) |
| See routes on a map, or add a route test case | [operations: view and check routes](operations/README.md#4-view-and-check-routes) |
| See file formats (graph, Parquet, GeoParquet) | [design/data-formats.md](design/data-formats.md), [design/graph-format.md](design/graph-format.md) |
| Compare with the original design and see what is left | [reference/](reference/README.md) |

## 3. Status

**Done:** tested on the full Java OSM extract ([numbers](operations/README.md#2-build-a-graph)). Graph builder, per-mode access rules, free-flow and traffic-aware routing, top-K alternatives, inbound and outbound isochrones (H3 and polygons), batch streaming, hot-reloaded factors, a map viewer whose route test cases also run as a check, and import of purchased traffic data into per-road speeds (tested with stand-in data on Jakarta; no real provider export yet). This covers milestones M1 to M4 of the design, except benchmarking.

**Part A (Tripcast):** built, and run on Java with real TomTom (4,800 calls) and HERE (960 calls) in the Phase 0 pilot ([results](design/tripcast.md#3-measured)). Finding: Waypath's free-flow speeds need calibrating before congestion factors pay off.

**Traffic data:** per-road speeds from HERE historical route stretches on 70,900 Jabodetabek and Surabaya roads, plus a per-hour factor table fitted from TomTom; both within the providers' free tiers ([how](design/tripcast.md#27-per-road-speeds-from-route-stretches)).

**Not done:** see [reference/roadmap.md](reference/roadmap.md).
