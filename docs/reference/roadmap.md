# Roadmap

## Done recently

- **Tripcast Phase 0 with real providers** (2026-12-12): TomTom 4,800 and HERE 960 calls within the free tiers; per-hour multiplier fitted and scaled x1.15; walk and motorbike speeds calibrated against Google spot checks.
- **Per-road historical speeds** (2026-12-14/15): route stretches at 10 slots for 1,616 coverage routes (HERE 306, TomTom 1,310) in metro areas and secondary cities, giving 270,655 road edges a value per slot ([tripcast.md](../design/tripcast.md#27-per-road-speeds-from-route-stretches)).
- **Job queue** for bursts (Redis): submit, watch, deduplicate, admission by estimated wait; per-client turns (`x-client-id`), compact stored results (about 1/18 of protobuf), and survival of a Redis restart with the append-only file ([job-queue.md](../design/job-queue.md)).
- **Route search:** landmarks (ALT) from the loaded traffic data, and a limit on alternative penalties that removed multi-second searches on short trips ([algorithms.md](../design/algorithms.md#landmarks-alt)).
- **Guides** with screenshots for the map viewer, and a gRPC client guide with a runnable example ([guides/](../guides/README.md)).

## Next

1. **Long routes with alternatives** are still 2-8 s for 80-250 km (each alternative is a full search; [numbers](../design/algorithms.md#performance)). Contraction hierarchies customizable per traffic slot (CCH) would bring them under a second; a separate project. Meanwhile, clients that need intercity answers fast can ask for one path.
2. **More per-road coverage:** both free tiers are used for December. Repeat the stretch collection monthly with `--covered` (each month adds roads, not repeats), and add motorbike-specific data if a source appears.
3. **Traffic import with real data** ([traffic-import.md](../design/traffic-import.md#7-limits-and-next-steps)): converters for TomTom Traffic Stats and HERE Traffic Patterns once sample exports exist.

## Parked

- **Kecamatan zones** where whole kabupaten are too coarse (Bogor, Bekasi, Tangerang, Sidoarjo). Per-road speeds now cover the main metro roads, which reduces the need.

## Dropped

- **Partial isochrone bands** (10-minute band before the 30-minute one): the search takes milliseconds; the wait users feel is the queue, which already reports position and estimated wait.

## Later

- Tripcast: ping pipeline if ping data appears; blending Tripcast factors with factors refit from imported traffic data.
- Metrics exporter (Prometheus): per-RPC latency histograms, edges settled, snap failures, factor fallbacks.
- Width model for untagged roads, since width tags are sparse.
- Via-way turn restrictions and `restriction:conditional` (1,618 restriction relations skipped at parse, 113 unmatched).
- Time-dependent slots (design v2).
- A Waypath-owned stable road id registry, once a second base map is used or manual link fixes pile up ([traffic-import.md](../design/traffic-import.md#2-identity-why-links-are-keyed-by-osm-way)).
- Job queue: weights or priority lanes between clients, if equal turns are not enough; a burst test on Kubernetes with several replicas.
- Reach the part of the center edge behind the start point by looping around the block (minor isochrone accuracy).
