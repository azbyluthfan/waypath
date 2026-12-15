# Algorithms

## Summary

| Task | Algorithm | Code |
|---|---|---|
| Fastest path | Edge-based A*, heuristic = the larger of straight-line distance / max mode speed and the landmark bound (car, motorbike) | `core/src/search/route.rs`, `landmarks.rs` |
| Top-K paths | Penalty method on top of A* | same |
| Isochrone | Edge-based bounded Dijkstra, forward (outbound) or backward (inbound) | `core/src/search/isochrone.rs` |
| Output | H3 sampling, or raster + marching squares + Douglas-Peucker | `geometry/src/isochrone.rs` |

## Edge-based search

Labels belong to **directed edges**, not nodes: "time at the head of this edge" (forward), or "time from the tail of this edge to the target" (backward). Relaxing from edge `e` to edge `o` checks `turn_allowed(e, o, mode)`. This gives exact turn restrictions without building a separate turn-expanded graph, and the same code serves every mode (walk and cycle skip the turn check).

Start and end points sit *inside* edges (snapped position `pos` in 0..1), so the first and last edges are partial.

## Landmarks (ALT)

The straight-line bound is weak on Java: roads bend around coasts and mountains, and it must assume the fastest toll speed everywhere. Landmarks give a tighter bound from precomputed times.

- **Metric:** every directed edge at the fastest speed the loaded data can give a car or motorbike on it: its free-flow speed x the highest factor it has over all 80 slots (its own per-road values, else its zone x class row of the factor table), and never below free-flow. No car or motorbike search on the same data can be faster, and alternative penalties only add time, so the bound holds for every such request. Access, one-way and turn rules are ignored, which only lowers it. Walk and cycle keep the straight-line bound.
- **Landmarks:** 8 by default (`landmarks` in the server config, 0 = off), picked far apart (each the node farthest from those already picked). For each, the time from it to every node and from every node to it, in whole seconds (`u16`); each bound subtracts one second for the rounding.
- **Bound** from node `v` to target `t`: the largest over landmarks of `d(L,t) - d(L,v)` and `d(v,L) - d(t,L)`; for an endpoint inside an edge, towards that edge's tail. The search uses the larger of this and the straight-line bound.
- **Built by the server** in the background at startup and after each factor reload (8 s for Java, 150 MB); until they are ready, or for a search on a different factor table, searches run without them. Results are identical either way.
- **Why not tighter:** a free-flow request must stay valid, so the metric allows factor 1, while peak traffic runs about 0.65: bounds reach about half the true time. Separate sets per mode measured no tighter on Java.

## Top-K alternatives (penalty method)

1. Find the fastest path P1.
2. Multiply the cost of every road segment on each path found by `alternative_penalty` (1.4), up to 1.4² per segment, and search again. Each search stops at 1.4² x `max_stretch` x P1's time: no acceptable alternative can cost more with its penalties. (Compounding without a limit made searches explode where every alternative must share one road, such as a single access road: up to 3.5 s for a 10 km trip.)
3. Accept a candidate only if:
   - its shared length with every accepted path is at most `max_overlap` (default 0.6) of its own length, and
   - its true duration is at most `max_stretch` (default 1.3) x P1.
4. Stop at `max_paths` accepted paths or `alternative_max_iterations` searches.
5. Rank by true (unpenalised) duration. Each path reports `overlap_with_best`.

Overlap is measured per road segment, in both directions, so going back and forth on the same street counts as overlap.

## Isochrones

- Bounded Dijkstra up to the largest requested duration. Multiple durations share one search and are returned as nested bands.
- **Outbound** expands outgoing edges; **inbound** expands incoming edges, checking turns from the incoming edge to the current one.
- Every edge whose near end is within the budget becomes a *piece* with linear time along it. **Partial edges** are cut where time reaches each duration, so contours don't jump between intersections.

### H3 output

Points are sampled along the pieces (spacing = H3 edge length / 3). Each cell keeps the minimum time, and a band contains the cells with time <= T. Sorted cell ids are returned.

### Polygon output

1. Sample the pieces every half cell onto a grid in a local metric projection. The cell is 50 m when the center is in a metro zone, 100 m elsewhere.
2. Add an off-road buffer: a cell gets `t + distance / walking speed`, within `min(buffer_m, remaining time x walking speed)`.
3. Run marching squares at each duration (the `contour` crate), which keeps holes.
4. Apply Douglas-Peucker with `simplify_tolerance_m` (default 20 m), and convert back to lon/lat.
5. Encode as a GeoJSON or WKB MultiPolygon.

## Known limits (v1)

- Long routes with alternatives are slow: each alternative is a full search. See [performance](#performance).
- The slot is static for the whole search (design v1); long trips crossing a peak boundary use the departure slot.
- On the center edge, the part behind the start point is reached only through the opposite direction of the road (when one exists), not by looping around the block.

## Performance

Route latency in process on the Java graph (8-core M1, one request at a time), Tuesday 17:30 with traffic, 25 random city origins per band, p50 / p95 in ms (`bench_route` example):

| Band | Car, fastest path only | Car, up to 3 paths | Motorbike, up to 3 paths |
|---|---|---|---|
| 5-20 km | 21 / 127 | about 150 / 1,500 | 85 / 400 |
| 20-80 km | 96 / 364 | 555 / 1,400 | 1,000 / 2,000 |
| 80-250 km | 323 / 768 | 2,000 / 7,900 | 1,860 / 5,300 |

Landmarks cut single-path search time by about 30% at the median; the penalty limit removed the worst short-trip cases (motorbike 5-20 km p95 from 1.3 s to 0.4 s). Long routes with alternatives still need several full searches; meeting sub-second times there needs a hierarchy (contraction hierarchies, customizable per traffic slot), a separate project.

