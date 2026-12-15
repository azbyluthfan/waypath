# Tripcast: traffic factors from routing providers

Part A of the design ([spec A1-A9](../reference/design-spec.md)). It asks a routing provider (HERE, TomTom) for typical travel times on a stratified sample of trips at every weekly slot, and fits the zone type x road class x slot factor table the server loads. Code: `crates/tripcast`. Commands: [operations](../operations/README.md#6-fit-traffic-factors-tripcast).

## 1. Summary

```
 graph ─> sample ─> pairs.parquet ─> plan ─> jobs.parquet ─> run ─────> calls.jsonl ─> fit ─> factors_<ver>.parquet ─> server
                    (GeoParquet)             (per campaign)   │         (append-only)   │      + manifest.json
                                                provider API ─┘                        └─ validate (80/20 by pair)
                                          (HERE, TomTom, simulated)
                                  each answer: route matched onto our roads,
                                  decomposed into km and free-flow s per (zone, class)
```

- **Waypath's own graph is the baseline**, with no Valhalla. Free-flow times and route matching use exactly what the server routes on, so a factor means "provider time / Waypath free-flow time".
- **Files, not a database** (A7 allows either): the volume is small, and an append-only call log is the simplest crash-safe record of what was paid for.
- **Simulated provider:** routes on the Waypath graph with a known factor table, plus noise and geometry jitter. The whole pipeline can run, and the fitter be checked against the truth, before any API key or cost.

## 2. Steps

### 2.1 Sample (A5, [2])

Per origin zone type and length stratum, `counts` pairs ([config](../../config/tripcast.example.toml)):
1. Origin: a random point on a car road (not `minor`) of that zone type, weighted by road length.
2. Destination: at a random bearing, a straight-line distance aimed at the stratum's band (band / 1.3), snapped to a car road.
3. Kept if Waypath's free-flow car route length falls in the band; up to 40 tries.

Each pair's seed comes from (seed, zone, stratum, index), so a sample repeats exactly. Optional `areas` boxes restrict both ends (the Phase 0 pilot). The report prints pairs found per stratum and route km per (zone, class), which is how well each factor cell will be covered.

### 2.2 Plan (A6 [3])

- **Jobs:** one per (pair, slot, provider) for a campaign. The job id `campaign:provider:pair:slot` makes runs idempotent.
- **Departure:** the slot's midpoint (02:30 for 00:00-05:00), on the first matching day on or after `--start` that is not in `skip_dates`. Holidays and Lebaran weeks are not typical traffic. Mon-Thu jobs are spread over the four days by pair id.
- **Priority:** weekday peaks (06-10, 16-20), then weekday daytime, weekend daytime, and evening and night last. A budget cut keeps the slots that matter most.

### 2.3 Run (A6 [4])

| Concern | Behaviour |
|---|---|
| Pending | Jobs with no `ok` or `no_route` record; failed jobs are retried next run |
| Budget | Every HTTP request counts, retries included. A run stops at `--max-calls`, or at the provider's `monthly_limit`, checked against the **usage ledger** before each request |
| Usage ledger | One file for all campaigns, call logs and runs (`~/.config/waypath/usage.jsonl`). Each request is written and flushed to disk before it is sent, under a file lock, so two runs at once share the count and a crash can only overcount. If the ledger cannot be written, nothing is sent. Months are UTC calendar months; limits sit about 10% under the free tier because the provider's month may start elsewhere and requests made outside Tripcast are not counted |
| Departure | Moved forward by whole weeks if no longer `min_lead_minutes` ahead |
| Retries | 429 (honouring `Retry-After`), timeouts and 5xx, exponential backoff, `max_attempts` |
| Bad API key | Stops the whole run; the key is scrubbed from every logged error |
| Rate | `concurrency` calls in flight, at most `max_per_second` starts |
| Ctrl-C | No new jobs; calls in flight finish and are logged |
| Licence | Route geometry is not stored unless `keep_geometry = true` (A4: retention default 0) |

Adapters:
- **HERE Routing v8:** `/v8/routes?transportMode=car&departureTime=...&return=summary,polyline`; sections summed; flexible polyline decoded. The decoder is checked against HERE's reference example.
- **TomTom Routing:** `/routing/1/calculateRoute/{o}:{d}/json?traffic=true&departAt=...`; `NO_ROUTE_FOUND` is treated as no route.
- Both are tested against mock servers shaped like the public APIs, not the live services. Check the first real calls with `--max-calls 5`.
- Google Routes is not built: the spec allows spot checks only, never factor input.

### 2.4 Decompose (A6 [5])

Each provider route is matched onto Waypath roads with the traffic importer's corridor matcher ([traffic-import.md](traffic-import.md#4-matching)):
1. **Whole route first.** Its ends lie off any stacked road, so it is rarely ambiguous.
2. **If that fails**, some spot of the route disagrees with our map. The route is then matched in the **longest runs** around such spots: from the current point, the longest prefix that still matches (binary search on the line's points), then a skip of `skip_m` (200 m) past the bad spot, and again.
3. A run that is ambiguous counts as unmatched, never guessed. Toll versus arterial is what the factors separate.

Why longest runs, not fixed pieces: a piece cut in the middle of an elevated toll road above an arterial, or of a road with a parallel service road, cannot tell which one it is on. Long runs keep their ends where the roads diverge. On the first real TomTom and HERE routes (Jakarta, Semarang, Surabaya, weekday 07:30), 3 km pieces matched 2 of 10 routes at 90% or more; longest runs match all 10, at 93-100%.

Where real routes disagree with our map (from that check):
- **Roads we close to cars:** OSM ways tagged narrower than 2.5 m (in Surabaya, `width=2` and `width=1.8`) that both providers drive cars on; and small road networks reachable by car only through such roads.
- **One-way:** a one-way arterial in Semarang that both providers drive the other way.

These spots are skipped, which costs 1-7% of a route. If they turn out common, the car width rule ([road-rules.md](road-rules.md)) is the place to revisit.

The call log keeps, per route, km and free-flow seconds per (zone type, road class), the matched share, and the graph version. Observations below `min_coverage` (90%) are not used. Free-flow of the unmatched remainder is filled in pro rata. The fit refuses calls from mixed graph versions unless told otherwise, since free-flow speeds may differ between builds.

### 2.5 Fit (A6 [6])

```
observed_s  ~  sum over cells c of  free_flow_s(c) / factor(c, slot)
```

Fitted as linear least squares in `x = 1/factor`, on relative error, per day type with all 20 slots together:

| Element | Choice | Why |
|---|---|---|
| Bounds | factor in [0.1, 1.2] | Spec |
| Stage 1 | one factor per (class, slot) over all zones | The `*` parent rows the server falls back to |
| Stage 2 | per (zone, class, slot), pulled towards its stage-1 value (`ridge`) | Sparse or collinear cells stay near the parent instead of absorbing noise |
| Smoothness | `smooth` x (x(j) - x(j+1))^2 between adjacent slots | Sparse slots borrow from neighbours |
| Penalty units | one route lying wholly on the cell; scaled by 1/prior^2 | A route crossing several cells carries little information about each. Unscaled penalties of 2-3 biased peak cells by up to 12% (measured) |
| Robustness | Huber weights at 15% relative residual, 5 passes | A few odd provider routes cannot drag a cell |
| Counts | a cell counts a route if it carries >= 10% of its free-flow time; `high` confidence from 8 | The server ignores low-confidence cells and uses the parent |

### 2.6 Validate and publish (A6 [7], [8])

- **Validate:** 20% of pairs are held out (stable hash of the pair id), and the fit runs on the rest. Each held-out route is predicted three ways, and the report gives median and P90 absolute percentage error, overall and by stratum, origin zone, day type and peak:
  - free-flow (factor 1);
  - one multiplier per slot for everything (Phase 0's question: is that enough?);
  - the table, looked up as the server does.
- **Publish:** the table is fitted on all pairs. It is checked with the server's own loader, then written next to a manifest JSON with the call counts, graph versions, parameters, licence reference and validation report.

### 2.7 Per-road speeds from route stretches

The factor table corrects whole zones and classes; the error left is per road ([below](#real-providers-and-google-spot-checks)). Provider routes carry the provider's speed along the route, and for a future departure that speed is historical, not live (checked: HERE's traffic speed per stretch changes with the departure hour, its no-traffic speed does not). Tripcast collects it and hands it to the [traffic import](traffic-import.md) as ordinary observations, so per-road speeds are built and served the same way as purchased data.

```
 graph ─> stretches-plan ─> pairs.parquet ─> stretches-run ─> rows.jsonl ─> stretches-export ─> observations + links ─> build-speeds --fill-slots ─> road_speeds.bin
          (coverage greedy)                   │   (OSM-keyed)                (OSM geometry)                (traffic import)
                                 provider API ┘   + calls.jsonl
                          (HERE spans, TomTom guidance)
```

- **Plan for coverage:** candidate routes (origin on a metro road, destination 5-20 km away) are routed at free-flow on our graph, and picked greedily by the distinct road length they add (lazy greedy; toll and local roads weigh less). Coverage is estimated on our routes; the provider's differ somewhat. Later runs pass earlier pairs files (`--covered`): those routes' roads count as covered from the start, so a new run adds roads instead of repeating them, and `--first-pair-id` keeps pair and call ids distinct when runs are exported together.
- **Ten slots per route** ([`default_slots`](../../crates/tripcast/src/stretches.rs)): Mon-Thu night, 07, 10, 13, 17 and 19; Fri 17; Sat 11 and 17; Sun 17. Departures are in one future week without holidays, at slot midpoints. Jobs run route by route, so a run stopped by its budget leaves whole routes.
- **Stretches:** HERE `spans=dynamicSpeedInfo` (about 100 m each; the request must also return the polyline), with a traffic time and a no-traffic time; TomTom guidance instructions (between turns, time only). Positions are metres along the provider's line.
- **Placing:** the line is matched onto our roads with the decompose matcher ([2.4](#24-decompose-a6-5)). In each matched run, our path and the line are lined up by distance (runs whose lengths differ by more than 15% are skipped), and each piece of our path takes the provider's time over the same stretch of line. Pieces are merged per OSM way part and written as rows: way id, part, direction, length, provider time, no-traffic time. No provider geometry is stored.
- **Mixing providers:** rows from HERE and TomTom go into one export. Each road's value per slot averages the providers' times over it (harmonic mean of factors against our free-flow time), so no per-stretch no-traffic time is needed and TomTom rows count like HERE rows. TomTom reads slower than HERE at the peak, so roads it covers lean slower.
- **Export:** each row becomes one observation (the way part's OSM geometry, the departure's weekday, the slot's time window) and one link, keyed by OSM way as in the traffic import, so the rows survive graph rebuilds.
- **Filling unsampled slots** (`build-speeds --fill-slots`): a road keeps its sampled values; its other slots follow the typical curve of sampled roads of its zone and class, scaled by the road's own ratio to that curve (interpolated between its samples). Without the curve, a road sampled only at night, because traffic moves routes elsewhere at the peak, would look free-flowing at the peak; on the test grid that put 10% of roads up to 48% off.
- **Checked** on the synthetic grid with the simulated provider (`tests/stretches.rs`): across all covered roads at sampled slots, per-road factors are within 0.5% of the truth at the median, 1.6% at P90 and 4% at worst, filled slots included.

## 3. Measured

### Synthetic grid (test, `tests/pipeline.rs`)

100 pairs x 80 slots, simulated provider with 3% noise. All 8,000 calls matched. High-confidence cells within 5% of the truth at P90. On held-out pairs the table beats the per-slot multiplier, which beats free-flow.

### Java, Phase 0 size, simulated provider

The Jabodetabek and Surabaya boxes, 60 pairs requested and 54 found. The 6 secondary-city pairs are missing because the boxes contain no `secondary_city` area. 54 x 80 = 4,320 calls, graph `java-2026-12-12`, M1:

| Step | Result |
|---|---|
| Sample | 5 s |
| Run (simulated routing + decomposition, 6 in flight) | 122 s, 2.9 GB |
| Routes used (>= 90% matched) | 4,236 of 4,320 (98%) |
| Fitted vs truth, 640 high-confidence cells (metro core and periphery x toll, arterial, collector, local x 80 slots) | median 1.4%, P90 3.6% |

Held-out error, 12 pairs (913 observations):

| | Free-flow p50 / p90 | Per-slot multiplier | Factor table |
|---|---|---|---|
| All | 13.2% / 31.0% | 3.0% / 7.9% | 2.9% / 6.1% |
| Peak | 31.0% / 41.1% | 4.6% / 15.5% | 3.4% / 11.4% |
| Metro core origin | 16.7% / 37.7% | 3.8% / 9.5% | 2.7% / 5.5% |
| Rural origin | 8.2% / 19.8% | 4.4% / 15.5% | 5.2% / 12.5% |

The provider here is Waypath itself with known factors, so these numbers show that the pipeline and fitter work and how many pairs a cell needs. They do not show how well a real provider's times will be fitted. Real routes include junction delays, provider-specific routing and map differences that these factors must absorb. With few rural pairs in the pilot boxes, rural cells stay low-confidence, and the table does slightly worse than the per-slot multiplier there.

### Real providers and Google spot checks

Results from real provider calls (TomTom, HERE) and Google Maps spot checks are internal and kept out of the repository: `data/tripcast/results/README.md`, next to the call logs they came from (`data/` is git-ignored). What they decided:

- **Per-slot model in use** (`fit --model per-slot`, 80 factors as 400 `*` rows): the zone x class table did not beat it on the Phase 0 holdout, and zone x class free-flow calibration overfit.
- **Remaining error is road-level:** no zone or class calibration removes it, and the two providers disagree with each other by a similar amount. Further gains need per-road speeds ([traffic-import.md](traffic-import.md)).
- **Motorbike speeds are calibrated** against HERE's scooter mode (`motorbike_calibration` in the builder config). TomTom's `motorcycle` mode returns car routes and times, so it cannot be used for this. Tripcast's factors come from car routes only; motorbikes get them through `motorbike_sensitivity`.
- **Traffic times are 15% slower than the TomTom fit** (`fit --time-scale 1.15`, recorded in the manifest): car times with the plain fit were faster than Google's. This moves the factors away from the provider data on purpose, and applies to every slot, night included.
- **Walking speed is 4.4 km/h**, matching Google's walking times better than the spec's 4.8.

#### Motorbike calibration (method)

`examples/vehicle_calls.rs` asks one provider for car or motorbike routes for each pair at given departures, recording each request in the usage ledger first and keeping only durations and lengths, never the route line:

```
source ~/.config/waypath/keys.env
cargo run --release -p tripcast --example vehicle_calls -- data/tripcast/phase0.toml \
  data/tripcast/p0_pairs.parquet here motorbike data/tripcast/moto_calls_here.jsonl \
  2027-01-12T02:30:00+07:00 2027-01-12T17:30:00+07:00 [--pairs 1,2,3]
```

The calibration compares night-time provider times with Waypath's motorbike free-flow time on pairs whose routes are within 15% in length, and checks one global multiplier against one per zone with leave-one-pair-out error. HERE's scooter mode appears to reuse car traffic, so it calibrates the free-flow level only; the traffic sensitivity stays at 0.6.

## 4. Limits and next steps

- **Road-level error dominates** (above). Gains from here come from per-road speeds ([2.7](#27-per-road-speeds-from-route-stretches)), not a finer factor table.
- **Stretch coverage is the routes' coverage:** main roads in the metros, a few thousand km per month of HERE's free tier. Other roads keep the factor table. One week of departures per route: no day-to-day variation is captured.
- **Small holdout:** more pairs (Phase 1) are needed before choosing between the table and a per-slot multiplier for good.
- **Free-flow coupling:** factors are relative to the graph's free-flow speeds. A rebuild that changes default speeds means re-decomposing, which needs `keep_geometry`, or a new campaign.
- **Not built:** [9] ping pipeline (no ping data); automated Google spot checks (done by hand in a browser); blending Tripcast factors with factors refit from imported traffic data.
- **Time model:** one departure per job, at the slot midpoint. A route longer than an hour spans slots but is attributed to its departure slot, as the server does (design v1).
