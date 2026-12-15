# Operations

## Summary

1. Get a Java OSM extract, and derive the zones GeoParquet from its admin boundaries.
2. Build the graph and check the exported edges.
3. Run the server with a config file, plus a factor table if you have one.
4. Look at routes on the map, and run the route test cases.
5. Optionally, import purchased traffic data into per-road speeds.
6. Optionally, fit the traffic factor table from a routing provider (Tripcast).
7. Load-test a running server (`waypath-perf`).
8. Optionally, run the job queue (Redis) for bursts.

## Prerequisites

- **Rust:** a stable toolchain. Installed via Homebrew `rustup` here, which needs `/opt/homebrew/opt/rustup/bin` on `PATH`.
- **No `protoc` needed:** the proto crate uses a vendored binary.

## 1. Derive zones

```bash
cargo run --release -p waypath-builder -- derive-zones --pbf data/java-latest.osm.pbf --out data/zones_java.parquet
```

- **What it does:** reads the kabupaten/kota boundary relations (`admin_level=5`) from the extract, assembles their polygons, and gives each a zone type from the rules in [`config/zones.example.toml`](../../config/zones.example.toml) (built in; pass `--rules` to use your own).
- **Rules:** areas are named by keys such as `kota:jakarta pusat` and `kabupaten:bogor`. The command prints every area with its key and zone, and warns about rule keys that matched no area (a typo, or an area outside the extract).
- **Java result:** 119 areas, all closed: 9 `metro_core`, 23 `metro_periphery`, 17 `secondary_city`, 70 `rural`. That is 31 k, 125 k, 16 k and 377 k km of road. Takes about 80 s (three passes over the PBF).
- **Coarse spots:** whole kabupaten are one zone, so the mountains of Kabupaten Bogor count as `metro_periphery`. Splitting by kecamatan is on the [roadmap](../reference/roadmap.md).
- **Your own zones** work too: any GeoParquet in the [zones format](../design/data-formats.md#zones-geoparquet-input).

## 2. Build a graph

```bash
cargo run --release -p waypath-builder -- build --pbf data/java-latest.osm.pbf --zones data/zones_java.parquet --config config/builder.example.toml --version java-2026-12-13 --out data/graph_java-2026-12-13.bin --export-edges data/edges_java-2026-12-13.parquet
```

- **Inputs:**
  - `--pbf`: for example Geofabrik's Java extract.
  - `--zones`: from step 1, or your own (see [data-formats.md](../design/data-formats.md#zones-geoparquet-input)). Without it, every edge is rural and city roads get rural speeds.
  - `--config`: optional; all values have defaults.
- **Output:** the graph file. With `--export-edges`, also a GeoParquet of the edges for QA.
- **Stats:** the log ends with build stats, including the restrictions that were skipped (via-way restrictions) and the number of ways with no car access.
- **Memory:** the builder holds every road node of Java in memory, about 24 bytes per node plus the way lists. Plan for several GB.

**Java build (Geofabrik extract of 2026-12-12, 900 MB, with zones):** 91 s, 3.5 GB peak RSS. The result has 4.67 M nodes, 11.5 M directed edges and 24 k turn bans, in a 724 MB graph file plus a 697 MB edge export.

**Quick summary** without other tools (per road class: km per mode, two-way and one-way, motorbike-only, narrow; and km per zone type and class):

```bash
./target/release/waypath-builder stats --graph data/graph_java-2026-12-13.bin --bbox=-6.25,106.78,-6.15,106.88
```

**What to check** in QGIS or DuckDB on `edges_*.parquet`:

```sql
-- gangs that became motorbike-only
SELECT count(*) FROM 'data/edges_java-2026-12-13.parquet' WHERE motorbike AND NOT car;
-- one-way per mode: edges cyclists may use but cars may not
SELECT count(*) FROM 'data/edges_java-2026-12-13.parquet' WHERE cycle AND NOT car AND road_class <> 'minor';
```

## 3. Run the server

```bash
cargo run --release -p waypath-server -- --config config/server.example.toml
```

Settings are documented in [`config/server.example.toml`](../../config/server.example.toml). Log level comes from `RUST_LOG` (default `info`). Startup takes about 5 s on Java (snap index, network analysis, and about 3 s for the H3 road index); route landmarks follow in the background in about 12 s, and routes search without them until then. Memory: the 724 MB graph file mapped, plus about 0.6 GB of heap (snap index 132 MB, H3 road index 121 MB, landmarks 149 MB).

**Smoke test** against a running server (routes in Jakarta, Bandung, Malang; isochrones from Monas):

```bash
cargo run --release -p waypath-server --example probe -- http://127.0.0.1:50051
```

**Measured on Java, free-flow, Apple Silicon, one request at a time:**

| Request | Time |
|---|---|
| Route in Jakarta, 10 km, 3 alternatives | 60-250 ms |
| Route Jakarta to Bandung, 150 km, 3 alternatives | about 2.5 s |
| Route Surabaya to Malang, motorbike, 90 km | about 4 s (slowest seen) |
| Isochrone from Monas, car or motorbike, 10/20/30 min, H3 (over gRPC) | 70-95 ms |
| Same, GeoJSON polygons | 380-570 ms |

**Isochrones in detail** (60 random centers in metro zones, one core, in process, free-flow; `cargo run --release -p waypath-server --example bench_iso -- <server.toml> 60`):

| Request | Search p50 / p90 | H3 res 9 p50 / p90 | Polygons p50 / p90 | H3 cells p50 |
|---|---|---|---|---|
| Walk 10/15 min | 0.1 / 0.4 ms | 0.02 / 0.1 ms | 1.4 / 2.8 ms | 39 |
| Car 15 min | 5 / 17 ms | 0.8 / 2.5 ms | 42 / 105 ms | 782 |
| Car 10/20/30 min | 41 / 140 ms | 6 / 21 ms | 298 / 759 ms | 6,293 |
| Motorbike 10/20/30 min | 42 / 121 ms | 7 / 18 ms | 319 / 715 ms | 7,238 |
| Car 30/60 min | 179 / 516 ms | 26 / 72 ms | 1,392 / 2,449 ms | 28,836 |

**With traffic** (`TRAFFIC=1:17`, Tuesday 17:00 factors; `FAST_ONLY=1` skips the slow sampled-H3 and polygon steps; 100 centers, two runs each, identical): traffic makes isochrones *cheaper*, because slower roads mean fewer roads are reachable in the same minutes. Car 10/20/30 min search p50 39 ms free-flow against 13 ms at 17:00 (172 k against 53 k roads reached); car 30/60 min 168 ms against 73 ms. The factor lookup itself costs about 10% per road reached (0.28 against 0.31 µs).

- **H3 output** comes from the H3 road index (`h3_index_resolutions` in the server config), built at startup in 2.4 s and 122 MB for Java at resolution 9. It gives the same cells as sampling each request (under 0.05% differ) about 35x faster. Resolutions without an index still sample, at about 35x the cost shown.
- **Polygons** are still built by sampling and rasterising, so they cost 6-8x the search.
- **Throughput through the engine** (car 10/20/30 min, H3): 17.8 requests/s on one thread, 50 on all eight cores of an M1 (4 performance + 4 efficiency). Before the index: 2.8 and 12.6.

### Scaling out

Requests are independent and the graph is read-only, so capacity grows with identical servers behind a load balancer. For example, 10,000 car 30-minute H3 isochrones per second need about 10,000 x 56 ms = 560 busy cores of this speed, before headroom. Things to plan for:

- **Load balancing per request:** gRPC keeps long-lived HTTP/2 connections, so a TCP (L4) balancer pins each client to one server. Use an L7 gRPC-aware balancer or client-side balancing.
- **Request mix:** cost varies about 1,000x between a walk and a 60-minute car isochrone. Size from the real mix; keep the per-mode duration limits.
- **Response size:** about 8 bytes per H3 cell, so 50 KB for a car 10/20/30-minute isochrone; 10,000 per second is about 4 Gbit/s out.
- **Versions during rollouts:** each server loads its own graph, factors and road speeds; every response reports the versions it used.

## 4. View and check routes

**Map viewer** (needs the server running):

```bash
cargo run --release -p waypath-viewer -- serve --graph data/graph_java-2026-12-13.bin --cases tests/cases/java.toml
```

Open http://127.0.0.1:8080. The page calls the server over gRPC through the viewer, so what you see is what the API returns. Walkthrough with screenshots: [guides/viewer.md](../guides/viewer.md).

- **Route:** click an origin and a destination; drag the markers. Shows up to 5 paths with distance, time, overlap and road-class mix, and can overlay another mode's best path (dashed) for comparison.
- **Isochrone:** click a center; minutes, direction (outbound/inbound), H3 cells or polygons.
- **Test cases:** the cases file, with Run / Run all, pass/fail per check, and the route drawn.
- **Roads layer** (with `--graph`, zoom 16+): roads as the router sees them. Toll (car only), gangs (motorbike, not car), one-way for car with arrows, narrow (car slowed), walk/cycle only. Click a road for access per mode, width, speeds and zone. Indexing Java takes about 2 s at startup.
- **Map tiles** come from tile.openstreetmap.org, so the page needs internet; the routing does not.

**Route test cases** live in [`tests/cases/java.toml`](../../tests/cases/java.toml). Each case is a trip with expectations; the page and the `check` command use the same checking code:

```bash
cargo run --release -p waypath-viewer -- check --cases tests/cases/java.toml   # exit code 1 if any case fails
```

| Key in `[case.expect]` | Passes when (best path) |
|---|---|
| `min_minutes`, `max_minutes` | duration is within the bounds |
| `min_km`, `max_km` | distance is within the bounds |
| `uses = ["toll"]` | each class is at least 5% of the distance |
| `avoids = ["toll"]` | each class is under 0.1% of the distance |
| `min_paths` | at least this many paths |
| `faster_than` / `slower_than = "car"` | compared with the same trip in that mode |
| `no_route = true` | the server finds no path |

Keep bounds wide: a case should catch wrong behaviour (a motorbike on a toll road), not small speed changes. On the Java graph of 2026-12-13 all 11 cases pass in about 15 s.

`cargo test -p waypath-viewer` runs the same checker against a synthetic grid served over real gRPC. It checks that true expectations pass and false ones fail, so a checker that passes everything would be caught.

## 5. Import traffic data

For data bought from a provider; the design is in [traffic-import.md](../design/traffic-import.md). The graph must have been built by this builder version, which writes `<graph>.osmkeys.parquet` next to it.

```bash
# 1. Provider export (renamed to the observation field names) -> observations
cargo run --release -p waypath-traffic -- import export.csv --format csv --source tomtom --release 2026.09 --licence tt-contract-42 --utc-offset-hours 0 -o data/traffic/observations.parquet

# 2. Match onto the graph (add --previous old_links.parquet after a graph rebuild)
cargo run --release -p waypath-traffic -- match --graph data/graph_java-2026-12-13.bin --observations data/traffic/observations.parquet -o data/traffic/links.parquet --report data/traffic/match_report.json

# 3. Per-road speeds for this graph, and a refit factor table
cargo run --release -p waypath-traffic -- build-speeds --graph data/graph_java-2026-12-13.bin --observations data/traffic/observations.parquet --links data/traffic/links.parquet -o data/road_speeds_java-2026-12-13.bin --factors-out data/factors_traffic.parquet
```

Then set `road_speeds` (and `factors`) in the server config and restart; road speeds load at startup only.

- **Check the match report:** counts by outcome and every unmatched segment with its reason (`no_end_candidates`, `no_path_in_corridor`, `length_mismatch`, `class_mismatch`). Map a provider's road classes to `road_class`, and pass OSM way ids if the provider has them: both raise the share matched with high confidence ([numbers](../design/traffic-import.md#measured-jakarta-overture-segments-as-stand-in-provider-data)).
- **Several providers or deliveries:** `import --append-to observations.parquet` adds rows and replaces any earlier rows of the same source and release.
- **After a graph rebuild:** run `match --previous` and `build-speeds` again. Links that still resolve are kept; the rest are matched afresh.
- **When a licence ends:** `purge --observations ... --source tomtom -o ...`, then match and build speeds again from the purged file.
- **See it:** the viewer shows the traffic status with the road-speed and free-flow shares on every route.

On Jakarta (753 k segment-directions of stand-in data): match 28 s and 4 GB, build-speeds 5 s, road speeds file 96 MB.

## 6. Fit traffic factors (Tripcast)

The design is in [tripcast.md](../design/tripcast.md); settings in [`config/tripcast.example.toml`](../../config/tripcast.example.toml). Before calling a real provider, confirm in writing that its licence allows storing the derived travel times and fitting factors from them (design A4), and put that reference in `licence`.

```bash
# 1. Pairs (deterministic from the seed)
cargo run --release -p tripcast -- sample --graph data/graph_java-2026-12-13.bin --config config/tripcast.example.toml -o data/tripcast/pairs.parquet

# 2. Jobs for a campaign (named after the factor version it will produce)
cargo run --release -p tripcast -- plan --pairs data/tripcast/pairs.parquet --config config/tripcast.example.toml --campaign 2027-03 --provider here -o data/tripcast/jobs_2027-03.parquet

# 3. Call the provider (key in $HERE_API_KEY); check a few calls first, then run; re-run to continue
cargo run --release -p tripcast -- run --graph data/graph_java-2026-12-13.bin --config config/tripcast.example.toml --pairs data/tripcast/pairs.parquet --jobs data/tripcast/jobs_2027-03.parquet --calls data/tripcast/calls.jsonl --max-calls 5

# 4. Validate, fit and publish
cargo run --release -p tripcast -- fit --calls data/tripcast/calls.jsonl --pairs data/tripcast/pairs.parquet --config config/tripcast.example.toml --campaign 2027-03 --version 2027-03 -o data/factors_2027-03.parquet
```

Then point `factors` in the server config at the new table; the server picks it up without a restart.

- **Progress:** `tripcast status --jobs ... --calls ...` shows done and pending jobs by priority, and this month's requests.
- **Budget:** `run` stops at `--max-calls` or the provider's `monthly_limit`. Every request is recorded in the usage ledger (`~/.config/waypath/usage.jsonl`) before it is sent, whatever the campaign or call log. `tripcast usage --config ...` shows this month's count against each limit. The example limits (TomTom 18,000, HERE 4,500) sit about 10% under the free tiers; requests made in the provider's own console are not counted, so check its usage page too.
- **API keys:** from the environment (`TOMTOM_API_KEY`, `HERE_API_KEY`), for example `source ~/.config/waypath/keys.env` in the same command as `run`. Never in the config.
- **Try it without a key:** `--provider simulated` routes on the Waypath graph with a known factor table (`tripcast truth -o truth.parquet` writes it). The validation and a comparison with the truth show whether the pipeline and sample size work.
- **Pilot (Phase 0):** set `sample.areas` to Jabodetabek and Surabaya and reduce `sample.counts`. On Java with the simulated provider, 54 pairs x 80 slots ran in 2 minutes; see [tripcast.md](../design/tripcast.md#3-measured).
- **Compare providers:** `tripcast compare --pairs ... --calls calls_tomtom.jsonl --calls calls_here.jsonl -o compare.csv` lines up the same pair and slot from each provider, with Waypath's free-flow time and a Google Maps link per row (fill in Google's "leave at" estimate by hand; it is never used as factor input).
- **Model:** `fit --model table` (default) fits zone x class x slot; `--model per-slot` fits one factor per slot for all roads (written as `*` rows, so the server needs no change). The pilot uses `per-slot` ([why](../design/tripcast.md#real-providers-and-google-spot-checks)).
- **Manual adjustment:** `--time-scale 1.15` makes every traffic time 15% slower (factors divided by 1.15, clamped to the fit bounds). It is recorded as `time_scale` in the manifest and best kept in the version name (`...-x1.15`). The local server uses `factors_p0-tomtom-per-slot-x1.15.parquet`; to go back, point `factors` in the server config at `factors_p0-tomtom-per-slot.parquet` and restart.
- **Read the validation:** if the per-slot multiplier is as good as the table, one hourly multiplier is enough (design A8). If the table is clearly better, by zone or at peak, the full table is justified.

### Per-road speeds from route stretches

The design is in [tripcast.md](../design/tripcast.md#27-per-road-speeds-from-route-stretches). Each route costs 10 requests (one per slot); the run stops at `--max-calls` or the monthly limit, and re-running continues where it stopped.

```bash
# 1. Routes covering the most metro road (no API calls). Later runs: add
#    --covered <each earlier pairs file> and --first-pair-id above every earlier id,
#    and --zones metro_core,metro_periphery,secondary_city to widen the area.
cargo run --release -p tripcast -- stretches-plan --graph data/graph_java-2026-12-13.bin --routes 280 -o data/tripcast/stretches/pairs.parquet

# 2. Call HERE for each route at 10 slots of a future week (check with --max-calls 30 first)
source ~/.config/waypath/keys.env && cargo run --release -p tripcast -- stretches-run --graph data/graph_java-2026-12-13.bin --config data/tripcast/phase0.toml --pairs data/tripcast/stretches/pairs.parquet --provider here --week 2027-01-11 --calls data/tripcast/stretches/calls_here.jsonl --rows data/tripcast/stretches/rows_here.jsonl --max-calls 2770

# 3. Rows -> observations and links, then per-road speeds. To combine runs or
#    providers, concatenate their rows files first (cat rows_*.jsonl > rows_all.jsonl).
cargo run --release -p tripcast -- stretches-export --graph data/graph_java-2026-12-13.bin --rows data/tripcast/stretches/rows_here.jsonl --licence "HERE free tier" --observations data/tripcast/stretches/observations.parquet --links data/tripcast/stretches/links.parquet
cargo run --release -p waypath-traffic -- build-speeds --graph data/graph_java-2026-12-13.bin --observations data/tripcast/stretches/observations.parquet --links data/tripcast/stretches/links.parquet --fill-slots -o data/road_speeds_java-2026-12-13.bin
```

Then set `road_speeds` in the server config and restart. Roads without a value keep the factor table.

- **Delete the calls log** once a run has finished: the rows hold the data, the log only lets an unfinished run resume.
- **Check the run:** each line of the calls log has the stretches, rows and matched metres of one call; `used_m / line_m` near 1 means the line was placed well.
- **After a graph rebuild:** run `stretches-export` and `build-speeds` again on the new graph; the rows are keyed by OSM way.
- **Compare with provider trips:** `cargo run --release -p tripcast --example validate_roads -- <graph> <pairs> <calls.jsonl>... -- label=<factors>[+<road_speeds>]...` routes each recorded Tripcast trip under each setup and prints the error against the provider's time (no API calls).

## 7. Load-test the server (waypath-perf)

A load test against a running server over gRPC: what throughput it sustains and what latency looks like at a given rate. Results are internal and go to `data/perf/` (git-ignored).

**1. Centre points, once per graph:**

```
./target/release/waypath-perf centers --graph data/graph_java-2026-12-13.bin --zones data/zones_java.parquet \
  --types metro_core --n 2000 -o data/perf/centers_core.csv
```

- Points are uniform random positions inside the chosen zone polygons (an address a user might click, not a point on a road). A point is kept only if a road for `--mode` (default car) lies within `--snap-radius-m`, as the server requires; the share skipped is printed.
- `--types metro_core,metro_periphery` adds the periphery. Sampling is by area, and periphery kabupaten are large and partly rural, so that set is about 90% periphery points.

**2. Run a profile:**

```
./target/release/waypath-perf run --profile tests/perf/default.toml --centers data/perf/centers_core.csv \
  --closed 1,4,8,16,32 --rates 25,50,75,100,125,150 --duration-s 20
```

- **Closed loop** (`--closed`): that many requests in flight; finds maximum throughput.
- **Open loop** (`--rates`): requests sent on a fixed schedule; latency counts from the scheduled time, so server queueing shows. Steps run in order and stop after the first with p99 above `--max-p99-ms` (1000) or errors above `--max-error-share` (1%).
- A warm-up (`--warmup-s`, 10) runs first and is not counted. Requests and centres follow `--seed`, so runs repeat.
- **Report:** one line per step, a per-request-type table, and JSON (default `data/perf/<profile>-<time>.json`) with server versions, client machine, profile and every step.
- **Burst through the job queue** (`burst`): submits `--n` requests at `--rate` per second in calls of `--batch`, then polls each job after the server's `poll_after_s` hint (at most `--max-poll-s`) and follows `--watch` jobs with WatchJob. It reports refusals, deduplication, drain time, time to result (p50/p90/p99, including up to one poll interval of lag), how far the estimates were off, and the watched jobs' status updates. Needs servers with `[jobs]` ([job queue](#8-job-queue-for-bursts)). Example: `./target/release/waypath-perf burst --profile tests/perf/default.toml --centers data/perf/centers_core.csv --n 30000 --rate 10000`.
- **Same machine:** a client on the server's machine shares its CPU. Use that to compare changes; measure capacity from a second machine.

**Profiles** (`tests/perf/*.toml`): a weighted mix of `[[request]]` types, each with `mode`, `minutes`, `format` (h3, geojson, wkb), `direction` and `time` (`free-flow`, `weekday` = random Monday-Friday 06:00-21:59, or `"tue 17:00"`). `default.toml` is 40% car 10/20/30, 25% motorbike 10/20/30, 15% car 15, 10% car 30/60, 5% walk, 5% car GeoJSON polygons, at weekday times; `default-free-flow.toml` is the same mix without traffic.

**In process** (no gRPC, one request type at a time): `cargo run --release -p waypath-server --example bench_iso -- <server.toml> 200`, with `FAST_ONLY=1` to skip the slow sampled-H3 and polygon steps and `TRAFFIC=1:17` to search with the config's factors at Tuesday 17:00.

## 8. Job queue for bursts

For short bursts above what the replicas compute at once (for example 10,000 requests/s for a few seconds): clients submit, get a job id at once, and fetch the result when it is ready. Design and trade-offs: [design/job-queue.md](../design/job-queue.md); API: [api](../api/README.md#job-queue-submitisochrone-getjob-watchjob).

1. **Redis:** one Redis 7 or later, reachable by every replica, with the append-only file on and eviction off:

   ```text
   appendonly yes
   appendfsync everysec
   maxmemory 4gb
   maxmemory-policy noeviction
   ```

   With these, queued jobs and kept results survive a Redis restart or crash, losing at most the last second of writes ([why](../design/job-queue.md#persistence)). Memory: about 0.3 KB per queued job, and 1-3.5 KB per kept H3 result (results are stored compacted), about 18 KB for polygons; a 30,000-request burst peaked at 85 MB, so 100,000 need well under 1 GB. On Redis Cluster, give `key_prefix` a hash tag, such as `{waypath}`.
2. **Server config:** add a `[jobs]` section (see `config/server.example.toml`). All replicas use the same `redis_url` and `key_prefix`. `api` and `worker` let one deployment take submissions and another run jobs, or both on every replica.
3. **Client ids:** set `x-client-id` at your gateway from the authenticated caller, one id per calling application. The server trusts it: it decides turns, not access.
4. **Sizing:** a replica with 2 search threads runs about 45-65 jobs/s on this mix (measured on an M1 laptop). To clear a burst of B requests within W seconds you need about B / (W x 40) such replicas. `max_wait_s` refuses submissions beyond what the current rate clears in time.
5. **Scaling:** scale the worker replicas on the length of the list `{key_prefix}:backlog` (one token per queued job; for example KEDA's Redis Lists scaler), or ahead of known bursts. A new replica needs about 30 s before it takes jobs.
6. **Proxies:** WatchJob streams stay open while a job waits; set stream and idle timeouts above `max_wait_s` on every proxy, or have clients poll GetJob instead.
7. **Upgrading from the single-stream version** (before 2026-12-15): jobs still queued in `{key_prefix}:stream` are not run; upgrade with an empty queue.
8. **Testing against Redis:** the Redis tests need a Redis with the append-only file on, and a command that restarts it:

   ```bash
   docker run -d --name waypath-redis -p 127.0.0.1:6379:6379 -v waypath-redis-data:/data redis:8 redis-server --appendonly yes --appendfsync everysec --maxmemory-policy noeviction
   ```

   ```bash
   WAYPATH_TEST_REDIS=redis://127.0.0.1:6379/0 WAYPATH_TEST_REDIS_RESTART="docker restart waypath-redis" cargo test -p waypath-server --test jobs
   ```

   The restart test queues 128 jobs from two clients, has one taken by a worker that stops, restarts Redis, then checks that a new worker replica finishes all of them. A harder check, SIGKILL of Redis 20 s into a 6,000-job burst on the Java graph, lost no job: the 3 running at the time were requeued after `claim_idle_s` and finished.

## Traffic factors

- **Optional:** without `factors`, or if the file is missing or invalid, the server serves free-flow and says so in every response and in `Info.factor_status`.
- **Hot reload:**
  - The file is checked every `factor_poll_secs`; `kill -HUP <pid>` reloads at once.
  - A new valid file is swapped in atomically; in-flight requests finish on the old version.
  - An invalid file is rejected and the current table is kept.
  - A deleted file switches the server to free-flow.
- **Safe publishing:** write the new file to a temporary name, then `mv` it over the configured path.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `NOT_FOUND: no road usable by car within 500 m` | The point is in a gang area with no car road nearby. Try motorbike, or check the edge export. |
| Every response is `FREE_FLOW_NO_DATA` | Check `Info.factor_status` for the load error. |
| `OUT_OF_RANGE` | The point is outside the graph's bounding box. |
| `invalid graph: format N not supported` | The graph was built by a different builder version. Rebuild it. |
