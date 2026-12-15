# gRPC API (`waypath.v1`)

Proto: `crates/waypath-proto/proto/waypath/v1/waypath.proto`. Rust client: `waypath_proto::v1::waypath_client::WaypathClient`.

## RPCs

| RPC | Purpose |
|---|---|
| `Route` | Top-K paths between two points |
| `Isochrone` | Reachable area for one center |
| `BatchIsochrone` | Stream of isochrone requests in, results streamed back in completion order (match by `request_id`) |
| `Info` | Versions, modes, traffic availability, coverage, limits |
| `SubmitIsochrone` | Queue isochrone requests; returns at once with a job ticket per request (needs the job queue) |
| `GetJob` | A job's state, queue position, estimated wait, and its result when done |
| `WatchJob` | Stream of a job's status every few seconds until it is final |

## Common fields

- **`mode`** (required): `MODE_WALK`, `MODE_CYCLE`, `MODE_MOTORBIKE` or `MODE_CAR`.
- **`time`** (`TimeSpec`):
  - Absent or empty: free-flow.
  - `departure` / `arrival`: the slot comes from WIB local time.
  - `slot`: an explicit slot.
  - `free_flow=true`: ignore traffic.
  - `require_traffic=true`: fail rather than fall back to free-flow.
- **`traffic`** in every response: status, free-flow share, per-road speed share and the slot used ([travel-time.md](../design/travel-time.md#traffic-status-in-responses)).
- **`versions`** in every response: graph version, plus the factor and road speeds versions when they were used.

## Route

**Request:** `origin`, `destination`, `mode`, `time`, `alternatives {max_paths (3, max 5), max_overlap (0.6), max_stretch (1.3)}`, `include_geometry`.

**Each `Path`:**
- `rank`, `duration_s` (including off-road legs), `distance_m`
- `overlap_with_best`
- `polyline6` (when `include_geometry`)
- `road_class_shares` (share of distance by road class)

## Isochrone

**Request:**
- `center`, `mode`
- `direction` (unspecified = outbound)
- `durations_s` (1 to 6 values, sorted and de-duplicated in the response)
- `time`
- `format`: `H3` (default), `GEOJSON` or `WKB`
- `h3_resolution` (0 = server default 9)
- `simplify_tolerance_m` (0 = default 20)

**Response:** one `Contour` per duration, ascending and nested:
- H3: `h3_cells` (sorted u64 ids).
- GeoJSON or WKB: `geometry` holds a MultiPolygon, as UTF-8 GeoJSON or WKB bytes, in lon/lat.

## BatchIsochrone

A failing item does not end the stream: the stream returns that item with `error {code, message}` set. Each item is limited by the server's `search_timeout_ms`, not by the stream's deadline.

## Job queue (SubmitIsochrone, GetJob, WatchJob)

For bursts beyond what the servers compute at once. Available when the server config has a `[jobs]` section (Redis); otherwise these calls answer `UNIMPLEMENTED`. Design: [design/job-queue.md](../design/job-queue.md).

1. **Submit:** `SubmitIsochrone { requests }` (up to `max_submit`, default 1,000), with gRPC metadata `x-client-id: <your application>` (1-64 characters of `A-Z a-z 0-9 . _ -`; without it, `anonymous`; anything else is `INVALID_ARGUMENT`). Each client has its own queue and workers take one job per client in turn. Each request gets a `JobTicket`, in the same order: `job_id`, `position` (jobs ahead), `estimated_wait_s`, `poll_after_s`, and `deduplicated` when an identical queued or recent job was reused. A refused request has no `job_id` and an `error`: `RESOURCE_EXHAUSTED` when its estimated wait, behind this client's own queue, is above the server's `max_wait_s` (retry later), `INVALID_ARGUMENT` when it has no center or durations. Other validation happens when the job runs.
2. **Follow:** either poll `GetJob { job_id }` after `poll_after_s`, or open `WatchJob { job_id }`, which sends the status every 5 s (position and estimate refreshed) and ends after the final one.
3. **Result:** `state` is `DONE` with `result` (the same `IsochroneResponse` as `Isochrone`; its `request_id` is the first submitter's when deduplicated), `FAILED` with `error` (the code `Isochrone` would have returned), or `EXPIRED` when the job waited longer than `queue_ttl_s`. Results are kept for `result_ttl_s` (default 15 min); after that, `GetJob` answers `NOT_FOUND`.

Positions and estimates are approximate: the position counts this client's jobs ahead and, for each other client, at most as many of theirs; the estimate divides it by the jobs finished per second over the last 30 s.

## Errors

| Case | Status |
|---|---|
| Invalid coordinates, missing mode, empty or zero durations, bad slot, bad H3 resolution | `INVALID_ARGUMENT` |
| Point outside the graph's coverage box | `OUT_OF_RANGE` |
| `require_traffic` set but no traffic data (factor table or road speeds) loaded | `FAILED_PRECONDITION` |
| No road usable by the mode within `snap_radius_m` (500 m) | `NOT_FOUND` |
| No path between origin and destination | `NOT_FOUND` |
| Too many durations, a duration above the mode limit, or `max_paths` > 5 | `RESOURCE_EXHAUSTED` |
| Search exceeded the client deadline or `search_timeout_ms` | `DEADLINE_EXCEEDED` |

## Default limits

| Limit | Default |
|---|---|
| Max isochrone duration | walk 60 min, cycle 60 min, motorbike 120 min, car 120 min |
| Durations per request | 6 |
| Paths | 5 |
| Concurrent searches | CPU cores (queue: 4 x cores) |

## Example (grpcurl)

```bash
grpcurl -plaintext -import-path crates/waypath-proto/proto -proto waypath/v1/waypath.proto -d '{"origin":{"lat":-6.1754,"lng":106.8272},"destination":{"lat":-6.2297,"lng":106.8295},"mode":"MODE_MOTORBIKE","time":{"departure":"2026-12-14T01:30:00Z"},"includeGeometry":true}' localhost:50051 waypath.v1.Waypath/Route
```
