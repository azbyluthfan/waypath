# Calling Waypath over gRPC

Your application talks to Waypath through gRPC: the map viewer is only a testing aid. This guide shows the calls a client makes, in Rust (runnable) and Python. Field-by-field reference: [api/](../api/README.md).

## 1. Get the contract

The whole API is one proto file: [`crates/waypath-proto/proto/waypath/v1/waypath.proto`](../../crates/waypath-proto/proto/waypath/v1/waypath.proto), service `waypath.v1.Waypath`. Generate a client from it in your language, or use the Rust one in `waypath-proto`.

| Language | Generate the client |
|---|---|
| Rust | depend on the `waypath-proto` crate: `waypath_proto::v1::waypath_client::WaypathClient` |
| Python | `python -m grpc_tools.protoc -I crates/waypath-proto/proto --python_out=. --grpc_python_out=. waypath/v1/waypath.proto` |
| Go, Java, Kotlin, TypeScript | `protoc` or `buf generate` with the language's gRPC plugin |

The server speaks plain HTTP/2 gRPC (no TLS) on `listen` (default `127.0.0.1:50051`). Put TLS and authentication in front of it (ingress, service mesh) when it leaves a private network.

## 2. The calls

| You want | Call | Answer time on Java (one request, 8-core M1) |
|---|---|---|
| Server versions, traffic availability, limits | `Info` | instant |
| A route with alternatives | `Route` | city trips 20-150 ms for one path, up to about 1.5 s with 3; intercity up to several seconds ([numbers](../design/algorithms.md#performance)) |
| Reachable area for one point | `Isochrone` | 5-70 ms in cities with traffic; more for 60 min car |
| Many isochrones over one connection | `BatchIsochrone` (stream) | as fast as the server's threads allow |
| Many isochrones in a burst, client can wait minutes | `SubmitIsochrone` + `WatchJob` / `GetJob` | queue wait + the above |

## 3. Example: every call, in Rust

[`crates/waypath-perf/examples/client.rs`](../../crates/waypath-perf/examples/client.rs) runs each call once against a running server:

```bash
cargo run --release -p waypath-perf --example client -- http://127.0.0.1:50051
```

Output on the Java graph with traffic factors and per-road speeds:

```text
graph java-2026-12-13 · factors "p0-tomtom-per-slot-x1.15" · road speeds "here-stretches-2027-01" · traffic available: true
route: 1 path(s), traffic TrafficApplied
  #1 10.6 km, 30.2 min, overlap 100%, polyline6 1562 chars
isochrone 10 min: 238 H3 cells
isochrone 20 min: 1172 H3 cells
isochrone 30 min: 2696 H3 cells
in the sea: NotFound: no road usable by car within 500 m of center
batch batch-0: 815 cells
batch batch-1: 1356 cells
batch batch-2: 1079 cells
job queue: not enabled on this server
```

The route asked for 3 paths and got 1: at Tuesday evening peak no other route from Monas to Blok M is within 1.3 times the best time while sharing at most 60% of its length. Against a server with the job queue (`[jobs]`, Redis), the last lines become:

```text
job 7366-595e58976bdd2172: position 0, about 1 s
  Running, position 0
  Done, position 0
  done: 2 contours
```

The pieces worth copying:

**Times are WIB.** A departure is a timestamp; the server picks the hour-of-week slot from its WIB (UTC+7) local time. No `time` means free-flow.

```rust
fn depart_wib(y: i32, m: u32, d: u32, h: u32, min: u32) -> Option<pb::TimeSpec> {
    let t = chrono::NaiveDate::from_ymd_opt(y, m, d)?
        .and_hms_opt(h, min, 0)?
        .and_local_timezone(chrono::FixedOffset::east_opt(7 * 3600)?)
        .single()?;
    Some(pb::TimeSpec {
        spec: Some(pb::time_spec::Spec::Departure(prost_types::Timestamp {
            seconds: t.timestamp(),
            nanos: 0,
        })),
        require_traffic: false,
    })
}
```

**Route, with a deadline:**

```rust
let mut req = tonic::Request::new(pb::RouteRequest {
    origin: ll(-6.1754, 106.8272),          // Monas
    destination: ll(-6.2443, 106.7985),     // Blok M
    mode: pb::Mode::Car as i32,
    time: depart_wib(2027, 1, 12, 17, 30),  // Tuesday 17:30 WIB
    alternatives: Some(pb::AlternativeOptions { max_paths: 3, ..Default::default() }),
    include_geometry: true,                 // polyline6 per path
});
req.set_timeout(Duration::from_secs(10));
let route = client.route(req).await?.into_inner();
```

**Isochrone as H3 cells** (the cheapest output; `GEOJSON` and `WKB` give polygons):

```rust
let iso = client.isochrone(pb::IsochroneRequest {
    request_id: "hi-moto".into(),
    center: ll(-6.1950, 106.8230),
    mode: pb::Mode::Motorbike as i32,
    durations_s: vec![600, 1200, 1800],
    time: depart_wib(2027, 1, 12, 8, 0),
    format: pb::GeometryFormat::H3 as i32,
    h3_resolution: 9,
    ..Default::default()
}).await?.into_inner();
```

**Burst-tolerant isochrones** through the job queue: submit, then watch. Send your application's name as `x-client-id` metadata: each client has its own queue and clients take turns, so another client's large burst does not hold yours up. A refused ticket (`RESOURCE_EXHAUSTED`) means your queue's estimated wait is above the server's limit: retry later. Servers without a `[jobs]` section answer `UNIMPLEMENTED`.

```rust
let mut sub = tonic::Request::new(pb::SubmitIsochroneRequest { requests: vec![req] });
sub.metadata_mut().insert("x-client-id", "example-app".parse().unwrap());
let t = &client.submit_isochrone(sub).await?.into_inner().tickets[0];
let mut watch = client.watch_job(pb::GetJobRequest { job_id: t.job_id.clone() })
    .await?.into_inner();
while let Some(st) = watch.message().await? {
    // QUEUED (position, estimated_wait_s) ... RUNNING ... DONE with st.result
}
```

## 4. Example: Python

The same route and isochrone in Python, with stubs generated as in [section 1](#1-get-the-contract). Not run as part of this repository's tests (no Python gRPC tooling here); the field names are the proto's.

```python
import datetime as dt
import grpc
from google.protobuf.timestamp_pb2 import Timestamp
from waypath.v1 import waypath_pb2 as pb, waypath_pb2_grpc as rpc

WIB = dt.timezone(dt.timedelta(hours=7))

def depart(t: dt.datetime) -> pb.TimeSpec:
    ts = Timestamp()
    ts.FromDatetime(t.astimezone(dt.timezone.utc))
    return pb.TimeSpec(departure=ts)

stub = rpc.WaypathStub(grpc.insecure_channel("127.0.0.1:50051"))

route = stub.Route(pb.RouteRequest(
    origin=pb.LatLng(lat=-6.1754, lng=106.8272),
    destination=pb.LatLng(lat=-6.2443, lng=106.7985),
    mode=pb.MODE_CAR,
    time=depart(dt.datetime(2027, 1, 12, 17, 30, tzinfo=WIB)),
    alternatives=pb.AlternativeOptions(max_paths=3),
), timeout=10)
for p in route.paths:
    print(p.rank, round(p.distance_m / 1000, 1), "km", round(p.duration_s / 60, 1), "min")

iso = stub.Isochrone(pb.IsochroneRequest(
    center=pb.LatLng(lat=-6.1950, lng=106.8230),
    mode=pb.MODE_MOTORBIKE,
    durations_s=[600, 1200, 1800],
    format=pb.GEOMETRY_FORMAT_H3,
), timeout=10)
for c in iso.contours:
    print(c.duration_s // 60, "min:", len(c.h3_cells), "cells")

try:
    stub.Isochrone(pb.IsochroneRequest(center=pb.LatLng(lat=-5.9, lng=106.9),
                                       mode=pb.MODE_CAR, durations_s=[600]), timeout=10)
except grpc.RpcError as e:
    print(e.code(), e.details())   # NOT_FOUND: no road usable by car within 500 m of center
```

## 5. Timeouts, load and errors

- **Always set a deadline.** The server also stops any search at `search_timeout_ms` (10 s) and answers `DEADLINE_EXCEEDED`.
- **Reuse one channel** per server address; gRPC multiplexes calls over it. For several replicas, use a load balancer that understands gRPC (per-call, not per-connection), or client-side round robin.
- **Errors are status codes**, listed in [api: errors](../api/README.md#errors). Retry only `UNAVAILABLE` and `RESOURCE_EXHAUSTED` (with backoff); the others will fail again.
- **Check `traffic` in each response**: `TRAFFIC_APPLIED`, `TRAFFIC_PARTIAL` (some roads had no data), or a free-flow status. Set `require_traffic` to get `FAILED_PRECONDITION` instead of a silent free-flow answer.
- **Capacity:** about 100 isochrone requests/s per 8-core machine in city centres with traffic ([data](../operations/README.md#7-load-test-the-server-waypath-perf)); for bursts above that, use the job queue.
