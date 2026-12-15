# Job queue for bursts

Waypath answers isochrones directly (`Isochrone`, `BatchIsochrone`) at about 30-50 per second per 2-core replica. Some traffic arrives as short bursts far above that, for example 10,000 requests per second for a few seconds, a few times a day. Clients accept waiting a few minutes if they see progress. The job queue serves that case.

## What it does

- **Submit returns at once.** `SubmitIsochrone` writes each request to Redis and returns a job id, the queue position and an estimated wait. Nothing stays open per waiting request on the server.
- **Workers pull.** Each replica with `worker = true` runs `workers` loops (default: its search threads). A loop takes the next job only when it is free, runs it on the same search pool as direct requests, and stores the result. CPU and memory per replica stay flat however large the burst; the burst waits in Redis.
- **Fair between clients.** Each client (`x-client-id` gRPC metadata) has its own queue, and workers take one job from each client with queued jobs in turn. A client that submits 30,000 jobs does not hold up one that submits 5 after it.
- **Progress.** `GetJob` returns the state, position and estimate; `WatchJob` streams them every 5 s and ends with the result.
- **Admission.** A submission whose estimated wait is above `max_wait_s` is refused with `RESOURCE_EXHAUSTED`. The estimate is per client, so a client that fills its own queue is refused while others are still accepted.
- **Deduplication.** An identical request (same fields apart from `request_id`) reuses a queued, running or recently finished job, whichever client queued it.
- **Expiry.** A job not started within `queue_ttl_s` is marked `EXPIRED` unrun; results are kept for `result_ttl_s`.
- **Worker failure.** A job taken by a worker that stops is put back at the front of its client's queue after `claim_idle_s`. A job taken 3 times without finishing fails, so one bad request cannot stop workers again and again.
- **Compact results.** Results are stored at about 1/18 of their protobuf size and decoded back to the same message ([storage](#stored-results)).
- **Survives a Redis restart** when Redis keeps an append-only file ([persistence](#persistence)).

## Why this shape

| Option | Verdict |
|---|---|
| Queue inside each replica, client keeps the call open | Rejected for bursts of tens of thousands: every waiting request holds an open call through every proxy, new replicas cannot help with work already queued elsewhere, and a restart loses its queue. |
| Shared queue on Redis, submit and fetch | Chosen. One extra dependency; the search engine is unchanged; replicas share the backlog and scale on its length. |
| A message broker (NATS JetStream, Kafka) | Would work; Redis also stores results and counters, so one system covers all three. |

## Fairness

- **Client id.** Taken from the `x-client-id` gRPC metadata of `SubmitIsochrone`: 1-64 characters of `A-Z a-z 0-9 . _ -`, else the call is refused with `INVALID_ARGUMENT`. Without it, requests share the `anonymous` client.
- **Not authentication.** Any caller can send any id, and a caller spreading requests over many ids gets more turns. Set the header at your gateway from the authenticated caller; the server trusts it.
- **One id per calling application, not per end user.** Each replica reads every queued client's queue length once a second, so the design suits up to a few hundred clients with jobs queued at once.
- **Equal share.** Each client with queued jobs gets one job per turn. There are no weights or priority lanes.
- **Taking a job** is one Lua script, so two workers never take the same job and the turn order stays consistent: pop the client whose turn it is from `ring`, pop the head of its queue, put the client back at the end of `ring` if it has more.

## Redis layout

All keys start with `key_prefix` (default `waypath`). On Redis Cluster, give the prefix a hash tag such as `{waypath}`: the scripts touch several keys, which must be in one slot.

| Key | Type | What |
|---|---|---|
| `{p}:q:{client}` | list | `cseq:job id` of the client's queued jobs, oldest first |
| `{p}:ring` | list | clients with queued jobs, in turn order |
| `{p}:clients` | set | the same clients; used to repair `ring` after a Redis restart |
| `{p}:cseq:{client}` | counter | the client's job sequence number |
| `{p}:job:{id}` | hash | `state`, `client`, `cseq`, `req` (until run), `attempts`, `result` or `error_code`/`error_msg`, `expires`; TTL `queue_ttl_s + result_ttl_s`, then `result_ttl_s` once final |
| `{p}:running` | sorted set | jobs taken by a worker, scored by when |
| `{p}:wake` | list | one token per queued job (at most 64 kept); idle workers block on it |
| `{p}:backlog` | list | one token per queued job; its length is the total backlog, for autoscalers |
| `{p}:rate:{unix second}` | counter, 120 s TTL | jobs finished in that second |
| `{p}:dedup:{hash}` | string | job id of an identical request |
| `{p}:events` | pub/sub | id of each job that reached a final state; wakes WatchJob streams |

Job ids are 128 random bits in hex. Anyone holding an id can read its result.

Upgrading from the version with one Redis stream (before 2026-12-15): jobs still queued in `{p}:stream` are not run. Upgrade when the queue is empty.

## Estimates

- **Position.** A job with `r` of its own client's jobs ahead of it waits for those, and for at most `r` of every other client's queued jobs, since workers take one per client in turn. So a client's first job is near the front even behind a long queue.
- **Read from the queues, not counted.** Each replica reads every client's queue length and the job at its head once a second. Counters of submitted and started jobs would drift if Redis lost writes; the queues themselves do not.
- **Wait** = (position + 1) / rate. The rate is the jobs finished per second across all replicas, over the seconds of the last 30 that had completions. Until that covers 10 s, the larger of it and `assumed_rate_per_s` is used: workers are slow for the first second of a burst, and a rate measured then refused jobs the real rate would have cleared (16,000 of 30,000 in a test).
- **Set `assumed_rate_per_s`** to the whole cluster's rate, about worker replicas x 30 for 2-thread replicas. The default (this replica's workers x 20) suits one replica.

## Stored results

A job result is stored smaller than the protobuf the client receives, and decoded back to exactly the same message on `GetJob`:

- **H3 results:** the bands are nested, so each band stores only its ring (cells not in the band inside it). Each ring is compacted to coarser H3 parents where all 7 children are in it, sorted, written as delta varints, then compressed with zstd.
- **Polygon results:** zstd of the protobuf.
- **Cost:** encoding takes 0.2-0.8 ms on the search thread, decoding 0.05-0.3 ms.

Average stored size on 100 metro-core centres:

| Request | Protobuf | zstd only | Rings + compaction + zstd |
|---|---|---|---|
| Car 10/20/30 min, H3 res 9, Tue 17:30 | 18.3 KB | 2.4 KB | 1.0 KB |
| Car 10/20/30 min, free-flow | 53.8 KB | 5.9 KB | 2.0 KB |
| Motorbike 10/20/30 min, Tue 17:30 | 22.1 KB | 2.6 KB | 0.9 KB |
| Car 30/60 min, Tue 17:30 | 102.8 KB | 10.2 KB | 3.4 KB |
| Car 10/20/30 min, GeoJSON | 80.2 KB | 17.7 KB | (zstd only) |

Values stored before this format are plain protobuf and still read.

## Persistence

Queued jobs live only in Redis. To survive a Redis restart or crash, run Redis with its append-only file:

```text
appendonly yes
appendfsync everysec
maxmemory <size>
maxmemory-policy noeviction
```

- **`appendfsync everysec`:** a crash loses at most the last second of writes. Jobs submitted in that second are gone (clients get `NOT_FOUND` and resubmit); a job finished in that second runs again.
- **`noeviction`:** when memory is full, Redis refuses writes, so submissions fail with `UNAVAILABLE`. Eviction would instead drop queued jobs or results without telling anyone.
- **After a restart:** workers and API replicas reconnect by themselves. Jobs that were running when Redis went down are put back in their queue after `claim_idle_s`; the turn order and the backlog count are repaired from the queues at the same time.
- **Tested:** see [operations](../operations/README.md#8-job-queue-for-bursts) for the test that restarts Redis with jobs queued and one taken.

## Limits

- **Redis is a single point of failure.** While it is down, submissions and `GetJob` fail with `UNAVAILABLE`; direct `Isochrone` calls do not use Redis. Replication with failover (Sentinel) is a Redis deployment choice; the server only needs a URL.
- **No partial bands.** A job's result arrives when all its durations are done. Dropped: the search takes milliseconds, and the wait users feel is the queue, which reports position and estimate.
- **No weights or priorities between clients**, only equal turns.
- **Sustained load above capacity** still needs more replicas: the queue absorbs bursts, it does not add compute.
