//! Job queue on Redis, for bursts above what the replicas compute at once.
//!
//! A submission returns at once with a job id; replicas with `worker = true`
//! take jobs only when a search thread is free, so CPU and memory stay flat
//! however large the burst. Clients poll `GetJob` or follow `WatchJob`.
//!
//! Each client (gRPC metadata `x-client-id`, else `anonymous`) has its own
//! queue, and workers take from the clients with queued jobs in turn: a
//! client that submits 30,000 jobs does not hold up one that submits 5.
//!
//! Redis keys (all under `key_prefix`; give it a hash tag such as
//! `{waypath}` on Redis Cluster, since the scripts touch several keys):
//!
//! | Key | Type | What |
//! |---|---|---|
//! | `{p}:q:{client}` | list | `cseq:job id` of the client's queued jobs, oldest first |
//! | `{p}:ring` | list | clients with queued jobs, in turn order |
//! | `{p}:clients` | set | the same clients; repairs the ring after a Redis restart |
//! | `{p}:cseq:{client}` | counter | the client's job sequence number |
//! | `{p}:job:{id}` | hash | state, client, cseq, request, attempts, result or error |
//! | `{p}:running` | sorted set | jobs taken by a worker, by time taken |
//! | `{p}:wake` | list | one token per queued job; idle workers block on it |
//! | `{p}:backlog` | list | one token per queued job, for scaling on its length |
//! | `{p}:rate:{unix s}` | counter, 120 s TTL | jobs finished in that second |
//! | `{p}:dedup:{hash}` | string | job id of an identical request |
//! | `{p}:events` | pub/sub channel | id of each job that reached a final state |
//!
//! Queue position: a job with `r` jobs ahead of it in its own queue waits
//! for those and for at most `r` of every other client's, since workers
//! take one job per client in turn. It is read from the queues themselves,
//! once a second, so it stays right after Redis loses a second of writes.
//! The estimated wait divides it by the jobs finished per second over the
//! last 30 s.

use crate::config::JobsConfig;
use crate::engine::Engine;
use prost::Message;
use redis::aio::ConnectionManager;
use redis::Script;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use tokio::sync::{mpsc, watch, Semaphore};
use tokio_stream::wrappers::ReceiverStream;
use tonic::Status;
use waypath_proto::v1 as pb;

const RATE_WINDOW_S: u64 = 30;
/// Longest an idle worker waits for a wake token in one read.
const BLOCK_S: u64 = 2;
/// Wake tokens kept; more only wake idle workers to find nothing.
const WAKE_CAP: usize = 64;
/// A job taken this many times without finishing (its workers died) fails.
const MAX_ATTEMPTS: u64 = 3;
/// Client of requests without `x-client-id`.
pub const ANONYMOUS: &str = "anonymous";

/// Takes the next job: the head of the queue of the client whose turn it
/// is. That client goes to the back of the turn order if it has more. The
/// job is marked running and its request returned in the same call, so a
/// worker needs one round trip to start a job and one to finish it.
/// Returns client, job id, state before, request, expires, attempts.
const POP: &str = r#"
local n = redis.call('LLEN', KEYS[1])
for i = 1, n do
  local c = redis.call('LPOP', KEYS[1])
  if not c then return false end
  local q = ARGV[1] .. ':q:' .. c
  local item = redis.call('LPOP', q)
  if redis.call('LLEN', q) > 0 then
    redis.call('RPUSH', KEYS[1], c)
  else
    redis.call('SREM', KEYS[2], c)
  end
  if item then
    redis.call('LPOP', KEYS[4])
    local id = string.match(item, ':(.*)$')
    local j = ARGV[1] .. ':job:' .. id
    local f = redis.call('HMGET', j, 'state', 'req', 'expires')
    local a = 0
    if f[1] == 'queued' or f[1] == 'running' then
      redis.call('ZADD', KEYS[3], ARGV[2], id)
      redis.call('HSET', j, 'state', 'running')
      a = redis.call('HINCRBY', j, 'attempts', 1)
    end
    return {c, id, f[1] or '', f[2] or '', f[3] or '0', tostring(a)}
  end
end
return false
"#;

/// Queues one job and returns its rank in the client's queue (jobs ahead).
/// KEYS: job, queue, ring, clients, cseq, wake, dedup, backlog.
const SUBMIT: &str = r#"
local s = redis.call('INCR', KEYS[5])
redis.call('HSET', KEYS[1], 'state', 'queued', 'client', ARGV[1], 'cseq', s,
  'req', ARGV[3], 'expires', ARGV[4])
redis.call('EXPIRE', KEYS[1], ARGV[5])
redis.call('RPUSH', KEYS[2], s .. ':' .. ARGV[2])
redis.call('SADD', KEYS[4], ARGV[1])
if redis.call('LLEN', KEYS[2]) == 1 then redis.call('RPUSH', KEYS[3], ARGV[1]) end
redis.call('RPUSH', KEYS[6], 1)
redis.call('LTRIM', KEYS[6], -tonumber(ARGV[7]), -1)
redis.call('RPUSH', KEYS[8], 1)
if ARGV[6] == '1' then redis.call('SET', KEYS[7], ARGV[2], 'EX', ARGV[5]) end
return redis.call('LLEN', KEYS[2]) - 1
"#;

/// Queue length and the cseq at its head, for each client with jobs queued.
const STATS: &str = r#"
local out = {}
for _, c in ipairs(redis.call('SMEMBERS', KEYS[1])) do
  local q = ARGV[1] .. ':q:' .. c
  local n = redis.call('LLEN', q)
  if n > 0 then
    out[#out + 1] = c
    out[#out + 1] = tostring(n)
    out[#out + 1] = string.match(redis.call('LINDEX', q, 0), '^(%d+):') or '0'
  end
end
return out
"#;

/// Puts jobs whose worker went silent back at the front of their queue,
/// then repairs the turn order: every client with queued jobs in the ring
/// exactly once, and `backlog` one token per queued job.
/// KEYS: running, ring, clients, backlog. ARGV: prefix, cutoff, max.
const RECLAIM: &str = r#"
local ids = redis.call('ZRANGEBYSCORE', KEYS[1], '-inf', ARGV[2], 'LIMIT', 0, ARGV[3])
local back = 0
for _, id in ipairs(ids) do
  redis.call('ZREM', KEYS[1], id)
  local j = ARGV[1] .. ':job:' .. id
  local f = redis.call('HMGET', j, 'state', 'client', 'cseq')
  if (f[1] == 'queued' or f[1] == 'running') and f[2] then
    redis.call('HSET', j, 'state', 'queued')
    redis.call('LPUSH', ARGV[1] .. ':q:' .. f[2], f[3] .. ':' .. id)
    redis.call('SADD', KEYS[3], f[2])
    redis.call('RPUSH', KEYS[4], 1)
    back = back + 1
  end
end
local queued = 0
for _, c in ipairs(redis.call('SMEMBERS', KEYS[3])) do
  local n = redis.call('LLEN', ARGV[1] .. ':q:' .. c)
  queued = queued + n
  if n == 0 then
    redis.call('SREM', KEYS[3], c)
    redis.call('LREM', KEYS[2], 0, c)
  else
    local pos = redis.call('LPOS', KEYS[2], c, 'COUNT', 0)
    if #pos ~= 1 then
      redis.call('LREM', KEYS[2], 0, c)
      redis.call('RPUSH', KEYS[2], c)
    end
  end
end
local have = redis.call('LLEN', KEYS[4])
if have > queued then
  redis.call('LTRIM', KEYS[4], have - queued, -1)
  if queued == 0 then redis.call('DEL', KEYS[4]) end
elseif have < queued then
  for i = 1, queued - have, 1000 do
    local t = {}
    for j = 1, math.min(1000, queued - have - i + 1) do t[j] = 1 end
    redis.call('RPUSH', KEYS[4], unpack(t))
  end
end
return back
"#;

/// The client's default reply timeout (500 ms) is shorter than a blocking
/// read, and tight for a busy Redis during a burst.
async fn connect_with_timeout(
    client: &redis::Client,
    reply: Duration,
) -> redis::RedisResult<ConnectionManager> {
    let cfg = redis::aio::ConnectionManagerConfig::new().set_response_timeout(Some(reply));
    ConnectionManager::new_with_config(client.clone(), cfg).await
}

fn now_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

fn redis_err(e: redis::RedisError) -> Status {
    Status::unavailable(format!("job queue: {e}"))
}

/// A client id usable in Redis keys: 1-64 of `A-Z a-z 0-9 . _ -`.
pub fn valid_client_id(s: &str) -> bool {
    (1..=64).contains(&s.len())
        && s.bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'_' | b'-'))
}

/// FNV-1a 64 over the request with its request_id cleared: stable across
/// processes and versions, unlike the std hasher.
fn dedup_hash(req: &pb::IsochroneRequest) -> u64 {
    let mut r = req.clone();
    r.request_id.clear();
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in r.encode_to_vec() {
        h ^= b as u64;
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

/// Unguessable part of a job id: results are fetched by id alone.
fn random_u64() -> u64 {
    use std::hash::{BuildHasher, Hasher};
    let mut h = std::collections::hash_map::RandomState::new().build_hasher();
    h.write_u128(
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0),
    );
    h.finish()
}

/// A job a worker has taken.
pub struct Taken {
    pub client: String,
    pub id: String,
    /// State before it was taken: `queued`, `running` (reclaimed), or
    /// empty / final when there is nothing to run.
    state: String,
    req: Vec<u8>,
    expires: u64,
    attempts: u64,
}

/// One client's queue, as last read.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Queue {
    len: u64,
    /// cseq of the job at its head.
    head: u64,
}

/// Jobs that run before a job with `rank` jobs ahead in its own queue:
/// those, and at most `rank` from every other client's queue.
fn ahead(queues: &HashMap<String, Queue>, client: &str, rank: u64) -> u64 {
    rank + queues
        .iter()
        .filter(|(c, _)| c.as_str() != client)
        .map(|(_, q)| q.len.min(rank))
        .sum::<u64>()
}

/// Measured for at least this many seconds before the measured rate alone
/// is trusted; the first seconds of a burst are slow while workers start.
const MIN_SPAN_S: usize = 10;

/// Jobs finished per second from per-second counts, newest first, and the
/// span in seconds since the oldest second with a completion. Dividing by
/// that span, not the whole window, keeps the rate right a few seconds into
/// a burst.
fn recent_rate(per_s_newest_first: &[u64]) -> (f64, usize) {
    let done: u64 = per_s_newest_first.iter().sum();
    match per_s_newest_first.iter().rposition(|&n| n > 0) {
        Some(oldest) => (done as f64 / (oldest + 1) as f64, oldest + 1),
        None => (0.0, 0),
    }
}

#[derive(Clone, Default)]
struct Counters {
    /// Jobs finished per second, recent.
    rate: f64,
    /// Seconds the rate was measured over.
    span_s: usize,
    /// Clients with queued jobs.
    queues: Arc<HashMap<String, Queue>>,
}

pub struct Jobs {
    cfg: JobsConfig,
    client: redis::Client,
    con: ConnectionManager,
    workers: usize,
    counters: watch::Receiver<Counters>,
    /// Watchers waiting for a job to reach a final state, on this replica.
    waiting: Arc<Mutex<HashMap<String, Vec<mpsc::Sender<()>>>>>,
    pop: Script,
    submit: Script,
    stats: Script,
    reclaim: Script,
}

struct JobRow {
    state: String,
    client: String,
    cseq: u64,
    result: Option<Vec<u8>>,
    error_code: Option<i32>,
    error_msg: Option<String>,
}

impl Jobs {
    /// Connects and starts the counter and event tasks (API replicas);
    /// workers are started by [`Jobs::spawn_workers`].
    pub async fn connect(cfg: JobsConfig, search_threads: usize) -> anyhow::Result<Arc<Jobs>> {
        let client = redis::Client::open(cfg.redis_url.as_str())?;
        let con = connect_with_timeout(&client, Duration::from_secs(5)).await?;
        let workers = if cfg.workers > 0 {
            cfg.workers
        } else {
            search_threads.max(1)
        };
        let (tx, rx) = watch::channel(Counters::default());
        let jobs = Arc::new(Jobs {
            cfg,
            client,
            con,
            workers,
            counters: rx,
            waiting: Arc::new(Mutex::new(HashMap::new())),
            pop: Script::new(POP),
            submit: Script::new(SUBMIT),
            stats: Script::new(STATS),
            reclaim: Script::new(RECLAIM),
        });
        if jobs.cfg.api {
            jobs.clone().spawn_counter_task(tx);
            jobs.clone().spawn_event_task();
        }
        Ok(jobs)
    }

    pub fn api(&self) -> bool {
        self.cfg.api
    }

    fn key(&self, s: &str) -> String {
        format!("{}:{s}", self.cfg.key_prefix)
    }

    /// Jobs/s for wait estimates: measured once it covers MIN_SPAN_S,
    /// before that the larger of measured and assumed.
    fn rate(&self, c: &Counters) -> f64 {
        let assumed = if self.cfg.assumed_rate_per_s > 0.0 {
            self.cfg.assumed_rate_per_s
        } else {
            self.workers as f64 * 20.0
        };
        if c.span_s >= MIN_SPAN_S {
            c.rate
        } else {
            c.rate.max(assumed)
        }
    }

    fn wait_for(&self, position: u64, c: &Counters) -> u32 {
        ((position + 1) as f64 / self.rate(c))
            .ceil()
            .min(u32::MAX as f64) as u32
    }

    /// Jobs ahead of a queued job.
    fn position(c: &Counters, client: &str, cseq: u64) -> u64 {
        let rank = match c.queues.get(client) {
            Some(q) => cseq.saturating_sub(q.head),
            None => 0, // queued in the last second, or being taken
        };
        ahead(&c.queues, client, rank)
    }

    /// Half the remaining wait: a client following it polls about
    /// log2(wait) times per job.
    fn poll_after(wait_s: u32) -> u32 {
        (wait_s / 2).clamp(1, 60)
    }

    /// Reads the queues and the recent finish rate once a second, so
    /// submissions and watchers never ask Redis for them.
    fn spawn_counter_task(self: Arc<Self>, tx: watch::Sender<Counters>) {
        tokio::spawn(async move {
            let mut con = self.con.clone();
            let mut tick = tokio::time::interval(Duration::from_secs(1));
            loop {
                tick.tick().await;
                let now = now_s();
                // Whole seconds only: the current one is still filling.
                let keys: Vec<String> = (1..=RATE_WINDOW_S)
                    .map(|i| self.key(&format!("rate:{}", now - i)))
                    .collect();
                let rates: redis::RedisResult<Vec<Option<u64>>> =
                    redis::cmd("MGET").arg(&keys).query_async(&mut con).await;
                let queues: redis::RedisResult<Vec<String>> = self
                    .stats
                    .key(self.key("clients"))
                    .arg(&self.cfg.key_prefix)
                    .invoke_async(&mut con)
                    .await;
                match (rates, queues) {
                    (Ok(r), Ok(q)) => {
                        let per_s: Vec<u64> = r.iter().map(|x| x.unwrap_or(0)).collect();
                        let (rate, span_s) = recent_rate(&per_s);
                        let queues = q
                            .as_chunks::<3>()
                            .0
                            .iter()
                            .map(|t| {
                                (
                                    t[0].clone(),
                                    Queue {
                                        len: t[1].parse().unwrap_or(0),
                                        head: t[2].parse().unwrap_or(0),
                                    },
                                )
                            })
                            .collect();
                        let _ = tx.send(Counters {
                            rate,
                            span_s,
                            queues: Arc::new(queues),
                        });
                    }
                    (Err(e), _) | (_, Err(e)) => tracing::warn!(error = %e, "job counters"),
                }
            }
        });
    }

    /// One pub/sub subscription per replica; wakes the local watchers of
    /// each finished job.
    fn spawn_event_task(self: Arc<Self>) {
        tokio::spawn(async move {
            use tokio_stream::StreamExt;
            loop {
                let sub = async {
                    let mut ps = self.client.get_async_pubsub().await?;
                    ps.subscribe(self.key("events")).await?;
                    let mut msgs = ps.on_message();
                    while let Some(m) = msgs.next().await {
                        let id: String = m.get_payload()?;
                        let senders = self.waiting.lock().unwrap().remove(&id);
                        for s in senders.into_iter().flatten() {
                            let _ = s.try_send(());
                        }
                    }
                    Ok::<(), redis::RedisError>(())
                };
                if let Err(e) = sub.await {
                    tracing::warn!(error = %e, "job events subscription; retrying");
                }
                tokio::time::sleep(Duration::from_secs(1)).await;
            }
        });
    }

    /// Queues each request for `client`, or refuses it when its wait would
    /// be too long.
    pub async fn submit(
        &self,
        client: &str,
        reqs: Vec<pb::IsochroneRequest>,
    ) -> Result<Vec<pb::JobTicket>, Status> {
        if reqs.len() > self.cfg.max_submit {
            return Err(Status::invalid_argument(format!(
                "at most {} requests per SubmitIsochrone",
                self.cfg.max_submit
            )));
        }
        let mut con = self.con.clone();
        let c = self.counters.borrow().clone();
        // Jobs this client has queued, read now: the shared counters are up
        // to a second old, and in a burst's first second every call would
        // see an empty queue.
        let mut mine: u64 = redis::cmd("LLEN")
            .arg(self.key(&format!("q:{client}")))
            .query_async(&mut con)
            .await
            .map_err(redis_err)?;
        let mut out = Vec::with_capacity(reqs.len());
        for req in reqs {
            let rid = req.request_id.clone();
            let refuse = |code: tonic::Code, msg: String| pb::JobTicket {
                request_id: rid.clone(),
                error: Some(pb::ItemError {
                    code: code as i32,
                    message: msg,
                }),
                ..Default::default()
            };
            if req.center.is_none() || req.durations_s.is_empty() {
                out.push(refuse(
                    tonic::Code::InvalidArgument,
                    "center and durations_s are required".into(),
                ));
                continue;
            }
            // Reuse an identical job that is queued, running or kept.
            let dkey = self.key(&format!("dedup:{:016x}", dedup_hash(&req)));
            if self.cfg.dedup {
                let existing: Option<String> = redis::cmd("GET")
                    .arg(&dkey)
                    .query_async(&mut con)
                    .await
                    .map_err(redis_err)?;
                if let Some(id) = existing {
                    if let Some(row) = self.row(&mut con, &id).await? {
                        if matches!(row.state.as_str(), "queued" | "running" | "done") {
                            let (position, wait) = if row.state == "queued" {
                                let p = Self::position(&c, &row.client, row.cseq);
                                (p, self.wait_for(p, &c))
                            } else {
                                (0, 0)
                            };
                            out.push(pb::JobTicket {
                                job_id: id,
                                request_id: rid,
                                position,
                                estimated_wait_s: wait,
                                poll_after_s: Self::poll_after(wait),
                                deduplicated: true,
                                error: None,
                            });
                            continue;
                        }
                    }
                }
            }
            let position = ahead(&c.queues, client, mine);
            let wait = self.wait_for(position, &c);
            if wait as u64 > self.cfg.max_wait_s {
                out.push(refuse(
                    tonic::Code::ResourceExhausted,
                    format!(
                        "queue full for client {client}: estimated wait {wait} s exceeds {} s; \
                         retry later",
                        self.cfg.max_wait_s
                    ),
                ));
                continue;
            }
            let id = format!("{:016x}{:016x}", random_u64(), random_u64());
            let ttl = self.cfg.queue_ttl_s + self.cfg.result_ttl_s;
            let rank: u64 = self
                .submit
                .key(self.key(&format!("job:{id}")))
                .key(self.key(&format!("q:{client}")))
                .key(self.key("ring"))
                .key(self.key("clients"))
                .key(self.key(&format!("cseq:{client}")))
                .key(self.key("wake"))
                .key(&dkey)
                .key(self.key("backlog"))
                .arg(client)
                .arg(&id)
                .arg(req.encode_to_vec())
                .arg(now_s() + self.cfg.queue_ttl_s)
                .arg(ttl)
                .arg(if self.cfg.dedup { "1" } else { "0" })
                .arg(WAKE_CAP)
                .invoke_async(&mut con)
                .await
                .map_err(redis_err)?;
            // Other calls for this client may have queued jobs meanwhile.
            mine = mine.max(rank) + 1;
            let position = ahead(&c.queues, client, rank);
            let wait = self.wait_for(position, &c);
            out.push(pb::JobTicket {
                job_id: id,
                request_id: rid,
                position,
                estimated_wait_s: wait,
                poll_after_s: Self::poll_after(wait),
                deduplicated: false,
                error: None,
            });
        }
        Ok(out)
    }

    async fn row(&self, con: &mut ConnectionManager, id: &str) -> Result<Option<JobRow>, Status> {
        let v: Vec<Option<Vec<u8>>> = redis::cmd("HMGET")
            .arg(self.key(&format!("job:{id}")))
            .arg(&[
                "state",
                "client",
                "cseq",
                "result",
                "error_code",
                "error_msg",
            ])
            .query_async(con)
            .await
            .map_err(redis_err)?;
        let text =
            |b: &Option<Vec<u8>>| b.as_ref().map(|b| String::from_utf8_lossy(b).into_owned());
        let Some(state) = text(&v[0]) else {
            return Ok(None);
        };
        Ok(Some(JobRow {
            state,
            client: text(&v[1]).unwrap_or_default(),
            cseq: text(&v[2]).and_then(|s| s.parse().ok()).unwrap_or(0),
            result: v[3].clone(),
            error_code: text(&v[4]).and_then(|s| s.parse().ok()),
            error_msg: text(&v[5]),
        }))
    }

    /// Current status of a job.
    pub async fn get(&self, id: &str) -> Result<pb::JobStatus, Status> {
        let mut con = self.con.clone();
        let row = self
            .row(&mut con, id)
            .await?
            .ok_or_else(|| Status::not_found("unknown job, or its result has expired"))?;
        Ok(self.status(id, row))
    }

    fn status(&self, id: &str, row: JobRow) -> pb::JobStatus {
        let c = self.counters.borrow().clone();
        let mut st = pb::JobStatus {
            job_id: id.to_string(),
            ..Default::default()
        };
        match row.state.as_str() {
            "queued" => {
                st.state = pb::JobState::Queued as i32;
                st.position = Self::position(&c, &row.client, row.cseq);
                st.estimated_wait_s = self.wait_for(st.position, &c);
                st.poll_after_s = Self::poll_after(st.estimated_wait_s);
            }
            "running" => {
                st.state = pb::JobState::Running as i32;
                st.estimated_wait_s = 1;
                st.poll_after_s = 1;
            }
            "done" => {
                st.state = pb::JobState::Done as i32;
                st.result = row.result.and_then(|b| crate::stored::decode(&b));
            }
            s => {
                st.state = if s == "expired" {
                    pb::JobState::Expired
                } else {
                    pb::JobState::Failed
                } as i32;
                st.error = Some(pb::ItemError {
                    code: row.error_code.unwrap_or(tonic::Code::Internal as i32),
                    message: row.error_msg.unwrap_or_default(),
                });
            }
        }
        st
    }

    /// Status updates every few seconds until the job is final.
    pub fn watch(self: Arc<Self>, id: String) -> ReceiverStream<Result<pb::JobStatus, Status>> {
        let (tx, rx) = mpsc::channel(4);
        tokio::spawn(async move {
            let (wake_tx, mut wake) = mpsc::channel(1);
            self.waiting
                .lock()
                .unwrap()
                .entry(id.clone())
                .or_default()
                .push(wake_tx);
            let mut tick = tokio::time::interval(Duration::from_secs(5));
            tick.tick().await;
            // (client, cseq, rounds since Redis was asked) while queued.
            let mut queued: Option<(String, u64, u32)> = None;
            let mut con = self.con.clone();
            loop {
                // Ask Redis at the start, on a finish event, and every 30 s
                // as a safety net; in between, refresh the position from the
                // shared counters.
                let st = match &queued {
                    Some((client, cseq, rounds)) if *rounds < 6 => Ok(self.status(
                        &id,
                        JobRow {
                            state: "queued".into(),
                            client: client.clone(),
                            cseq: *cseq,
                            result: None,
                            error_code: None,
                            error_msg: None,
                        },
                    )),
                    _ => match self.row(&mut con, &id).await {
                        Ok(Some(row)) => {
                            queued =
                                (row.state == "queued").then(|| (row.client.clone(), row.cseq, 0));
                            Ok(self.status(&id, row))
                        }
                        Ok(None) => {
                            Err(Status::not_found("unknown job, or its result has expired"))
                        }
                        Err(e) => Err(e),
                    },
                };
                let st = match st {
                    Ok(s) => s,
                    Err(e) => {
                        let _ = tx.send(Err(e)).await;
                        break;
                    }
                };
                let final_state = st.state >= pb::JobState::Done as i32;
                if tx.send(Ok(st)).await.is_err() {
                    break; // client went away
                }
                if final_state {
                    break;
                }
                tokio::select! {
                    _ = wake.recv() => { queued = None; }
                    _ = tick.tick() => {
                        if let Some((_, _, r)) = &mut queued { *r += 1; }
                    }
                }
            }
            // Drop this watcher's registration, if still there.
            let mut w = self.waiting.lock().unwrap();
            if let Some(v) = w.get_mut(&id) {
                v.retain(|s| !s.is_closed());
                if v.is_empty() {
                    w.remove(&id);
                }
            }
        });
        ReceiverStream::new(rx)
    }

    /// Starts `workers` loops that take jobs and run them on the search
    /// pool, and a task that puts back jobs of workers that died.
    pub fn spawn_workers(
        self: Arc<Self>,
        engine: Arc<Engine>,
        pool: Arc<rayon::ThreadPool>,
        permits: Arc<Semaphore>,
    ) {
        for _ in 0..self.workers {
            let (jobs, engine, pool, permits) =
                (self.clone(), engine.clone(), pool.clone(), permits.clone());
            tokio::spawn(async move {
                loop {
                    if let Err(e) = jobs.worker_loop(&engine, &pool, &permits).await {
                        tracing::warn!(error = %e, "job worker; restarting");
                        tokio::time::sleep(Duration::from_secs(1)).await;
                    }
                }
            });
        }
        let jobs = self.clone();
        tokio::spawn(async move {
            let mut con = jobs.con.clone();
            let every = (jobs.cfg.claim_idle_s / 4).clamp(1, 30);
            let mut tick = tokio::time::interval(Duration::from_secs(every));
            loop {
                tick.tick().await;
                let back: redis::RedisResult<u64> = jobs
                    .reclaim
                    .key(jobs.key("running"))
                    .key(jobs.key("ring"))
                    .key(jobs.key("clients"))
                    .key(jobs.key("backlog"))
                    .arg(&jobs.cfg.key_prefix)
                    .arg(now_s().saturating_sub(jobs.cfg.claim_idle_s))
                    .arg(100)
                    .invoke_async(&mut con)
                    .await;
                match back {
                    Ok(0) => {}
                    Ok(n) => tracing::warn!(jobs = n, "requeued jobs of silent workers"),
                    Err(e) => tracing::warn!(error = %e, "job reclaim"),
                }
            }
        });
        tracing::info!(workers = self.workers, "job workers started");
    }

    async fn worker_loop(
        &self,
        engine: &Arc<Engine>,
        pool: &Arc<rayon::ThreadPool>,
        permits: &Arc<Semaphore>,
    ) -> redis::RedisResult<()> {
        // Own connection: BLPOP holds it.
        let mut blocking =
            connect_with_timeout(&self.client, Duration::from_secs(BLOCK_S + 3)).await?;
        let mut con = self.con.clone();
        loop {
            match self.take().await? {
                Some(t) => self.run_one(&mut con, t, engine, pool, permits).await?,
                None => {
                    // Nothing queued: wait for a submission's token.
                    let _: Option<(String, String)> = redis::cmd("BLPOP")
                        .arg(self.key("wake"))
                        .arg(BLOCK_S)
                        .query_async(&mut blocking)
                        .await?;
                }
            }
        }
    }

    /// Takes the next job in the clients' turn order and marks it running.
    /// Workers call it; public for tests.
    pub async fn take(&self) -> redis::RedisResult<Option<Taken>> {
        let mut con = self.con.clone();
        let popped: Option<Vec<Vec<u8>>> = self
            .pop
            .key(self.key("ring"))
            .key(self.key("clients"))
            .key(self.key("running"))
            .key(self.key("backlog"))
            .arg(&self.cfg.key_prefix)
            .arg(now_s())
            .invoke_async(&mut con)
            .await?;
        let text = |b: &[u8]| String::from_utf8_lossy(b).into_owned();
        Ok(match popped {
            Some(mut v) if v.len() == 6 => Some(Taken {
                client: text(&v[0]),
                id: text(&v[1]),
                state: text(&v[2]),
                req: std::mem::take(&mut v[3]),
                expires: text(&v[4]).parse().unwrap_or(0),
                attempts: text(&v[5]).parse().unwrap_or(0),
            }),
            _ => None,
        })
    }

    async fn run_one(
        &self,
        con: &mut ConnectionManager,
        t: Taken,
        engine: &Arc<Engine>,
        pool: &Arc<rayon::ThreadPool>,
        permits: &Arc<Semaphore>,
    ) -> redis::RedisResult<()> {
        let id = t.id.as_str();
        if !matches!(t.state.as_str(), "queued" | "running") {
            return Ok(()); // expired key, or already final
        }
        if t.attempts > MAX_ATTEMPTS {
            return self
                .finish(
                    con,
                    id,
                    "failed",
                    None,
                    Some((
                        tonic::Code::Internal,
                        format!("taken {MAX_ATTEMPTS} times by workers that stopped"),
                    )),
                )
                .await;
        }
        if now_s() > t.expires {
            return self
                .finish(
                    con,
                    id,
                    "expired",
                    None,
                    Some((
                        tonic::Code::DeadlineExceeded,
                        "waited longer than the queue TTL".into(),
                    )),
                )
                .await;
        }
        let Ok(req) = pb::IsochroneRequest::decode(t.req.as_slice()) else {
            return self
                .finish(
                    con,
                    id,
                    "failed",
                    None,
                    Some((tonic::Code::Internal, "unreadable request".into())),
                )
                .await;
        };
        // Encoded for storage on the search pool too: it costs 0.2-1 ms.
        let r = crate::service::run_on_pool(engine, pool, permits, move |e| {
            e.isochrone(&req, None)
                .map(|resp| crate::stored::encode(&resp))
        })
        .await;
        match r {
            Ok(stored) => self.finish(con, id, "done", Some(stored), None).await,
            Err(s) => {
                self.finish(
                    con,
                    id,
                    "failed",
                    None,
                    Some((s.code(), s.message().to_string())),
                )
                .await
            }
        }
    }

    async fn finish(
        &self,
        con: &mut ConnectionManager,
        id: &str,
        state: &str,
        result: Option<Vec<u8>>,
        error: Option<(tonic::Code, String)>,
    ) -> redis::RedisResult<()> {
        let jkey = self.key(&format!("job:{id}"));
        let rkey = self.key(&format!("rate:{}", now_s()));
        let mut pipe = redis::pipe();
        pipe.atomic()
            .cmd("HSET")
            .arg(&jkey)
            .arg("state")
            .arg(state)
            .ignore()
            .cmd("HDEL")
            .arg(&jkey)
            .arg("req")
            .ignore()
            .cmd("ZREM")
            .arg(self.key("running"))
            .arg(id)
            .ignore();
        if let Some(r) = result {
            pipe.cmd("HSET").arg(&jkey).arg("result").arg(r).ignore();
        }
        if let Some((code, msg)) = error {
            pipe.cmd("HSET")
                .arg(&jkey)
                .arg("error_code")
                .arg(code as i32)
                .arg("error_msg")
                .arg(msg)
                .ignore();
        }
        pipe.cmd("EXPIRE")
            .arg(&jkey)
            .arg(self.cfg.result_ttl_s)
            .ignore()
            .cmd("PUBLISH")
            .arg(self.key("events"))
            .arg(id)
            .ignore();
        if state == "done" {
            pipe.cmd("INCR")
                .arg(&rkey)
                .ignore()
                .cmd("EXPIRE")
                .arg(&rkey)
                .arg(120)
                .ignore();
        }
        pipe.query_async::<()>(con).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dedup_ignores_request_id_only() {
        let a = pb::IsochroneRequest {
            request_id: "a".into(),
            center: Some(pb::LatLng {
                lat: -6.2,
                lng: 106.8,
            }),
            durations_s: vec![600],
            ..Default::default()
        };
        let mut b = a.clone();
        b.request_id = "b".into();
        assert_eq!(dedup_hash(&a), dedup_hash(&b));
        b.durations_s = vec![900];
        assert_ne!(dedup_hash(&a), dedup_hash(&b));
    }

    #[test]
    fn rate_uses_the_span_with_completions() {
        assert_eq!(recent_rate(&[0; 30]), (0.0, 0));
        // Burst started 5 s ago at 60/s.
        let mut v = vec![60; 5];
        v.extend([0; 25]);
        assert_eq!(recent_rate(&v), (60.0, 5));
        // Idle for the last 2 s after 10 s at 50/s.
        let mut v = vec![0, 0];
        v.extend([50; 10]);
        v.extend([0; 18]);
        let (r, span) = recent_rate(&v);
        assert!((r - 500.0 / 12.0).abs() < 1e-9);
        assert_eq!(span, 12);
    }

    #[test]
    fn a_small_client_waits_for_its_turn_not_the_big_queue() {
        let q = |len| Queue { len, head: 1 };
        let mut queues = HashMap::new();
        queues.insert("big".to_string(), q(30_000));
        queues.insert("small".to_string(), q(5));
        // small's last job: 4 of its own ahead, and 4 of big's.
        assert_eq!(ahead(&queues, "small", 4), 8);
        // big's 100th job: 99 own, and all 5 of small's.
        assert_eq!(ahead(&queues, "big", 99), 104);
        // A new client goes first in its turn.
        assert_eq!(ahead(&queues, "new", 0), 0);
    }

    #[test]
    fn client_ids_are_safe_key_parts() {
        assert!(valid_client_id("app-1.prod_eu"));
        assert!(!valid_client_id(""));
        assert!(!valid_client_id("a:b"));
        assert!(!valid_client_id("a b"));
        assert!(!valid_client_id(&"x".repeat(65)));
    }

    #[test]
    fn poll_hint_is_bounded() {
        assert_eq!(Jobs::poll_after(0), 1);
        assert_eq!(Jobs::poll_after(30), 15);
        assert_eq!(Jobs::poll_after(600), 60);
    }
}
