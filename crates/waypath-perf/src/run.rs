//! Load runs against a server over gRPC.
//!
//! - Closed loop: a fixed number of requests in flight; finds the throughput
//!   the server sustains.
//! - Open loop: requests sent on a fixed schedule whatever the server does;
//!   latency is measured from the scheduled send time, so queueing in the
//!   server shows up instead of slowing the client down (no coordinated
//!   omission).

use crate::profile::Generator;
use crate::stats::Latency;
use anyhow::Result;
use prost::Message;
use serde::Serialize;
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use tonic::transport::Channel;
use waypath_proto::v1::waypath_client::WaypathClient;

const CALL_TIMEOUT: Duration = Duration::from_secs(30);

#[derive(Clone)]
pub struct Target {
    clients: Vec<WaypathClient<Channel>>,
}

impl Target {
    /// `connections` HTTP/2 connections, used round-robin.
    pub async fn connect(addr: &str, connections: usize) -> Result<Target> {
        let mut clients = Vec::new();
        for _ in 0..connections.max(1) {
            let ch = Channel::from_shared(addr.to_string())?.connect().await?;
            clients.push(
                WaypathClient::new(ch)
                    .max_decoding_message_size(256 << 20)
                    .max_encoding_message_size(16 << 20),
            );
        }
        Ok(Target { clients })
    }

    pub fn client(&self, i: usize) -> WaypathClient<Channel> {
        self.clients[i % self.clients.len()].clone()
    }
}

/// One finished call.
struct Sample {
    kind: usize,
    ms: f64,
    /// gRPC status code name, or `ok`.
    status: String,
    bytes: usize,
}

#[derive(Debug, Serialize)]
pub struct TypeResult {
    pub name: String,
    pub latency: Latency,
}

#[derive(Debug, Serialize)]
pub struct Step {
    /// `closed` or `open`.
    pub kind: &'static str,
    /// In-flight requests (closed) or target requests/s (open).
    pub load: f64,
    pub duration_s: f64,
    pub sent: usize,
    pub ok: usize,
    pub errors: BTreeMap<String, usize>,
    /// Open loop only: requests not sent because the in-flight cap was hit.
    pub dropped: usize,
    pub achieved_rps: f64,
    pub latency: Latency,
    pub response_kb_mean: f64,
    pub per_type: Vec<TypeResult>,
}

impl Step {
    pub fn error_share(&self) -> f64 {
        let e: usize = self.errors.values().sum();
        (e + self.dropped) as f64 / self.sent.max(1) as f64
    }

    pub fn line(&self) -> String {
        let load = match self.kind {
            "closed" => format!("{:>4} in flight", self.load),
            _ => format!("{:>5} req/s offered", self.load),
        };
        let errs: usize = self.errors.values().sum();
        format!(
            "{} {load}: {:7.1} req/s ok, p50 {:7.1} p90 {:7.1} p99 {:7.1} max {:7.1} ms, {} errors, {} dropped, {:.0} KB/resp",
            self.kind,
            self.achieved_rps,
            self.latency.p50_ms,
            self.latency.p90_ms,
            self.latency.p99_ms,
            self.latency.max_ms,
            errs,
            self.dropped,
            self.response_kb_mean
        )
    }
}

async fn call(
    mut c: WaypathClient<Channel>,
    req: waypath_proto::v1::IsochroneRequest,
) -> (String, usize) {
    let mut r = tonic::Request::new(req);
    r.set_timeout(CALL_TIMEOUT);
    match tokio::time::timeout(CALL_TIMEOUT + Duration::from_secs(1), c.isochrone(r)).await {
        Ok(Ok(resp)) => ("ok".into(), resp.get_ref().encoded_len()),
        Ok(Err(s)) => (format!("{:?}", s.code()), 0),
        Err(_) => ("DeadlineExceeded".into(), 0),
    }
}

fn summarise(
    kind: &'static str,
    load: f64,
    elapsed: f64,
    sent: usize,
    dropped: usize,
    samples: Vec<Sample>,
    names: &[String],
) -> Step {
    let mut errors = BTreeMap::new();
    let mut all = Vec::new();
    let mut per: Vec<Vec<f64>> = vec![Vec::new(); names.len()];
    let (mut ok, mut bytes) = (0usize, 0usize);
    for s in samples {
        if s.status == "ok" {
            ok += 1;
            bytes += s.bytes;
            all.push(s.ms);
            per[s.kind].push(s.ms);
        } else {
            *errors.entry(s.status).or_insert(0) += 1;
        }
    }
    Step {
        kind,
        load,
        duration_s: elapsed,
        sent,
        ok,
        errors,
        dropped,
        achieved_rps: ok as f64 / elapsed.max(1e-9),
        latency: Latency::of(&mut all),
        response_kb_mean: bytes as f64 / ok.max(1) as f64 / 1024.0,
        per_type: names
            .iter()
            .zip(per.iter_mut())
            .map(|(n, v)| TypeResult {
                name: n.clone(),
                latency: Latency::of(v),
            })
            .collect(),
    }
}

/// Closed loop: `concurrency` workers each send, wait, send again. A
/// `warmup` phase runs first and is not counted.
pub async fn closed(
    t: &Target,
    gen: Arc<Mutex<Generator>>,
    concurrency: usize,
    warmup: Duration,
    duration: Duration,
) -> Step {
    let names: Vec<String> = gen
        .lock()
        .unwrap()
        .profile
        .requests
        .iter()
        .map(|r| r.name.clone())
        .collect();
    let start = Instant::now();
    let measure_from = start + warmup;
    let end = measure_from + duration;
    let samples = Arc::new(Mutex::new(Vec::new()));
    let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let mut tasks = Vec::new();
    for w in 0..concurrency {
        let (t, gen, samples, sent) = (t.clone(), gen.clone(), samples.clone(), sent.clone());
        tasks.push(tokio::spawn(async move {
            let mut k = w;
            while Instant::now() < end {
                let (kind, req) = gen.lock().unwrap().next();
                let t0 = Instant::now();
                let (status, bytes) = call(t.client(k), req).await;
                k += concurrency;
                if t0 >= measure_from && t0 < end {
                    sent.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    samples.lock().unwrap().push(Sample {
                        kind,
                        ms: t0.elapsed().as_secs_f64() * 1e3,
                        status,
                        bytes,
                    });
                }
            }
        }));
    }
    for task in tasks {
        let _ = task.await;
    }
    let elapsed = duration.as_secs_f64();
    let samples = std::mem::take(&mut *samples.lock().unwrap());
    summarise(
        "closed",
        concurrency as f64,
        elapsed,
        sent.load(std::sync::atomic::Ordering::Relaxed),
        0,
        samples,
        &names,
    )
}

/// Open loop at `rate` requests/s for `duration`. At most `max_in_flight`
/// requests are outstanding; beyond that, requests are counted as dropped
/// (the server is past saturation).
pub async fn open(
    t: &Target,
    gen: Arc<Mutex<Generator>>,
    rate: f64,
    duration: Duration,
    max_in_flight: usize,
) -> Step {
    let names: Vec<String> = gen
        .lock()
        .unwrap()
        .profile
        .requests
        .iter()
        .map(|r| r.name.clone())
        .collect();
    let samples = Arc::new(Mutex::new(Vec::new()));
    let in_flight = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let total = (rate * duration.as_secs_f64()).round() as usize;
    let start = Instant::now();
    let (mut sent, mut dropped) = (0usize, 0usize);
    let mut tasks = Vec::new();
    while sent + dropped < total {
        let due = ((start.elapsed().as_secs_f64() * rate) as usize + 1).min(total);
        while sent + dropped < due {
            let i = sent + dropped;
            let scheduled = start + Duration::from_secs_f64(i as f64 / rate);
            if in_flight.load(std::sync::atomic::Ordering::Relaxed) >= max_in_flight {
                dropped += 1;
                continue;
            }
            let (kind, req) = gen.lock().unwrap().next();
            in_flight.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            let (c, samples, in_flight) = (t.client(i), samples.clone(), in_flight.clone());
            tasks.push(tokio::spawn(async move {
                let (status, bytes) = call(c, req).await;
                in_flight.fetch_sub(1, std::sync::atomic::Ordering::Relaxed);
                samples.lock().unwrap().push(Sample {
                    kind,
                    ms: scheduled.elapsed().as_secs_f64() * 1e3,
                    status,
                    bytes,
                });
            }));
            sent += 1;
        }
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    for task in tasks {
        let _ = task.await;
    }
    let samples = std::mem::take(&mut *samples.lock().unwrap());
    summarise(
        "open",
        rate,
        duration.as_secs_f64(),
        sent + dropped,
        dropped,
        samples,
        &names,
    )
}
