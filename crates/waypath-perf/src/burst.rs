//! Burst through the job queue: submit N requests at a set rate in batches,
//! then poll every job as a client would (after the server's `poll_after_s`
//! hint, capped), and watch a sample with WatchJob to record progress.
//!
//! Jobs are polled from when they are accepted, while later ones are still
//! being submitted. Completion times are when the client *saw* the result,
//! so they include up to one poll interval of lag; the watched sample (every
//! 10th accepted job, from the start) has no such lag.

use crate::profile::Generator;
use crate::stats::Latency;
use anyhow::Result;
use serde::Serialize;
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use tokio::sync::Semaphore;
use waypath_proto::v1 as pb;

use crate::run::Target;

pub struct Options {
    pub n: usize,
    /// Requests per second offered during the submit phase.
    pub rate: f64,
    /// Requests per SubmitIsochrone call.
    pub batch: usize,
    /// GetJob calls in flight at most.
    pub pollers: usize,
    /// Longest wait between polls of one job, seconds.
    pub max_poll_s: f64,
    /// Jobs followed with WatchJob.
    pub watch: usize,
    /// Give up on jobs not final after this long, seconds.
    pub give_up_s: f64,
    /// Sent as `x-client-id` on submissions.
    pub client_id: Option<String>,
}

#[derive(Debug, Serialize)]
pub struct WatchTrace {
    pub job_id: String,
    /// (seconds since burst start, state, position, estimated wait s).
    pub updates: Vec<(f64, String, u64, u32)>,
}

#[derive(Debug, Serialize)]
pub struct BurstReport {
    pub n: usize,
    pub offered_rate: f64,
    pub batch: usize,
    pub submit_phase_s: f64,
    pub accepted: usize,
    pub deduplicated: usize,
    pub refused: BTreeMap<String, usize>,
    pub submit_call_latency: Latency,
    /// Final states seen, by name.
    pub outcomes: BTreeMap<String, usize>,
    pub not_final: usize,
    /// From submit to the client seeing the result (includes poll lag).
    pub time_to_result: Latency,
    /// From the start of the burst until the last result was seen.
    pub drain_s: f64,
    pub done_per_s: f64,
    /// Actual time to result minus the estimate given at submit, seconds.
    pub estimate_error_s: Latency,
    pub get_job_calls: usize,
    /// GetJob calls that failed while the queue was unavailable, retried.
    pub get_job_retries: usize,
    pub client_id: Option<String>,
    pub watched: Vec<WatchTrace>,
}

struct Job {
    id: String,
    submitted: Instant,
    estimate_s: u32,
    next_poll: Instant,
}

fn state_name(s: i32) -> String {
    pb::JobState::try_from(s)
        .map(|s| {
            s.as_str_name()
                .trim_start_matches("JOB_STATE_")
                .to_lowercase()
        })
        .unwrap_or_else(|_| format!("state {s}"))
}

pub async fn run(t: &Target, gen: Arc<Mutex<Generator>>, o: &Options) -> Result<BurstReport> {
    let start = Instant::now();
    let jobs = Arc::new(Mutex::new(Vec::<Job>::new()));
    let refused = Arc::new(Mutex::new(BTreeMap::<String, usize>::new()));
    let dedup = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let call_ms = Arc::new(Mutex::new(Vec::new()));

    // Submit phase: one call per `batch` requests, on schedule. It runs in
    // its own task so jobs are polled while later ones are still submitted.
    let calls = o.n.div_ceil(o.batch.max(1));
    let (n, batch, rate, client_id0) = (o.n, o.batch, o.rate, o.client_id.clone());
    let (jobs_s, refused_s, dedup_s, call_ms_s, gen_s, t_s) = (
        jobs.clone(),
        refused.clone(),
        dedup.clone(),
        call_ms.clone(),
        gen.clone(),
        t.clone(),
    );
    let submitter = tokio::spawn(async move {
        let (jobs, refused, dedup, call_ms, gen, t) =
            (jobs_s, refused_s, dedup_s, call_ms_s, gen_s, t_s);
        let o_n = n;
        let mut tasks = Vec::new();
        for k in 0..calls {
            let at = start + Duration::from_secs_f64((k * batch) as f64 / rate);
            tokio::time::sleep_until(at.into()).await;
            let size = batch.min(o_n - k * batch);
            let reqs: Vec<_> = {
                let mut g = gen.lock().unwrap();
                (0..size).map(|_| g.next().1).collect()
            };
            let mut c = t.client(k);
            let client_id = client_id0.clone();
            let (jobs, refused, dedup, call_ms) = (
                jobs.clone(),
                refused.clone(),
                dedup.clone(),
                call_ms.clone(),
            );
            tasks.push(tokio::spawn(async move {
                let t0 = Instant::now();
                let mut req = tonic::Request::new(pb::SubmitIsochroneRequest { requests: reqs });
                if let Some(id) = &client_id {
                    req.metadata_mut()
                        .insert("x-client-id", id.parse().expect("client id"));
                }
                let r = c.submit_isochrone(req).await;
                call_ms
                    .lock()
                    .unwrap()
                    .push(t0.elapsed().as_secs_f64() * 1e3);
                match r {
                    Ok(resp) => {
                        let now = Instant::now();
                        for tk in resp.into_inner().tickets {
                            if let Some(e) = tk.error {
                                let code = format!("{:?}", tonic::Code::from(e.code));
                                *refused.lock().unwrap().entry(code).or_insert(0) += 1;
                                continue;
                            }
                            if tk.deduplicated {
                                dedup.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            }
                            jobs.lock().unwrap().push(Job {
                                id: tk.job_id,
                                submitted: t0,
                                estimate_s: tk.estimated_wait_s,
                                next_poll: now + Duration::from_secs(tk.poll_after_s.max(1) as u64),
                            });
                        }
                    }
                    Err(s) => {
                        *refused
                            .lock()
                            .unwrap()
                            .entry(format!("call {:?}", s.code()))
                            .or_insert(0) += size;
                    }
                }
            }));
        }
        for task in tasks {
            let _ = task.await;
        }
        start.elapsed().as_secs_f64()
    });
    let submitting = Arc::new(std::sync::atomic::AtomicBool::new(true));
    let submit_phase = {
        let submitting = submitting.clone();
        tokio::spawn(async move {
            let s = submitter.await.unwrap_or(0.0);
            submitting.store(false, std::sync::atomic::Ordering::Release);
            s
        })
    };

    // Watch a sample, spread over the first `watch * 10` accepted jobs, as
    // soon as they are accepted.
    let mut watchers = Vec::new();
    let mut watched_n = 0usize;
    let watch_every = 10usize;

    // Poll phase, alongside the submissions.
    let sem = Arc::new(Semaphore::new(o.pollers.max(1)));
    let mut outcomes = BTreeMap::<String, usize>::new();
    let (mut ttr, mut est_err) = (Vec::new(), Vec::new());
    let mut get_calls = 0usize;
    let mut get_retries = 0usize;
    let mut last_done = start;
    let give_up = start + Duration::from_secs_f64(o.give_up_s);
    let mut accepted = 0usize;
    let mut jobs_local: Vec<Job> = Vec::new();
    loop {
        let fresh = std::mem::take(&mut *jobs.lock().unwrap());
        accepted += fresh.len();
        for (i, j) in fresh.iter().enumerate() {
            if watched_n < o.watch && (accepted - fresh.len() + i).is_multiple_of(watch_every) {
                watched_n += 1;
                let mut c = t.client(watchers.len());
                let id = j.id.clone();
                watchers.push(tokio::spawn(async move {
                    let mut trace = WatchTrace {
                        job_id: id.clone(),
                        updates: Vec::new(),
                    };
                    if let Ok(resp) = c.watch_job(pb::GetJobRequest { job_id: id }).await {
                        let mut s = resp.into_inner();
                        while let Ok(Some(st)) = s.message().await {
                            trace.updates.push((
                                start.elapsed().as_secs_f64(),
                                state_name(st.state),
                                st.position,
                                st.estimated_wait_s,
                            ));
                        }
                    }
                    trace
                }));
            }
        }
        jobs_local.extend(fresh);
        let still_submitting = submitting.load(std::sync::atomic::Ordering::Acquire);
        if (jobs_local.is_empty() && !still_submitting) || Instant::now() >= give_up {
            break;
        }
        let mut jobs = std::mem::take(&mut jobs_local);
        let now = Instant::now();
        let (due, rest): (Vec<Job>, Vec<Job>) = jobs.into_iter().partition(|j| j.next_poll <= now);
        jobs = rest;
        let mut polls = Vec::new();
        for (i, j) in due.into_iter().enumerate() {
            let permit = sem.clone().acquire_owned().await?;
            let mut c = t.client(i);
            polls.push(tokio::spawn(async move {
                let r = c
                    .get_job(pb::GetJobRequest {
                        job_id: j.id.clone(),
                    })
                    .await;
                drop(permit);
                (j, r, Instant::now())
            }));
        }
        for p in polls {
            let (mut j, r, seen) = p.await?;
            get_calls += 1;
            match r {
                Ok(resp) => {
                    let st = resp.into_inner();
                    if st.state >= pb::JobState::Done as i32 {
                        *outcomes.entry(state_name(st.state)).or_insert(0) += 1;
                        let took = (seen - j.submitted).as_secs_f64();
                        ttr.push(took * 1e3);
                        est_err.push(took - j.estimate_s as f64);
                        last_done = last_done.max(seen);
                    } else {
                        let wait = (st.poll_after_s.max(1) as f64).min(o.max_poll_s);
                        j.next_poll = seen + Duration::from_secs_f64(wait);
                        jobs.push(j);
                    }
                }
                // The queue is briefly unreachable (Redis restarting): retry.
                Err(s)
                    if matches!(
                        s.code(),
                        tonic::Code::Unavailable | tonic::Code::Unknown | tonic::Code::Internal
                    ) =>
                {
                    get_retries += 1;
                    j.next_poll = seen + Duration::from_secs(1);
                    jobs.push(j);
                }
                Err(s) => {
                    *outcomes.entry(format!("get {:?}", s.code())).or_insert(0) += 1;
                }
            }
        }
        jobs_local = jobs;
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    let submit_phase_s = submit_phase.await.unwrap_or(0.0);
    let mut watched = Vec::new();
    for w in watchers {
        if let Ok(tr) = tokio::time::timeout(Duration::from_secs(5), w).await {
            watched.push(tr?);
        }
    }
    let refused = std::mem::take(&mut *refused.lock().unwrap());
    let mut call_ms = std::mem::take(&mut *call_ms.lock().unwrap());
    let drain_s = (last_done - start).as_secs_f64();
    let done = outcomes.get("done").copied().unwrap_or(0);
    let mut est_err_ms: Vec<f64> = est_err.iter().map(|s| s * 1e3).collect();
    let mut e = Latency::of(&mut est_err_ms);
    // Report seconds, not ms, for the estimate error.
    e.mean_ms /= 1e3;
    e.p50_ms /= 1e3;
    e.p90_ms /= 1e3;
    e.p99_ms /= 1e3;
    e.max_ms /= 1e3;
    Ok(BurstReport {
        n: o.n,
        offered_rate: o.rate,
        batch: o.batch,
        submit_phase_s,
        accepted,
        deduplicated: dedup.load(std::sync::atomic::Ordering::Relaxed),
        refused,
        submit_call_latency: Latency::of(&mut call_ms),
        outcomes,
        not_final: jobs_local.len(),
        time_to_result: Latency::of(&mut ttr),
        drain_s,
        done_per_s: done as f64 / drain_s.max(1e-9),
        estimate_error_s: e,
        get_job_calls: get_calls,
        get_job_retries: get_retries,
        client_id: o.client_id.clone(),
        watched,
    })
}
