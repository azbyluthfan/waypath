//! Runner: calls the provider for every pending job of a campaign, with
//! rate limits, retries, a monthly budget and an append-only call log.
//!
//! - **Pending:** jobs whose id has no `ok` or `no_route` record yet
//!   (failed jobs are tried again by the next run).
//! - **Budget:** every HTTP request counts. A run stops before exceeding
//!   `--max-calls` or the provider's `monthly_limit`. The monthly count is
//!   kept in the shared usage ledger ([`crate::usage`]), where each request
//!   is recorded before it is sent; if the ledger cannot be written, the
//!   request is not sent.
//! - **Departure:** the planned time, moved forward by whole weeks if it is
//!   no longer `min_lead_minutes` in the future.
//! - **Retries:** 429 (honouring `Retry-After`), timeouts and 5xx, with
//!   exponential backoff, up to `max_attempts`. A rejected API key stops the
//!   whole run.
//! - **Ctrl-C:** stops starting new jobs; calls in flight finish and are logged.

use anyhow::Result;
use chrono::{DateTime, Datelike, Duration as CDuration, Utc};
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::sync::Semaphore;

use crate::config::Config;
use crate::decompose::{decompose, Context};
use crate::plan::{parse_skip, roll_forward, wib};
use crate::provider::{CallError, Provider};
use crate::store::{append_call, read_calls, CallRecord, CallStatus, Job, Pair};
use crate::usage::{Ledger, Reserve};

#[derive(Debug, Default, serde::Serialize)]
pub struct Summary {
    pub pending: usize,
    pub started: usize,
    pub ok: usize,
    pub no_route: usize,
    pub failed: usize,
    pub requests: u64,
    /// Requests this month for the provider, before this run.
    pub month_used_before: u64,
    pub stopped: Option<String>,
}

pub struct RunOptions {
    pub max_calls: Option<u64>,
    pub dry_run: bool,
}

/// Requests made in the current UTC month by `provider`, from a call log
/// (only that log's; the usage ledger is the authoritative count).
pub fn month_usage(calls: &[CallRecord], provider: &str, now: DateTime<Utc>) -> u64 {
    calls
        .iter()
        .filter(|c| c.provider == provider)
        .filter(|c| {
            DateTime::parse_from_rfc3339(&c.queried_at)
                .map(|t| {
                    let t = t.with_timezone(&Utc);
                    t.year() == now.year() && t.month() == now.month()
                })
                .unwrap_or(true)
        })
        .map(|c| c.requests as u64)
        .sum()
}

/// Jobs not yet answered, in plan order.
pub fn pending<'a>(jobs: &'a [Job], calls: &[CallRecord]) -> Vec<&'a Job> {
    let done: HashSet<&str> = calls
        .iter()
        .filter(|c| matches!(c.status, CallStatus::Ok | CallStatus::NoRoute))
        .map(|c| c.job_id.as_str())
        .collect();
    jobs.iter()
        .filter(|j| !done.contains(j.job_id.as_str()))
        .collect()
}

struct Shared {
    provider: Provider,
    ctx: Arc<Context>,
    calls_path: PathBuf,
    log: Mutex<()>,
    budget: u64,
    used: AtomicU64,
    /// Paid providers only.
    ledger: Option<Ledger>,
    monthly: u64,
    stop: AtomicBool,
    stop_reason: Mutex<Option<String>>,
    next_start: tokio::sync::Mutex<tokio::time::Instant>,
    interval: Duration,
    cfg: Config,
}

impl Shared {
    fn halt(&self, why: String) {
        if !self.stop.swap(true, Ordering::SeqCst) {
            tracing::warn!(reason = %why, "stopping the run");
            *self.stop_reason.lock().expect("lock") = Some(why);
        }
    }

    /// Takes one request from the budget; false if exhausted.
    fn take(&self) -> bool {
        self.used
            .try_update(Ordering::SeqCst, Ordering::SeqCst, |u| {
                (u < self.budget).then_some(u + 1)
            })
            .is_ok()
    }

    async fn pace(&self) {
        let mut next = self.next_start.lock().await;
        let now = tokio::time::Instant::now();
        if *next > now {
            tokio::time::sleep_until(*next).await;
        }
        *next = tokio::time::Instant::now() + self.interval;
    }
}

pub async fn run(
    jobs: &[Job],
    pairs: &[Pair],
    provider: Provider,
    ctx: Arc<Context>,
    cfg: &Config,
    calls_path: &Path,
    opts: RunOptions,
) -> Result<Summary> {
    let calls = read_calls(calls_path)?;
    let todo = pending(jobs, &calls);
    let now = Utc::now();
    let (ledger, monthly) = match &provider {
        Provider::Here(_) => (Some(open_ledger(cfg)?), cfg.providers.here.monthly_limit),
        Provider::TomTom(_) => (Some(open_ledger(cfg)?), cfg.providers.tomtom.monthly_limit),
        Provider::Simulated(_) => (None, 0),
    };
    let mut summary = Summary {
        pending: todo.len(),
        month_used_before: match &ledger {
            Some(l) => l.used(provider.name(), now)?,
            None => 0,
        },
        ..Default::default()
    };
    let budget = opts.max_calls.unwrap_or(u64::MAX);
    let month_left = if monthly > 0 {
        monthly.saturating_sub(summary.month_used_before)
    } else {
        u64::MAX
    };
    if let Some(l) = &ledger {
        tracing::info!(
            provider = provider.name(),
            used = summary.month_used_before,
            limit = monthly,
            ledger = %l.path().display(),
            "requests this month (UTC)"
        );
    }
    if opts.dry_run || todo.is_empty() || budget == 0 || month_left == 0 {
        if month_left == 0 && !todo.is_empty() {
            summary.stopped = Some(format!(
                "monthly limit of {monthly} requests reached ({} used)",
                summary.month_used_before
            ));
        } else if budget == 0 && !todo.is_empty() {
            summary.stopped = Some("budget of 0 requests".into());
        }
        return Ok(summary);
    }

    let by_pair: HashMap<u32, Pair> = pairs.iter().map(|p| (p.pair_id, p.clone())).collect();
    let skip = Arc::new(parse_skip(&cfg.plan.skip_dates)?);
    let shared = Arc::new(Shared {
        provider,
        ctx,
        calls_path: calls_path.to_path_buf(),
        log: Mutex::new(()),
        budget,
        used: AtomicU64::new(0),
        ledger,
        monthly,
        stop: AtomicBool::new(false),
        stop_reason: Mutex::new(None),
        next_start: tokio::sync::Mutex::new(tokio::time::Instant::now()),
        interval: Duration::from_secs_f64(1.0 / cfg.run.max_per_second.max(0.001)),
        cfg: cfg.clone(),
    });
    {
        let s = shared.clone();
        tokio::spawn(async move {
            if tokio::signal::ctrl_c().await.is_ok() {
                s.halt("interrupted".into());
            }
        });
    }
    let sem = Arc::new(Semaphore::new(cfg.run.concurrency.max(1)));
    let mut handles = Vec::new();
    for job in todo {
        if shared.stop.load(Ordering::SeqCst) {
            break;
        }
        if shared.used.load(Ordering::SeqCst) >= shared.budget {
            shared.halt(format!("budget of {} requests used", shared.budget));
            break;
        }
        let Some(pair) = by_pair.get(&job.pair_id).cloned() else {
            tracing::warn!(job = %job.job_id, "job refers to an unknown pair; skipped");
            continue;
        };
        let permit = sem.clone().acquire_owned().await?;
        let (s, job, skip) = (shared.clone(), job.clone(), skip.clone());
        summary.started += 1;
        handles.push(tokio::spawn(async move {
            let r = one_job(&s, &job, &pair, &skip).await;
            drop(permit);
            r
        }));
    }
    for h in handles {
        match h.await? {
            Ok(Some(st)) => match st {
                CallStatus::Ok => summary.ok += 1,
                CallStatus::NoRoute => summary.no_route += 1,
                CallStatus::Failed => summary.failed += 1,
            },
            Ok(None) => {}
            Err(e) => {
                summary.failed += 1;
                tracing::error!(error = %e, "could not log a call");
            }
        }
    }
    summary.requests = shared.used.load(Ordering::SeqCst);
    summary.stopped = shared.stop_reason.lock().expect("lock").clone();
    Ok(summary)
}

/// Runs one job; returns its logged status, or None if it was not started
/// (budget or stop reached before its first request).
async fn one_job(
    s: &Shared,
    job: &Job,
    pair: &Pair,
    skip: &HashSet<chrono::NaiveDate>,
) -> Result<Option<CallStatus>> {
    let planned = DateTime::parse_from_rfc3339(&job.departure)?;
    let dep = roll_forward(
        planned,
        Utc::now().with_timezone(&wib()),
        CDuration::minutes(s.cfg.run.min_lead_minutes),
        skip,
    );
    let mut rec = CallRecord {
        campaign: job.campaign.clone(),
        job_id: job.job_id.clone(),
        provider: s.provider.name().to_string(),
        pair_id: job.pair_id,
        day_type: job.slot.day_type,
        slot: job.slot.index,
        departure: dep.to_rfc3339(),
        queried_at: String::new(),
        requests: 0,
        status: CallStatus::Failed,
        error: None,
        duration_s: None,
        distance_m: None,
        graph_version: s.ctx.graph.version().to_string(),
        line_m: 0.0,
        matched_m: 0.0,
        cells: Vec::new(),
        polyline6: None,
    };
    let mut last_err = String::new();
    for attempt in 0..s.cfg.run.max_attempts.max(1) {
        if s.stop.load(Ordering::SeqCst) && rec.requests == 0 {
            return Ok(None);
        }
        if !s.take() {
            s.halt(format!("budget of {} requests used", s.budget));
            if rec.requests == 0 {
                return Ok(None);
            }
            last_err = format!("budget reached after {} attempts: {last_err}", rec.requests);
            break;
        }
        s.pace().await;
        if let Some(l) = &s.ledger {
            let why = match l.reserve(s.provider.name(), s.monthly, &job.job_id) {
                Ok(Reserve::Granted) => None,
                Ok(Reserve::LimitReached { used, limit }) => Some(format!(
                    "monthly limit of {limit} requests reached ({used} used)"
                )),
                Err(e) => Some(format!("not sending: {e:#}")),
            };
            if let Some(why) = why {
                s.used.fetch_sub(1, Ordering::SeqCst);
                s.halt(why.clone());
                if rec.requests == 0 {
                    return Ok(None);
                }
                last_err = format!("{why}; after {} attempts: {last_err}", rec.requests);
                break;
            }
        }
        rec.requests += 1;
        let backoff = Duration::from_secs(1 << attempt.min(6));
        match s.provider.route(pair.origin, pair.destination, dep).await {
            Ok(r) => {
                let ctx = s.ctx.clone();
                let chunk = s.cfg.decompose.skip_m;
                let line = r.line.clone();
                let d = tokio::task::spawn_blocking(move || decompose(&ctx, &line, chunk)).await?;
                rec.status = CallStatus::Ok;
                rec.duration_s = Some(r.duration_s);
                rec.distance_m = Some(r.distance_m);
                rec.line_m = d.line_m;
                rec.matched_m = d.matched_m;
                rec.cells = d.cells;
                if s.cfg.run.keep_geometry {
                    rec.polyline6 = Some(waypath_geometry::polyline::encode6(&r.line));
                }
                last_err.clear();
                break;
            }
            Err(CallError::NoRoute(m)) => {
                rec.status = CallStatus::NoRoute;
                last_err = m;
                break;
            }
            Err(CallError::RateLimited(after)) => {
                last_err = "rate limited".into();
                tokio::time::sleep(after.unwrap_or(backoff)).await;
            }
            Err(CallError::Transient(m)) => {
                last_err = m;
                tokio::time::sleep(backoff).await;
            }
            Err(CallError::Fatal(m)) => {
                if m.contains("API key") {
                    s.halt(m.clone());
                }
                last_err = m;
                break;
            }
        }
    }
    if !last_err.is_empty() {
        rec.error = Some(last_err);
    }
    rec.queried_at = Utc::now().to_rfc3339();
    let _g = s.log.lock().expect("lock");
    append_call(&s.calls_path, &rec)?;
    Ok(Some(rec.status))
}

pub fn open_ledger(cfg: &Config) -> Result<Ledger> {
    let path = match &cfg.run.usage_file {
        Some(p) => p.clone(),
        None => crate::usage::default_path()?,
    };
    Ledger::open(&path)
}
