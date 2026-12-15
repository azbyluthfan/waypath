//! Job queue against a real Redis. Skipped unless WAYPATH_TEST_REDIS is set,
//! e.g. `WAYPATH_TEST_REDIS=redis://127.0.0.1:6379/0 cargo test -p waypath-server --test jobs`.
//! Each test uses its own key prefix, so they can share one Redis.
//!
//! The restart test also needs WAYPATH_TEST_REDIS_RESTART, a shell command
//! that restarts that Redis (e.g. `docker restart waypath-redis`), and Redis
//! running with its append-only file on.

use std::time::{Duration, Instant};
use waypath_proto::v1 as pb;
use waypath_proto::v1::waypath_client::WaypathClient;
use waypath_server::config::JobsConfig;
use waypath_server::jobs::Jobs;
use waypath_server::testgrid::{at, spawn_grid_server_with};

fn redis() -> Option<String> {
    std::env::var("WAYPATH_TEST_REDIS").ok()
}

/// The restart test takes this exclusively; the others share it, so Redis
/// is not restarted under them.
static REDIS_LOCK: tokio::sync::RwLock<()> = tokio::sync::RwLock::const_new(());

fn cfg(url: &str, prefix: &str) -> JobsConfig {
    JobsConfig {
        redis_url: url.into(),
        key_prefix: format!("wptest:{prefix}:{}", std::process::id()),
        claim_idle_s: 1,
        ..Default::default()
    }
}

/// A point on the test grid, varied per index so requests differ.
fn req(i: u32, minutes: u32) -> pb::IsochroneRequest {
    let p = at((i % 8) as usize + 1, (i / 8 % 8) as usize + 1);
    pb::IsochroneRequest {
        request_id: format!("r{i}"),
        center: Some(pb::LatLng {
            lat: p.lat,
            lng: p.lng,
        }),
        mode: pb::Mode::Car as i32,
        durations_s: vec![minutes * 60],
        format: pb::GeometryFormat::H3 as i32,
        h3_resolution: 10,
        ..Default::default()
    }
}

async fn wait_done(
    c: &mut WaypathClient<tonic::transport::Channel>,
    id: &str,
    limit: Duration,
) -> pb::JobStatus {
    let t = Instant::now();
    loop {
        let st = c
            .get_job(pb::GetJobRequest { job_id: id.into() })
            .await
            .unwrap()
            .into_inner();
        if st.state >= pb::JobState::Done as i32 {
            return st;
        }
        assert!(
            t.elapsed() < limit,
            "job {id} not final after {limit:?}: {st:?}"
        );
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
}

#[tokio::test]
async fn burst_runs_every_job_and_dedups() {
    let Some(url) = redis() else {
        eprintln!("WAYPATH_TEST_REDIS not set; skipped");
        return;
    };
    let _shared = REDIS_LOCK.read().await;
    let dir = tempfile::tempdir().unwrap();
    let addr = spawn_grid_server_with(dir.path(), Some(cfg(&url, "burst"))).await;
    let mut c = WaypathClient::connect(addr).await.unwrap();

    // 60 distinct requests, plus 20 repeats of the first ones.
    let mut reqs: Vec<_> = (0..60).map(|i| req(i, 5)).collect();
    reqs.extend((0..20).map(|i| {
        let mut r = req(i, 5);
        r.request_id = format!("dup{i}");
        r
    }));
    let tickets = c
        .submit_isochrone(pb::SubmitIsochroneRequest { requests: reqs })
        .await
        .unwrap()
        .into_inner()
        .tickets;
    assert_eq!(tickets.len(), 80);
    assert!(tickets
        .iter()
        .all(|t| t.error.is_none() && !t.job_id.is_empty()));
    assert_eq!(tickets[61].request_id, "dup1");
    // Repeats reuse the first jobs.
    for i in 0..20 {
        assert!(tickets[60 + i].deduplicated);
        assert_eq!(tickets[60 + i].job_id, tickets[i].job_id);
    }
    assert!(tickets[59].position > tickets[0].position);

    for t in &tickets[..60] {
        let st = wait_done(&mut c, &t.job_id, Duration::from_secs(30)).await;
        assert_eq!(st.state, pb::JobState::Done as i32, "{st:?}");
        let r = st.result.unwrap();
        assert_eq!(r.contours.len(), 1);
        assert!(!r.contours[0].h3_cells.is_empty());
    }

    // WatchJob on a finished job: one final status.
    let mut w = c
        .watch_job(pb::GetJobRequest {
            job_id: tickets[0].job_id.clone(),
        })
        .await
        .unwrap()
        .into_inner();
    let first = w.message().await.unwrap().unwrap();
    assert_eq!(first.state, pb::JobState::Done as i32);
    assert!(w.message().await.unwrap().is_none());

    let missing = c
        .get_job(pb::GetJobRequest {
            job_id: "nope".into(),
        })
        .await
        .unwrap_err();
    assert_eq!(missing.code(), tonic::Code::NotFound);
}

#[tokio::test]
async fn refuses_when_the_wait_is_too_long() {
    let Some(url) = redis() else {
        eprintln!("WAYPATH_TEST_REDIS not set; skipped");
        return;
    };
    let _shared = REDIS_LOCK.read().await;
    let dir = tempfile::tempdir().unwrap();
    let mut jc = cfg(&url, "refuse");
    // No worker here; 1 job/s assumed; at most 3 s of wait.
    jc.worker = false;
    jc.assumed_rate_per_s = 1.0;
    jc.max_wait_s = 3;
    let addr = spawn_grid_server_with(dir.path(), Some(jc)).await;
    let mut c = WaypathClient::connect(addr).await.unwrap();
    let tickets = c
        .submit_isochrone(pb::SubmitIsochroneRequest {
            requests: (0..6).map(|i| req(i, 5)).collect(),
        })
        .await
        .unwrap()
        .into_inner()
        .tickets;
    let accepted = tickets.iter().filter(|t| t.error.is_none()).count();
    assert_eq!(accepted, 3, "{tickets:?}");
    let refused = tickets.iter().find(|t| t.error.is_some()).unwrap();
    assert_eq!(
        refused.error.as_ref().unwrap().code,
        tonic::Code::ResourceExhausted as i32
    );
    assert!(refused.job_id.is_empty());
}

#[tokio::test]
async fn stale_jobs_expire_unrun_and_api_and_workers_can_be_separate() {
    let Some(url) = redis() else {
        eprintln!("WAYPATH_TEST_REDIS not set; skipped");
        return;
    };
    let _shared = REDIS_LOCK.read().await;
    let mut jc = cfg(&url, "expire");
    jc.queue_ttl_s = 1;
    // Submit on an API-only replica: nothing runs.
    let (d1, d2) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
    let mut api = jc.clone();
    api.worker = false;
    let addr = spawn_grid_server_with(d1.path(), Some(api)).await;
    let mut c = WaypathClient::connect(addr).await.unwrap();
    let t = c
        .submit_isochrone(pb::SubmitIsochroneRequest {
            requests: vec![req(1, 5)],
        })
        .await
        .unwrap()
        .into_inner()
        .tickets
        .remove(0);
    assert!(t.error.is_none());
    tokio::time::sleep(Duration::from_millis(2200)).await;
    let st = c
        .get_job(pb::GetJobRequest {
            job_id: t.job_id.clone(),
        })
        .await
        .unwrap()
        .into_inner();
    assert_eq!(st.state, pb::JobState::Queued as i32);

    // A worker-only replica picks it up and finds it expired.
    let mut worker = jc.clone();
    worker.api = false;
    let waddr = spawn_grid_server_with(d2.path(), Some(worker)).await;
    let mut wc = WaypathClient::connect(waddr).await.unwrap();
    let e = wc
        .get_job(pb::GetJobRequest {
            job_id: t.job_id.clone(),
        })
        .await
        .unwrap_err();
    assert_eq!(e.code(), tonic::Code::Unimplemented);
    let st = wait_done(&mut c, &t.job_id, Duration::from_secs(10)).await;
    assert_eq!(st.state, pb::JobState::Expired as i32, "{st:?}");
    assert_eq!(st.error.unwrap().code, tonic::Code::DeadlineExceeded as i32);
}

/// Submits as `client` over gRPC.
async fn submit_as(
    c: &mut WaypathClient<tonic::transport::Channel>,
    client: &str,
    reqs: Vec<pb::IsochroneRequest>,
) -> Vec<pb::JobTicket> {
    let mut r = tonic::Request::new(pb::SubmitIsochroneRequest { requests: reqs });
    r.metadata_mut()
        .insert("x-client-id", client.parse().unwrap());
    c.submit_isochrone(r).await.unwrap().into_inner().tickets
}

#[tokio::test]
async fn clients_take_turns_and_positions_follow() {
    let Some(url) = redis() else {
        eprintln!("WAYPATH_TEST_REDIS not set; skipped");
        return;
    };
    let _shared = REDIS_LOCK.read().await;
    let dir = tempfile::tempdir().unwrap();
    let mut jc = cfg(&url, "fair");
    jc.worker = false;
    let addr = spawn_grid_server_with(dir.path(), Some(jc.clone())).await;
    let mut c = WaypathClient::connect(addr).await.unwrap();
    // A big client queues 60 jobs, then a small one 5.
    let big = submit_as(&mut c, "big", (0..60).map(|i| req(i, 5)).collect()).await;
    let small = submit_as(&mut c, "small", (100..105).map(|i| req(i, 7)).collect()).await;
    assert!(big.iter().chain(&small).all(|t| t.error.is_none()));
    // The small client's last job waits for 4 of its own and 4 of big's,
    // not for big's 60.
    assert!(small[4].position <= 9, "{:?}", small[4]);

    // Positions as GetJob reports them, once the counters have refreshed.
    tokio::time::sleep(Duration::from_millis(1500)).await;
    let st = |id: &str| pb::GetJobRequest { job_id: id.into() };
    let p_small = c.get_job(st(&small[4].job_id)).await.unwrap().into_inner();
    let p_big = c.get_job(st(&big[59].job_id)).await.unwrap().into_inner();
    assert!(p_small.position <= 9, "{p_small:?}");
    assert!(p_big.position >= 59, "{p_big:?}");

    // Workers take one job per client in turn.
    let jc_prefix = jc.key_prefix.clone();
    let jobs = Jobs::connect(jc, 1).await.unwrap();
    let mut order = Vec::new();
    for _ in 0..12 {
        order.push(jobs.take().await.unwrap().unwrap().client);
    }
    let expected: Vec<&str> = ["big", "small"]
        .iter()
        .cycle()
        .take(10)
        .copied()
        .chain(["big", "big"])
        .collect();
    assert_eq!(order, expected);
    // The backlog list counts the 53 jobs still queued, for autoscalers.
    let rc = redis::Client::open(url.as_str()).unwrap();
    let mut con = rc.get_multiplexed_async_connection().await.unwrap();
    let backlog: u64 = redis::cmd("LLEN")
        .arg(format!("{}:backlog", jc_prefix))
        .query_async(&mut con)
        .await
        .unwrap();
    assert_eq!(backlog, 65 - 12);

    // A bad client id is refused before anything is queued.
    let mut r = tonic::Request::new(pb::SubmitIsochroneRequest {
        requests: vec![req(1, 5)],
    });
    r.metadata_mut()
        .insert("x-client-id", "a:b".parse().unwrap());
    let e = c.submit_isochrone(r).await.unwrap_err();
    assert_eq!(e.code(), tonic::Code::InvalidArgument);
}

#[tokio::test]
async fn queued_and_taken_jobs_survive_a_redis_restart() {
    let (Some(url), Ok(restart)) = (redis(), std::env::var("WAYPATH_TEST_REDIS_RESTART")) else {
        eprintln!("WAYPATH_TEST_REDIS or WAYPATH_TEST_REDIS_RESTART not set; skipped");
        return;
    };
    let _only = REDIS_LOCK.write().await;
    let mut jc = cfg(&url, "restart");
    jc.worker = false;
    jc.claim_idle_s = 2;
    let (d1, d2) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
    let addr = spawn_grid_server_with(d1.path(), Some(jc.clone())).await;
    let mut c = WaypathClient::connect(addr).await.unwrap();
    let mut tickets = submit_as(&mut c, "a", (0..100).map(|i| req(i, 5)).collect()).await;
    tickets.extend(submit_as(&mut c, "b", (200..300).map(|i| req(i, 6)).collect()).await);
    assert!(tickets.iter().all(|t| t.error.is_none()));
    // A worker takes one job and dies before finishing it.
    let jobs = Jobs::connect(jc.clone(), 1).await.unwrap();
    let lost = jobs.take().await.unwrap().unwrap().id;
    drop(jobs);
    // Past the append-only file's one-second fsync.
    tokio::time::sleep(Duration::from_millis(1500)).await;

    let out = std::process::Command::new("sh")
        .arg("-c")
        .arg(&restart)
        .output()
        .unwrap();
    assert!(out.status.success(), "{restart}: {out:?}");
    // Wait for Redis to answer again.
    let client = redis::Client::open(url.as_str()).unwrap();
    let t = Instant::now();
    loop {
        if let Ok(mut con) = client.get_multiplexed_async_connection().await {
            if redis::cmd("PING")
                .query_async::<String>(&mut con)
                .await
                .is_ok()
            {
                break;
            }
        }
        assert!(
            t.elapsed() < Duration::from_secs(30),
            "Redis did not come back"
        );
        tokio::time::sleep(Duration::from_millis(200)).await;
    }

    // A fresh worker replica runs everything, including the lost job.
    let mut worker = jc.clone();
    worker.api = false;
    worker.worker = true;
    let _w = spawn_grid_server_with(d2.path(), Some(worker)).await;
    let mut done = 0;
    for t in &tickets {
        let st = wait_done(&mut c, &t.job_id, Duration::from_secs(60)).await;
        assert_eq!(st.state, pb::JobState::Done as i32, "{st:?}");
        done += 1;
    }
    assert_eq!(done, 200);
    assert!(tickets.iter().any(|t| t.job_id == lost));
}
