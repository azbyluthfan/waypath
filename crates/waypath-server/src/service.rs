//! tonic service: moves each request onto the search pool and back.

use crate::engine::Engine;
use crate::jobs::Jobs;
use std::pin::Pin;
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::sync::{mpsc, oneshot, Semaphore};
use tokio_stream::wrappers::ReceiverStream;
use tonic::{Request, Response, Status, Streaming};
use waypath_proto::v1 as pb;
use waypath_proto::v1::waypath_server::Waypath;

pub struct WaypathService {
    engine: Arc<Engine>,
    jobs: Option<Arc<Jobs>>,
    pool: Arc<rayon::ThreadPool>,
    /// Bounds queued + running searches so overload turns into backpressure.
    permits: Arc<Semaphore>,
}

impl WaypathService {
    pub fn new(engine: Arc<Engine>, threads: usize) -> Self {
        let threads = if threads == 0 {
            std::thread::available_parallelism().map_or(4, |n| n.get())
        } else {
            threads
        };
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .thread_name(|i| format!("search-{i}"))
            .build()
            .expect("search pool");
        WaypathService {
            engine,
            jobs: None,
            pool: Arc::new(pool),
            permits: Arc::new(Semaphore::new(threads * 4)),
        }
    }

    /// Serves the job-queue calls from `jobs`; starts its workers on this
    /// service's search pool when `worker` is set.
    pub fn with_jobs(mut self, jobs: Arc<Jobs>, worker: bool) -> Self {
        if worker {
            jobs.clone().spawn_workers(
                self.engine.clone(),
                self.pool.clone(),
                self.permits.clone(),
            );
        }
        self.jobs = Some(jobs);
        self
    }

    /// Search threads in this service's pool.
    pub fn threads(&self) -> usize {
        self.pool.current_num_threads()
    }

    fn jobs_api(&self) -> Result<&Arc<Jobs>, Status> {
        match &self.jobs {
            Some(j) if j.api() => Ok(j),
            Some(_) => Err(Status::unimplemented(
                "this replica does not take job submissions",
            )),
            None => Err(Status::unimplemented(
                "job queue not configured ([jobs] in the server config)",
            )),
        }
    }

    async fn run<T, F>(&self, f: F) -> Result<T, Status>
    where
        T: Send + 'static,
        F: FnOnce(&Engine) -> Result<T, Status> + Send + 'static,
    {
        run_on_pool(&self.engine, &self.pool, &self.permits, f).await
    }
}

pub(crate) async fn run_on_pool<T, F>(
    engine: &Arc<Engine>,
    pool: &rayon::ThreadPool,
    permits: &Arc<Semaphore>,
    f: F,
) -> Result<T, Status>
where
    T: Send + 'static,
    F: FnOnce(&Engine) -> Result<T, Status> + Send + 'static,
{
    let permit = permits
        .clone()
        .acquire_owned()
        .await
        .map_err(|_| Status::unavailable("shutting down"))?;
    let (tx, rx) = oneshot::channel();
    let engine = engine.clone();
    pool.spawn(move || {
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| f(&engine)))
            .unwrap_or_else(|_| Err(Status::internal("search panicked")));
        let _ = tx.send(r);
        drop(permit);
    });
    rx.await
        .map_err(|_| Status::internal("search worker dropped"))?
}

/// Parses the `grpc-timeout` header (e.g. `500m`, `2S`).
pub fn client_deadline<T>(req: &Request<T>) -> Option<Instant> {
    let v = req.metadata().get("grpc-timeout")?.to_str().ok()?;
    let (num, unit) = v.split_at(v.len().checked_sub(1)?);
    let n: u64 = num.parse().ok()?;
    let d = match unit {
        "H" => Duration::from_secs(n * 3600),
        "M" => Duration::from_secs(n * 60),
        "S" => Duration::from_secs(n),
        "m" => Duration::from_millis(n),
        "u" => Duration::from_micros(n),
        "n" => Duration::from_nanos(n),
        _ => return None,
    };
    Some(Instant::now() + d)
}

type IsoStream =
    Pin<Box<dyn tokio_stream::Stream<Item = Result<pb::IsochroneResponse, Status>> + Send>>;

#[tonic::async_trait]
impl Waypath for WaypathService {
    async fn route(
        &self,
        req: Request<pb::RouteRequest>,
    ) -> Result<Response<pb::RouteResponse>, Status> {
        let deadline = client_deadline(&req);
        let r = req.into_inner();
        self.run(move |e| e.route(&r, deadline))
            .await
            .map(Response::new)
    }

    async fn isochrone(
        &self,
        req: Request<pb::IsochroneRequest>,
    ) -> Result<Response<pb::IsochroneResponse>, Status> {
        let deadline = client_deadline(&req);
        let r = req.into_inner();
        self.run(move |e| e.isochrone(&r, deadline))
            .await
            .map(Response::new)
    }

    type BatchIsochroneStream = IsoStream;

    async fn batch_isochrone(
        &self,
        req: Request<Streaming<pb::IsochroneRequest>>,
    ) -> Result<Response<Self::BatchIsochroneStream>, Status> {
        let mut input = req.into_inner();
        let (tx, rx) = mpsc::channel::<Result<pb::IsochroneResponse, Status>>(64);
        let (engine, pool, permits) =
            (self.engine.clone(), self.pool.clone(), self.permits.clone());
        tokio::spawn(async move {
            loop {
                let item = match input.message().await {
                    Ok(Some(item)) => item,
                    Ok(None) => break,
                    Err(s) => {
                        let _ = tx.send(Err(s)).await;
                        break;
                    }
                };
                // Wait for capacity before reading more input: backpressure on the client stream.
                let reserve = match tx.clone().reserve_owned().await {
                    Ok(r) => r,
                    Err(_) => break, // client went away
                };
                let (engine, pool, permits) = (engine.clone(), pool.clone(), permits.clone());
                tokio::spawn(async move {
                    let id = item.request_id.clone();
                    let out = match run_on_pool(&engine, &pool, &permits, move |e| {
                        e.isochrone(&item, None)
                    })
                    .await
                    {
                        Ok(r) => r,
                        Err(s) => pb::IsochroneResponse {
                            request_id: id,
                            error: Some(pb::ItemError {
                                code: s.code() as i32,
                                message: s.message().to_string(),
                            }),
                            ..Default::default()
                        },
                    };
                    reserve.send(Ok(out));
                });
            }
        });
        Ok(Response::new(Box::pin(ReceiverStream::new(rx))))
    }

    async fn info(
        &self,
        _req: Request<pb::InfoRequest>,
    ) -> Result<Response<pb::InfoResponse>, Status> {
        Ok(Response::new(self.engine.info()))
    }

    async fn submit_isochrone(
        &self,
        req: Request<pb::SubmitIsochroneRequest>,
    ) -> Result<Response<pb::SubmitIsochroneResponse>, Status> {
        let client = match req.metadata().get("x-client-id") {
            None => crate::jobs::ANONYMOUS.to_string(),
            Some(v) => v
                .to_str()
                .ok()
                .filter(|s| crate::jobs::valid_client_id(s))
                .ok_or_else(|| {
                    Status::invalid_argument(
                        "x-client-id must be 1-64 characters of A-Z a-z 0-9 . _ -",
                    )
                })?
                .to_string(),
        };
        let tickets = self
            .jobs_api()?
            .submit(&client, req.into_inner().requests)
            .await?;
        Ok(Response::new(pb::SubmitIsochroneResponse { tickets }))
    }

    async fn get_job(
        &self,
        req: Request<pb::GetJobRequest>,
    ) -> Result<Response<pb::JobStatus>, Status> {
        self.jobs_api()?
            .get(&req.into_inner().job_id)
            .await
            .map(Response::new)
    }

    type WatchJobStream =
        Pin<Box<dyn tokio_stream::Stream<Item = Result<pb::JobStatus, Status>> + Send>>;

    async fn watch_job(
        &self,
        req: Request<pb::GetJobRequest>,
    ) -> Result<Response<Self::WatchJobStream>, Status> {
        let jobs = self.jobs_api()?.clone();
        Ok(Response::new(Box::pin(jobs.watch(req.into_inner().job_id))))
    }
}
