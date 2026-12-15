//! Waypath gRPC server.
//!
//! - [`config`]: TOML configuration and limits.
//! - [`engine`]: validation, traffic planning, search, response building.
//! - [`service`]: tonic service on top of a dedicated search thread pool.
//! - [`jobs`]: job queue on Redis (submit, workers, progress).
//! - [`testgrid`]: a synthetic street grid and in-process server for tests.

pub mod config;
pub mod engine;
pub mod jobs;
pub mod service;
pub mod stored;
pub mod testgrid;

use std::sync::Arc;
use std::time::Duration;
use waypath_speeds::FactorStore;

/// Polls the factor file for changes and reloads on SIGHUP.
pub fn spawn_factor_reloader(store: Arc<FactorStore>, poll_secs: u64) {
    if poll_secs > 0 {
        let s = store.clone();
        tokio::spawn(async move {
            let mut tick = tokio::time::interval(Duration::from_secs(poll_secs));
            tick.tick().await;
            loop {
                tick.tick().await;
                let s = s.clone();
                let _ = tokio::task::spawn_blocking(move || s.reload_if_changed()).await;
            }
        });
    }
    #[cfg(unix)]
    tokio::spawn(async move {
        use tokio::signal::unix::{signal, SignalKind};
        let Ok(mut hup) = signal(SignalKind::hangup()) else {
            return;
        };
        while hup.recv().await.is_some() {
            tracing::info!("SIGHUP: reloading factor table");
            let s = store.clone();
            let _ = tokio::task::spawn_blocking(move || s.reload()).await;
        }
    });
}
