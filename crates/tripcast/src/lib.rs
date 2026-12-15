//! Tripcast: acquires typical travel times from routing providers and turns
//! them into the congestion factor table Waypath loads
//! (zone type x road class x weekly slot).
//!
//! Pipeline (design spec A6), each step a module:
//! - [`sample`]: stratified origin-destination pairs on the Waypath graph.
//! - [`plan`]: (pair, slot, provider) jobs with future departure times.
//! - [`provider`] and [`run`]: provider calls with retries, rate limits and
//!   a monthly budget; every call appended to a log.
//! - [`decompose`]: the provider's route matched onto Waypath roads, as
//!   length and free-flow time per (zone type, road class).
//! - [`fit`]: bounded, smoothed least squares for the factors.
//! - [`validate`]: holdout error against free-flow and a per-slot multiplier.
//! - [`publish`]: the factor table plus a JSON manifest.
//!
//! Waypath's own graph is the baseline (no Valhalla): free-flow times and
//! the matching use exactly what the server routes on.

pub mod compare;
pub mod config;
pub mod decompose;
pub mod fit;
pub mod flexpoly;
pub mod plan;
pub mod provider;
pub mod publish;
pub mod run;
pub mod sample;
pub mod store;
pub mod stretches;
pub mod usage;
pub mod validate;
