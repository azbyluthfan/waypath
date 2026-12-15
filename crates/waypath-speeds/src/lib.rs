//! Waypath speeds: factor tables and per-mode travel time.
//!
//! - [`factors`]: Parquet factor table with the design's fallback order.
//! - [`store`]: hot-swappable holder of the current table.
//! - [`road_speeds`]: per-road speed factors for one graph build.
//! - [`travel_time`]: the [`waypath_core::search::Weighting`] used by searches.

pub mod factors;
pub mod road_speeds;
pub mod store;
pub mod travel_time;

pub use factors::{FactorRow, FactorSource, FactorTable};
pub use road_speeds::RoadSpeeds;
pub use store::FactorStore;
pub use travel_time::{slot_at, SpeedBounds, SpeedCeiling, SpeedConfig, TrafficMode, TravelTime};

#[derive(Debug, thiserror::Error)]
pub enum SpeedsError {
    #[error("io: {0}")]
    Io(#[from] std::io::Error),
    #[error("parquet: {0}")]
    Parquet(#[from] parquet::errors::ParquetError),
    #[error("arrow: {0}")]
    Arrow(#[from] arrow::error::ArrowError),
    #[error("invalid factor table: {0}")]
    Invalid(String),
}
