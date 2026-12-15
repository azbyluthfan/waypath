//! Waypath core: graph model, snapping and search algorithms.
//!
//! Crate map (high level first):
//! - [`types`]: modes, road classes, zone types, time slots.
//! - [`graph`]: the memory-mapped directed edge graph and its builder.
//! - [`snap`]: nearest-road lookup per mode.
//! - [`search`]: A* routing, alternatives, isochrone search.

pub mod components;
pub mod geo;
pub mod graph;
pub mod search;
pub mod snap;
pub mod types;

pub use geo::LatLng;
pub use graph::{EdgeId, EdgeRecord, Graph, GraphBuilder, NodeId, RoadSpec};
pub use types::{DayType, Mode, RoadClass, Slot, ZoneType};

#[derive(Debug, thiserror::Error)]
pub enum CoreError {
    #[error("io: {0}")]
    Io(#[from] std::io::Error),
    #[error("invalid graph: {0}")]
    InvalidGraph(String),
}
