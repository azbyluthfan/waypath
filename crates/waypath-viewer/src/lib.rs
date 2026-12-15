//! Map viewer and route checks for a running Waypath gRPC server.
//!
//! - [`web`]: HTTP server with the map page and a small JSON API that turns
//!   page requests into gRPC calls (so the page tests the real API).
//! - [`api`]: the JSON shapes and the gRPC calls behind them.
//! - [`cases`]: route test cases (TOML) with expectations; used by the page
//!   and by `waypath-viewer check`.
//! - [`roads`]: optional roads layer read straight from the graph file.

pub mod api;
pub mod cases;
pub mod roads;
pub mod web;
