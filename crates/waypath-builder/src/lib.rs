//! Offline graph builder: OSM PBF + GeoParquet zones -> `graph_<ver>.bin`.
//!
//! Pipeline: [`osm::read_pbf`] (tags -> [`tags::classify`]) ->
//! [`assemble::assemble`] (split at intersections, zones, speeds, turn bans)
//! -> [`waypath_core::Graph::write_to`]. [`export::export_edges`] writes the
//! result back out as GeoParquet for inspection. [`admin`] derives the zones
//! GeoParquet from OSM admin boundaries. [`osm_keys`] records which OSM way
//! each road geometry came from, so traffic links survive a rebuild.

pub mod admin;
pub mod assemble;
pub mod config;
pub mod export;
pub mod geoparquet;
pub mod osm;
pub mod osm_keys;
pub mod stats;
pub mod tags;
pub mod zones;
