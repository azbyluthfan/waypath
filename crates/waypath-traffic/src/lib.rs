//! Traffic import: bring purchased traffic data (TomTom, HERE, any provider)
//! into Waypath.
//!
//! Pipeline (docs/design/traffic-import.md):
//!
//! 1. [`convert`]: provider export -> [`obs`] observations (GeoParquet), the
//!    durable, provider-neutral copy.
//! 2. [`matcher`]: observations -> [`links`], keyed by OSM way, part and
//!    direction, so they survive graph rebuilds.
//! 3. [`aggregate`]: observations + links -> per-road speed factors for one
//!    graph build, and a factor table refit from them.

pub mod aggregate;
pub mod convert;
pub mod links;
pub mod matcher;
pub mod obs;
