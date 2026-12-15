# Waypath

Routing engine for Java (the island) with a gRPC API:

- **Route**: the top K distinct paths between two points, ranked by duration.
- **Isochrone**: the area reachable from a point (outbound) or the area that can reach it (inbound), for walk, cycle, motorbike and car, as H3 cells, GeoJSON or WKB.
- **Traffic-aware** for car and motorbike from per-road speeds (imported from purchased traffic data with `waypath-traffic`) and/or a congestion factor table (fitted from HERE or TomTom travel times with `tripcast`); it falls back to free-flow where neither applies, and every response says which speeds were used.

Cars, motorbikes, bicycles and pedestrians get different roads: narrow gangs are motorbike-only, toll roads are car-only, and one-way and turn rules are applied per mode.

## Quick start

```bash
cargo test --workspace
cargo run --release -p waypath-builder -- derive-zones --pbf data/java-latest.osm.pbf --out data/zones.parquet
cargo run --release -p waypath-builder -- build --pbf data/java-latest.osm.pbf --zones data/zones.parquet --version java-2026-12-11 --out data/graph_java-2026-12-11.bin --export-edges data/edges.parquet
cargo run --release -p waypath-server -- --config config/server.example.toml
cargo run --release -p waypath-viewer -- serve --graph data/graph_java-2026-12-11.bin --cases tests/cases/java.toml   # http://127.0.0.1:8080
cargo run --release -p waypath-viewer -- check --cases tests/cases/java.toml
```

## Documentation

Start at [docs/README.md](docs/README.md). The docs go from overview to detail.
