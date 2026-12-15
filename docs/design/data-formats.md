# Data formats

| File | Format | Producer | Consumer |
|---|---|---|---|
| `zones.parquet` | GeoParquet (WKB polygons) | builder `derive-zones`, or you / GIS | builder |
| `graph_<ver>.bin` | custom binary, mmap ([graph-format.md](graph-format.md)) | builder | server |
| `edges.parquet` | GeoParquet (WKB linestrings) | builder `export-edges` | QGIS, DuckDB |
| `factors_<ver>.parquet` | Parquet (no geometry) | Tripcast (Part A), or `waypath_speeds::factors::write_parquet` | server |
| `<graph>.osmkeys.parquet` | Parquet (no geometry) | builder `build` | `waypath-traffic` |
| `observations.parquet` | GeoParquet (WKB linestrings) | `waypath-traffic import` | `waypath-traffic` |
| `links.parquet` | Parquet (no geometry) | `waypath-traffic match` | `waypath-traffic` |
| `road_speeds_<ver>.bin` | custom binary | `waypath-traffic build-speeds` | server |
| `pairs.parquet` | GeoParquet (WKB origin-destination line) | `tripcast sample` | `tripcast` |
| `jobs.parquet` | Parquet (no geometry) | `tripcast plan` | `tripcast run` |
| `calls.jsonl` | JSON lines, append-only | `tripcast run` | `tripcast fit` |
| `factors_<ver>.manifest.json` | JSON | `tripcast fit` | people, audits |
| `compare.csv` | CSV: pair, slot, departure, Waypath free-flow, each provider's minutes and km, ratio, Google Maps link, empty column for a manual check | `tripcast compare` | people |
| `~/.config/waypath/usage.jsonl` | JSON lines, append-only: `at`, `provider`, `job` per paid request | `tripcast run` | `tripcast run`, `tripcast usage` |

The factor table is plain Parquet, not GeoParquet: its keys are (zone type, road class, slot), not geometries. GeoParquet is used wherever there is geometry.

## Zones (GeoParquet input)

| Column | Type | Notes |
|---|---|---|
| `zone_type` | string | `metro_core`, `metro_periphery`, `secondary_city`, `rural` |
| geometry (primary column) | WKB Polygon / MultiPolygon | named by the `geo` metadata |
| any other | ignored | e.g. `name`, `kode_kab` |

Rules:
- **Version:** GeoParquet 1.0 or 1.1 with WKB encoding.
- **CRS:** OGC:CRS84 or EPSG:4326 (lon/lat). Any other CRS is rejected; reproject first.
- **Overlaps:** where polygons overlap, the denser type wins (metro_core > metro_periphery > secondary_city > rural).
- **No polygon:** edges outside every polygon are `rural`.
- **Assignment:** each edge takes the zone of its midpoint.

`derive-zones` makes one from the OSM admin boundaries (see [operations](../operations/README.md#1-derive-zones)); its file also has `osm_id`, `name`, `area_key` and `admin_level` columns, for checking in QGIS. To make one from your own boundaries with DuckDB:

```sql
INSTALL spatial; LOAD spatial;
COPY (SELECT zone_type, geom AS geometry FROM my_zones) TO 'zones.parquet' (FORMAT parquet);
```

DuckDB 1.1+ writes GeoParquet metadata for geometry columns.

## Factor table (Parquet input)

| Column | Type | Values |
|---|---|---|
| `zone_type` | string | a zone type, or `*` for the all-zones parent |
| `road_class` | string | `toll`, `arterial`, `collector`, `local`, `minor` |
| `day_type` | string | `mon_thu`, `fri`, `sat`, `sun` |
| `slot` | int | 0..=19 |
| `factor` | float | 0.05..=2.0 accepted (the fitter bounds it to 0.1..=1.2) |
| `n_obs` | int, optional | observation count |
| `confidence` | string | `high` or `low` |

**Version:** taken from the key-value metadata `waypath.factor_version`, otherwise from the file name `factors_<version>.parquet`.

**Rejected tables:** unknown names, nulls, duplicate cells or out-of-range factors reject the whole table. The server keeps its current state and reports the error in `Info.factor_status`.

## Edge export (GeoParquet output)

One row per directed edge:
- **Identity and topology:** `edge_id`, `tail`, `head`.
- **Attributes:** `road_class`, `zone_type`, `length_m`.
- **Access:** `car`, `motorbike`, `cycle`, `walk` (allowed in this direction).
- **Speed and width:** `car_kmh`, `motorbike_kmh`, `width_m`, `width_tagged`, `narrow`.
- **Geometry:** `geometry` (LineString, CRS84).

The file metadata includes `waypath.graph_version`.

## OSM keys (Parquet output, next to the graph)

One row per road geometry, in geometry-id order; the file's `waypath.graph_version` metadata must match the graph.

| Column | Type | Notes |
|---|---|---|
| `geom_id` | uint32 | the graph's geometry id |
| `way_id` | int64 | OSM way |
| `from_node`, `to_node` | int64 | OSM nodes at the geometry's ends, in way order |
| `way_from`, `way_to` | float32 | the geometry's part of the way, as fractions of its length |
| `way_length_m` | float32 | the way's full length |

## Traffic observations (GeoParquet)

One row per provider segment, direction, weekly time window and vehicle class. See [traffic-import.md](traffic-import.md#3-observations).

| Column | Type | Notes |
|---|---|---|
| `source`, `source_release`, `licence_id` | string | who, which delivery, under which contract |
| `segment_id` | string | provider's id |
| `direction` | string | `forward`, `backward` or `both`, relative to the geometry's point order |
| `geometry` | WKB LineString | lon/lat |
| `osm_way_ids` | string, optional | comma-separated OSM way ids the segment lies on |
| `road_class` | string, optional | Waypath class the provider's class maps to |
| `days` | uint8 | bit mask, Monday = bit 0 .. Sunday = bit 6 |
| `start_min`, `end_min` | uint16 | local WIB window `[start, end)`, minutes since midnight |
| `date_from`, `date_to` | string, optional | period covered, `YYYY-MM-DD` |
| `vehicle_class` | string | `all`, `car`, `motorbike` |
| `travel_time_s`, `speed_kmh` | float64, optional | one is required; a time wins |
| `free_flow_kmh` | float64, optional | provider's, kept for QA |
| `samples` | uint32, optional | measurements behind the value |
| `length_m` | float64, optional | provider's segment length; default: geometry length |

The CSV / GeoJSON accepted by `import` uses the same names, except `days` (text such as `mon-thu`, `weekend`, `daily`), `start` and `end` (`HH:MM`), and `geometry` as WKT in CSV.

## Links (Parquet)

One row per piece of a provider segment on one OSM way. See [traffic-import.md](traffic-import.md#2-identity-why-links-are-keyed-by-osm-way).

| Column | Type | Notes |
|---|---|---|
| `source`, `source_release`, `segment_id`, `direction` | string | the observation segment (`forward` or `backward`) |
| `seq` | uint32 | order along the segment |
| `osm_way_id` | int64 | |
| `way_from`, `way_to` | float32 | covered part of the way, fractions of its length |
| `way_forward` | bool | travel follows the way's node order |
| `length_m` | float32 | |
| `segment_from`, `segment_to` | float32 | part of the provider segment covered, in travel order |
| `confidence` | string | `high` or `low` |
| `method` | string | `osm_hint`, `geometry` or `manual` (never re-matched) |
| `mode` | string | mode whose rules the match followed |
| `graph_version` | string | graph it was matched on (for QA) |

## Road speeds (binary, server input)

Little endian: magic `WPRDSPD1`, a u32 header length, a JSON header (`version`, `graph_version`, `num_edges`, `rows`, `slots`, `min_factor`, `max_factor`, `sources`), then `rows` edge ids (u32, ascending), then `rows x 80` car bytes and `rows x 80` motorbike bytes. A byte of 0 means no value; 1..=255 is a factor on a log scale from 0.05 to 2.55. The server refuses a file whose `graph_version` or edge count differs from the loaded graph.

## Tripcast files

See [tripcast.md](tripcast.md). All written by `tripcast`; the factor table it publishes is the [factor table](#factor-table-parquet-input) above, with `n_obs` filled in.

**`pairs.parquet`** (GeoParquet, geometry = straight line from origin to destination): `pair_id`, `stratum`, `origin_lat`, `origin_lng`, `dest_lat`, `dest_lng`, `origin_zone`, `dest_zone`, `route_km` and `free_flow_min` (Waypath's free-flow car route), `sample_seed`, `graph_version`.

**`jobs.parquet`**: `job_id` (`campaign:provider:pair:slot ordinal`), `campaign`, `provider`, `pair_id`, `day_type`, `slot`, `departure` (planned, RFC 3339 +07:00), `priority` (0 = weekday peak .. 3 = night).

**`calls.jsonl`**, one JSON object per job attempt series:

| Field | Meaning |
|---|---|
| `campaign`, `job_id`, `provider`, `pair_id`, `day_type`, `slot` | the job |
| `departure` | departure actually sent |
| `queried_at` | UTC time of the answer; the monthly budget counts `requests` by this |
| `requests` | HTTP requests made (each may be billed) |
| `status` | `ok`, `no_route` (final), `failed` (retried by a later run) |
| `error` | last error, API key scrubbed |
| `duration_s`, `distance_m` | the provider's answer |
| `graph_version`, `line_m`, `matched_m` | decomposition: graph used, route length, part matched |
| `cells` | `[{zone, class, length_m, free_flow_s}]` over the matched part |
| `polyline6` | route line, only with `run.keep_geometry` |

**Manifest:** version, model (`table` or `per_slot`), `time_scale` (manual adjustment, traffic times × this; 1.0 = none), creation time, factors file name, licence reference, observation counts (used, below coverage, no route, failed, graph versions, campaigns, providers), row counts, fit parameters and the validation report.
