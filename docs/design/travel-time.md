# Travel time

## Summary

```
walk, cycle:      time = length / constant speed            (4.4 / 13 km/h)
car, motorbike:   time = length / (free_flow x factor)
                  factor = road's own value for the slot, else table(zone, class, slot), else 1
                  speed capped at the mode's fastest free-flow speed x 1.2
```

The cap keeps every time above what the route search's straight-line bound assumes ([algorithms.md](algorithms.md#landmarks-alt)); it only bites where data says a road is faster than the fastest free-flow road.

Free-flow speeds are part of the graph, so every request can be served without traffic data. Factors come from two optional runtime inputs: per-road speeds from imported traffic data ([traffic-import.md](traffic-import.md)), and the zone x class x slot factor table. Code: `crates/waypath-speeds`.

## Free-flow speeds (build time)

- If `maxspeed` is tagged: `maxspeed x 0.9`, capped at 120 km/h for cars and 90 for motorbikes.
- Otherwise a default per (mode, road class, zone type). See `[speeds]` in `config/builder.example.toml`. For example, a local road in `metro_core` is 15 km/h by car and 20 by motorbike.
- Narrow roads (< 4 m) get car speed x 0.6 ([road-rules.md](road-rules.md#3-road-width)).

## Time slots

There are 80 weekly slots: 4 day types (Mon-Thu, Fri, Sat, Sun) x 20 slots. Slot 0 is 00:00-05:00; slots 1-19 are the hours 05:00 to 24:00. Times are local WIB (UTC+7).

The request picks the slot from `departure`, `arrival` or an explicit `slot`. The slot is **static** for the whole search (design v1).

## Factors

### Where a factor comes from

Per edge, when a time is given and the mode is car or motorbike:

1. **Per-road speed** for the slot (`road_speeds` in the server config, built for this graph by `waypath-traffic build-speeds`). Motorbike uses its own value if the data had one, else the car value through the formula below.
2. **Factor table**, with the fallback order below.
3. **Free-flow** (counts as fallback).

### Car and motorbike

- **Car:** the factor.
- **Motorbike:** `1 - a x (1 - car_factor)`, with `a = motorbike_sensitivity` (0.6). Motorbikes filter through traffic, so congestion slows them less.
- **Walk, cycle:** no factor.

### Fallback order (resolved once per cell at load time)

| Step | Condition | Factor | Counts as fallback |
|---|---|---|---|
| 1 | Caller asked for free-flow (or sent no time) | 1.0 | n/a |
| 2 | No table and no road speeds loaded | 1.0 | n/a (`FREE_FLOW_NO_DATA`) |
| 3 | Exact (zone, class, slot) cell with `confidence=high` | that factor | no |
| 4a | All-zones parent row (`zone_type = "*"`) for (class, slot) with high confidence | parent factor | no |
| 4b | Same zone and class, adjacent slot(s) on the same day type | mean of neighbours | no |
| 5 | Nothing usable | 1.0 | yes |

### Traffic status in responses

| Status | When |
|---|---|
| `TRAFFIC_APPLIED` | Every traversed edge used a road speed or step 3 or 4 |
| `TRAFFIC_PARTIAL` | Some edges reached step 5; `free_flow_share` is their share of travel time |
| `FREE_FLOW_REQUESTED` | No time given, or `free_flow=true` |
| `FREE_FLOW_NO_DATA` | Traffic wanted but no traffic data loaded, or none of it covered the route |
| `TRAFFIC_NOT_APPLICABLE` | Walk or cycle (added; not in the original design) |

`road_speed_share` is the share of travel time on edges with a per-road speed; the rest of the traffic share used the table.

`require_traffic=true` returns `FAILED_PRECONDITION` when no traffic data is loaded at all. A partial result is still returned, with its share reported.

## Off-road legs

The straight line from the query point to the snapped road is costed at `offroad_kmh` (4.4). It is added to route durations and deducted from the isochrone time budget.
