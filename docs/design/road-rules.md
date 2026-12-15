# Road rules per mode

## Summary

Every road segment becomes up to two **directed edges**, and **each direction has its own set of allowed modes**. Access, width, one-way rules and barriers are all applied when the graph is built, so a car and a motorbike see different networks:

| | Car | Motorbike | Cycle | Walk |
|---|---|---|---|---|
| Toll roads | yes | no, unless `motorcycle=yes` or listed in config | no | no |
| Narrow roads (gang) | no below 2.5 m; slower below 4 m | yes down to 1 m | yes | yes |
| One-way | obeys | obeys, unless `oneway:motorcycle=no` or contraflow enabled | obeys, unless `oneway:bicycle=no` / `cycleway=opposite*` | ignores |
| Turn restrictions | obeys | obeys | ignores | ignores |
| Bollards / blocks | blocked | blocked unless `motorcycle=yes` | passes | passes |

Code: `crates/waypath-builder/src/tags.rs` (rules) and `assemble.rs` (restrictions, barriers). Thresholds are in `config/builder.example.toml`.

## 1. Road class and base access (`highway`)

| `highway` | Class | Base access |
|---|---|---|
| motorway, motorway_link; trunk/primary with `toll=yes` | toll | car (motorbike only as above) |
| trunk, primary (+ links) | arterial | all |
| secondary, tertiary (+ links) | collector | all |
| residential, unclassified, living_street, road | local | all |
| service, track | minor | all |
| path, bridleway, cycleway | minor | walk, cycle |
| footway, pedestrian, steps | minor | walk |

The following are skipped: `construction`, `proposed`, `abandoned`, `disused`, `platform`, `raceway`, `area=yes`, and similar non-roads.

## 2. Access tags

Tags override base access. The most specific tag present wins:

- Car: `motorcar` > `motor_vehicle` > `vehicle` > `access`
- Motorbike: `motorcycle` > `motor_vehicle` > `vehicle` > `access`
- Cycle: `bicycle` > `vehicle` > `access`
- Walk: `foot` > `access`

Values `yes`, `designated`, `permissive`, `destination`, `customers`, `delivery` and `discouraged` allow the mode. Values `no`, `private`, `agricultural`, `forestry`, `use_sidepath` and `military` deny it. So `highway=path` + `motorcycle=yes` is a motorbike path, and `motor_vehicle=no` + `motorcycle=yes` is a motorbike-only street.

## 3. Road width

Width matters most for gangs: alleys often tagged `residential` or `service`, too narrow for a car but normal for motorbikes.

**How width is estimated** (first match wins):
1. `width`, then `est_width` (`3`, `3.5 m`, `3,5`, `250 cm`)
2. `lanes` x `lane_width_m` (3.0)
3. `service=alley`: `alley_m` (2.0)
4. `narrow=yes`: `narrow_tag_m` (3.0)
5. footway, path, steps, cycleway: `path_default_m` (1.5)
6. Class default: toll 7.0, arterial 7.0, collector 6.0, local 4.5, minor 3.0

**How it is used:**
- Width < `car_min_m` (2.5), or `maxwidth`/`maxwidth:physical` < `car_vehicle_width_m` (2.0): no cars.
- Width < `car_narrow_m` (4.0): car free-flow speed x `narrow_car_speed_factor` (0.6), and the edge is flagged `narrow`. This only applies when the width comes from the data (tags, lanes, alley, `narrow=yes`), not from a class default, because default speeds already reflect typical widths. One-way roads need only half the width (a one-lane 3 m ramp is not narrow).
- Width < `motorbike_min_m` (1.0): no motorbikes.
- An explicit `motorcar=yes` (or `motorcycle=yes`) overrides the width rule.

**Limitation:** width tagging is uneven. Central Jakarta is well covered (about 86% of local-road length has a width tag, and about 42% of it is motorbike-only), but most of Java is not (6% of local roads). Class defaults never fall below `car_min_m`, so an untagged road is assumed passable by car. Only tagged widths, `service=alley`, `maxwidth` and explicit access tags exclude cars. Better coverage needs either more tagging or a width model; see the [roadmap](../reference/roadmap.md).

## 4. One-way, per mode

**Direction from tags:**
- `oneway=yes|true|1`: forward only. `-1|reverse`: backward only. `no`: two-way.
- Implied one-way (when `oneway` is absent): `highway=motorway|motorway_link` and `junction=roundabout|circular`.
- `oneway=reversible|alternating`: closed to vehicles in both directions (walking allowed), because the direction changes with the time of day.

**Who must obey it:**
- Car: always.
- Motorbike: unless `oneway:motorcycle=no`, or `motorbike.allow_contraflow = true` (default false, so routes stay legal).
- Cycle: unless `oneway:bicycle=no` or `cycleway[:left|:right]=opposite*`.
- Walk: never.

Inbound isochrones search the reverse adjacency, so one-way streets and turn rules are reversed correctly.

## 5. Turn restrictions (car, motorbike)

Searches are edge-based, so turn bans are exact; see [algorithms.md](algorithms.md).

- **Relations:** `type=restriction` with `restriction` (car and motorbike), `restriction:motorcar` (car) or `restriction:motorcycle` (motorbike). `except=motorcar|motorcycle|motor_vehicle` removes those modes.
- **`no_*`:** bans from -> to. **`only_*`:** bans from -> every other exit.
- **When the to-way passes through the via node,** the named direction (`left`, `right`, `straight_on`, `u_turn`) picks the matching side by turn angle.
- **U-turns:** for motorized modes, a U-turn onto the same road is allowed only at a dead end.
- **Not supported:** via-way restrictions and `restriction:conditional`. They are counted as skipped in the build stats.

## 6. Barriers (nodes)

| Barrier | Blocks |
|---|---|
| `bollard`, `block`, `jersey_barrier`, `chain`, `kissing_gate`, `stile`, `turnstile` | car, motorbike |
| `motorcycle_barrier` | motorbike |
| `bus_trap`, `height_restrictor`, `width_restrictor` | car |

Access tags on the node (`motorcycle=yes`, `motorcar=yes`) lift the block. A barrier is implemented as a set of turn bans through its node.

## Checking the result

`waypath-builder export-edges` (or `build --export-edges`) writes every directed edge as GeoParquet. The columns include `car`, `motorbike`, `cycle`, `walk`, `width_m`, `width_tagged` and `narrow`. Open it in QGIS or DuckDB to check gangs and one-way streets in a neighbourhood you know.
