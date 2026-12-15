# Map viewer guide

The viewer is a web page for checking Waypath by eye. It calls the gRPC server through a small proxy, so what you see is exactly what the API returns to clients. It is a testing aid, not the product: applications call the [gRPC API](grpc-client.md).

## 1. Start it

The server must be running ([operations: run the server](../operations/README.md#3-run-the-server)). Then:

```bash
cargo run --release -p waypath-viewer -- serve --graph data/graph_java-2026-12-13.bin --cases tests/cases/java.toml
```

Open http://127.0.0.1:8080 (`--listen 127.0.0.1:8091` if 8080 is taken). `--graph` turns on the roads layer, and `--cases` the test-cases tab. The map tiles come from tile.openstreetmap.org, so the page needs internet; routing does not.

Every screenshot below is a link to the same view on a local viewer at port 8091: see [section 6](#6-links-to-a-view).

## 2. The page

- **Header:** the graph version and the traffic data the server uses: the factor table and the per-road speeds. "free-flow only" means neither is loaded.
- **Tabs:** Route, Isochrone, Test cases.
- **Mode and time** (route and isochrone): car, motorbike, cycle or walk. Leave **free-flow** ticked for times without traffic. Untick it and pick a departure in WIB for traffic-aware times (car and motorbike only).
- **Roads layer:** how the router sees each road, from zoom 16.

## 3. Routes

Click an origin, then a destination; drag the markers to change them. Each path card shows distance, time, overlap with the best path, and a bar of road classes (toll purple, arterial red, collector orange, local blue, minor grey). Hover a card to highlight its line, click it to zoom there. The line under the controls gives the time the server took and the traffic status, with the share of travel time on roads with their own measured speeds.

**Alternatives.** Tanah Abang to Kemayoran by car, Tuesday 17:30, up to 3 paths. The server returns only paths at most 1.3 times the best time that share at most 60% of their length with each other, so you sometimes get fewer than you ask for.

![Three alternative car routes across central Jakarta at evening peak](img/route-alternatives.jpg)

**Car against motorbike.** Set *compare with* to draw another mode's best path dashed over the first. Jakarta to Bandung on a Tuesday at 08:00: the car (dashed) takes the Cikampek and Cipularang toll roads, 150 km in about 3 h 4 min. Motorbikes may not use Indonesian toll roads, so the motorbike follows the old national road through Karawang and Purwakarta: 158 km in about 4 h 36 min.

![Motorbike route beside the car's toll route from Jakarta to Bandung](img/route-compare.jpg)

## 4. Isochrones

Click a center. Set the minutes (up to 6 values), the direction and the output:

- **Direction:** *outbound* is where you can get to from the center; *inbound* is where you can come from to reach it.
- **Output:** *H3 cells* (hexagons, what most clients use) or *polygons* (smoothed outlines). The list gives each band's size: cells, or bytes of GeoJSON.

**Motorbike, H3 cells.** 10, 20 and 30 minutes from Bundaran HI, Tuesday 08:00, at H3 resolution 9 (cells about 170 m across).

![Motorbike isochrone around Bundaran HI as H3 cells](img/iso-moto-h3.jpg)

**Traffic changes the area.** The same car isochrone from central Surabaya, 15, 30 and 45 minutes, as polygons. First free-flow, then Tuesday 17:30. At peak the 45-minute area shrinks to well inside the free-flow one.

![Free-flow car isochrone from Surabaya](img/iso-car-freeflow.jpg)

![The same isochrone at Tuesday 17:30 evening peak](img/iso-car-peak.jpg)

**Inbound.** From where can you reach Kuningan by car within 15 and 30 minutes, arriving around 08:00? H3 resolution 8.

![Inbound car isochrone to Kuningan](img/iso-inbound.jpg)

## 5. Roads layer and test cases

**Roads layer.** Tick *show roads* and zoom to 16 or closer. Colours show who may drive where: gangs open to motorbikes but not cars (orange), one-way streets for cars with an arrow for the allowed direction (blue), narrow roads where cars are slowed (yellow), walk and cycle only (green dashed). Click a road for its access per mode, width, free-flow speeds and zone. Use it when a route looks wrong: it shows what the router thought of each road. Below, Karet Tengsin near Sudirman.

![Roads layer at zoom 17 around Karet Tengsin](img/roads-layer.jpg)

**Test cases.** The cases in [`tests/cases/java.toml`](../../tests/cases/java.toml): trips with expectations, such as "a motorbike from Jakarta to Bandung stays off toll roads". *Run all* runs every case and shows each check as passed or failed; click a case's name to draw its routes. The same cases run from the command line as a check ([operations: view and check routes](../operations/README.md#4-view-and-check-routes)).

![Test cases tab after Run all, with every case passing](img/test-cases.jpg)

## 6. Links to a view

*Link to this view* puts the current view in the address bar, and copies it. The link opens the same tab, mode, time, points and options. You can also write one by hand:

| Key | Value | Example |
|---|---|---|
| `tab` | `route`, `iso` or `cases` | `tab=iso` |
| `mode` | `car`, `motorbike`, `cycle`, `walk` | `mode=motorbike` |
| `depart` | WIB local time; absent = free-flow | `depart=2027-01-12T17:30` |
| `from`, `to`, `center` | `lat,lng` | `center=-6.19500,106.82300` |
| `paths`, `compare` | route options | `paths=3&compare=car` |
| `minutes`, `dir`, `format`, `res` | isochrone options | `minutes=10,20,30&format=h3&res=9` |
| `view` | map `lat,lng,zoom` (default: fit the result) | `view=-6.2045,106.8165,17` |
| `roads` | `1` = roads layer on | `roads=1` |
| `run`, `show` | test cases: `run=all`, draw case number `show` (from 0) | `tab=cases&run=all&show=1` |

For example, the motorbike isochrone above:

```text
http://127.0.0.1:8091/#tab=iso&mode=motorbike&depart=2027-01-12T08:00&center=-6.19500,106.82300&minutes=10,20,30&format=h3&res=9
```

The screenshots were taken from such links with headless Chrome:

```bash
"/Applications/Google Chrome.app/Contents/MacOS/Google Chrome" --headless=new --hide-scrollbars \
  --user-data-dir="$(mktemp -d)" --window-size=1440,900 --virtual-time-budget=20000 \
  --screenshot=docs/guides/img/iso-moto-h3.jpg "http://127.0.0.1:8091/#tab=iso&mode=motorbike&..."
```
