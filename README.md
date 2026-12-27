# Dudelka OSRM

**A lightweight, self-hosted pedestrian routing engine for [Dudelka](https://github.com/LesnikApps/dudelka-frontend).**

This is a specialized C++ fork of the [Open Source Routing Machine (OSRM)](https://github.com/Project-OSRM/osrm-backend). It converts regional OpenStreetMap extracts into walking networks and serves fast route geometry, waypoint snapping, travel-time and distance matrices, and stop-order optimization over HTTP.

Rather than maintaining a general-purpose navigation platform, this fork focuses on Dudelka's walking-route planning workload: compact responses, predictable CPU and memory usage, and small regional routing datasets on resource-constrained Linux servers.

## What makes this fork different?

| Area | Dudelka OSRM |
| --- | --- |
| Routing | Contraction Hierarchies (CH) only; production uses a duration-based pedestrian metric. |
| Deployment | Linux/amd64, direct read-only memory mapping (mmap), one worker per region by default. |
| Compact Route | Full polyline6 geometry, per-leg distances and geometry offsets without constructing turn-by-turn steps. |
| Smart snapping | Evaluates nearby candidate endpoints to avoid unnecessary walking detours. |
| Navigation stress | Counts distinct junction locations with at least three intersection bearings, without generating guidance steps. |
| Order-only Trip | Returns the optimized order of stops without reconstructing the final route. |
| Storage | 16-byte duration-only CH edges, 16-byte R-tree road segments, cache-line-packed edge-based nodes where eligible, and deduplicated routing annotations. |
| Distribution | Separate Docker images for offline graph preparation and the minimal HTTP router. |

Pedestrian area meshing is also available as an opt-in experimental feature, allowing routes through open squares and plazas rather than only along mapped paths. See [area routing](docs/areas.md).

The contractor additionally supports optional `--rql-index` generation for a separate RQL engine, indexing immutable edge-expanded records in the CH archive. It requires the production build and static, unfiltered base metrics; it is not a new HTTP routing service in this repository. See [the index implementation](include/contractor/rql_index.hpp).

## How it fits into Dudelka

```mermaid
flowchart LR
    OSM[Regional OpenStreetMap extract] --> Extract[osrm-extract + walking Lua profile]
    Extract --> Contract[osrm-contract / CH]
    Contract --> Graph[Regional routing files]
    Graph --> Router[osrm-routed / read-only mmap]
    Client[Dudelka Rust backend] <-->|HTTP JSON| Router
    Client <-->|Application API| App[Dudelka app]
```

Graph preparation is performed offline. The running service loads the preprocessed regional graph directly through mmap. Dudelka's Rust backend uses compact Route and order-only Trip in production; conventional Route, Nearest, Table and full Trip remain available for diagnostics and regression testing.

## HTTP API

All four services use JSON. Coordinates are longitude, latitude, and the actual walking behavior is determined by the Lua profile used during extraction, not the profile string in the URL.

| Endpoint | Purpose |
| --- | --- |
| `/route/v1/foot/…` | Route through two or more coordinates; compact or conventional output. |
| `/nearest/v1/foot/…` | Snap coordinates to the walkable network. |
| `/table/v1/foot/…` | Duration and/or distance matrices between coordinates. |
| `/trip/v1/foot/…` | Optimize stop order; optionally return the full route. |

### Compact walking route

```sh
curl 'http://localhost:5000/route/v1/foot/3.000,45.000;3.003,45.000?compact=true&overview=full&geometries=polyline6&navigation_stress=true&smart_snap=initial_pair'
```

The compact response contains a full encoded polyline6 `geometry`, total `distance`, `leg_distances`, `leg_offsets` into the decoded geometry, and waypoint information (`waypoints` and `input_waypoints`, unless skipped). Request `navigation_stress=true` to include the junction count. Compact mode requires full polyline6 geometry and does not support steps, annotations or custom waypoint indices. For multi-stop routes, `smart_snap=last_waypoint` can optimize the final snap.

### Optimize stop order

```sh
curl 'http://localhost:5000/trip/v1/foot/3.000,45.000;3.001,45.001;3.003,45.000?roundtrip=false&source=first&destination=last&order_only=true'
```

An example response (indices refer to the original input coordinates):

```json
{"code":"Ok","order":[0,1,2]}
```

These coordinates match the repository's synthetic smoke-test network; substitute routable coordinates inside your own regional extract when using the quick start below.

### Compatibility and intentional limits

- No MLD query engine, Match, Tile, alternative-route search, FlatBuffers responses, or native Node.js/Python bindings.
- Conventional JSON Route, including turn-by-turn instructions and supported annotations, is retained. Production waypoint and step names and leg summaries are empty; optional street references, pronunciations, rotary names, destinations and exits are omitted.
- The production Docker build rejects non-mmap and shared-memory startup modes. The native developer build retains other CH loading modes and offline archive/preprocessing regression coverage.

See [HTTP API reference](docs/http.md) for standard OSRM parameters (some upstream examples are retained for reference), and [Dudelka specialization](docs/dudelka.md#dudelka-http-client) for the custom response contract.

## Why specialize? Measured results

Measurements in [the specialization notes](docs/dudelka.md) illustrate the benefits on two real regional walking graphs.

| Metric | Ural | Auvergne |
| --- | ---: | ---: |
| Runtime dataset, before → after duration-only CH | 973.5 → 826.3 MiB | 796.5 → 702.2 MiB |
| Mixed-workload file-backed PSS, before → after | 150.6 → 141.3 MiB | 131.8 → 125.7 MiB |
| Guided vs compact Route p95 | 7.21 → 2.36 ms | 5.96 → 1.92 ms |
| Median guided vs compact response | 69,809 → 3,039 bytes | 83,720 → 4,237 bytes |

The storage comparison used matching requests before and after the duration-only format change. The Route comparison used 160 requests per mode and region, on localhost with identity encoding, on the same fork binary. Both were measured with one CH mmap worker on Linux Docker Desktop. These are historical, workload-specific measurements, not end-to-end production latency guarantees or a benchmark against the latest upstream release.

## Quick start

Requirements: Git, Docker with BuildKit, and a regional `.osm.pbf` extract (for example from [Geofabrik](https://download.geofabrik.de/)). Build the tools and runtime images from the same source revision.

### 1. Build the images

```sh
git clone https://github.com/LesnikApps/osrm-backend.git
cd osrm-backend

docker build --platform linux/amd64 -f docker/Dockerfile-debian \
  --target tools -t dudelka-osrm:tools .
docker build --platform linux/amd64 -f docker/Dockerfile-debian \
  --target runtime -t dudelka-osrm:runtime .
```

The `tools` image contains `osrm-extract`, `osrm-partition`, `osrm-contract`, `osrm-routed`, and the bundled foot profile and Lua helpers. The `runtime` image ships only the router and required runtime libraries.

### 2. Prepare a walking graph

Put your regional extract at `data/map.osm.pbf`, then run:

```sh
docker run --rm -v "$PWD/data:/data" dudelka-osrm:tools \
  osrm-extract -p /opt/foot.lua /data/map.osm.pbf

# Optional: reorder nodes for CH cache locality before contraction.
# docker run --rm -v "$PWD/data:/data" dudelka-osrm:tools \
#   osrm-partition --ch-only /data/map.osrm

docker run --rm -v "$PWD/data:/data" dudelka-osrm:tools \
  osrm-contract /data/map.osrm
```

The bundled `foot.lua` is for standalone use and smoke tests. **Production must use Dudelka's application-specific walking profile** with the corresponding `profiles/lib` helpers. The production contractor requires `weight_name=duration`, `weight_precision=1`, and equal stored weights and durations.

### 3. Package and serve the walking graph

Use Python 3.11 or newer to stage a **new** query directory. Keep the original graph for preprocessing and rollback. **This is a breaking dataset change.** The extractor writes [16-byte R-tree segments](docs/dudelka.md#query-bundles) directly. Rebuild existing graphs and update the router and any RQL consumers together. The filename is unchanged.

```sh
python3 scripts/dudelka_package.py data/map.osrm build/query
(cd build/query && sha256sum -c SHA256SUMS)
docker run --rm -p 127.0.0.1:5000:5000 \
  -v "$PWD/build/query:/data:ro" dudelka-osrm:runtime \
  osrm-routed --algorithm ch --mmap --disable-feature-dataset=GUIDANCE_DETAILS \
  --threads 1 --ip 0.0.0.0 /data/map.osrm
```

For full guidance, package with `--guidance` and omit `--disable-feature-dataset=GUIDANCE_DETAILS`.

Query the local API using the examples above, with coordinates within your extract. Keep graph artifacts out of Git. Rebuild regional graphs when changing the profile or incompatible dataset layouts, keep tools and runtime revisions matched, stop the router before replacing mmap-backed files, and pin the image digest for deployment.

## Development and verification

The engine is C++20 with CMake and vcpkg; routing profiles are Lua. Node.js is used for the retained Cucumber integration tests, and Python for smoke tests and diagnostics, not native runtime bindings.

Run the standalone Docker smoke test after building both images:

```sh
python3 scripts/dudelka-smoke.py \
  --tools dudelka-osrm:tools --runtime dudelka-osrm:runtime
```

It generates its own tiny walking network, exercises the HTTP contract, checks the compact archive layouts and invalid-data handling, and verifies the tools/runtime image split. No regional PBF is required for this test.

For native CH development, configure with `DUDELKA_CH_MMAP_ONLY=OFF` to retain the broader test configuration. See [development](docs/developing.md), [testing](docs/testing.md), and [AGENTS.md](AGENTS.md).

| Further reading | Description |
| --- | --- |
| [Dudelka specialization](docs/dudelka.md) | Architecture decisions, storage changes, API extensions and regional benchmarks. |
| [Dataset format](docs/dataset-format.md) | Routing archive formats and storage layout. |
| [Tools](docs/tools.md) · [Router](docs/routed.md) | Preprocessing and server options. |
| [Profiles](docs/profiles.md) · [Area routing](docs/areas.md) | Lua routing rules and experimental pedestrian meshing. |
| [CH benchmark](scripts/ch_benchmark.py) | Compare HTTP output, CPU, memory and latency across router binaries. |

## Upstream and license

Forked from [Project OSRM](https://github.com/Project-OSRM/osrm-backend), based on upstream master at [`8a8f4d6`](https://github.com/Project-OSRM/osrm-backend/commit/8a8f4d6dea9f985a7932ca33e39fee51bd965317) (2026-11-27). This fork retains upstream's BSD-2-Clause license and contributor notices in [LICENSE.TXT](LICENSE.TXT). OpenStreetMap data is subject to its own [license and attribution requirements](https://www.openstreetmap.org/copyright).
