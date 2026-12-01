# Dudelka OSRM

A walking-routing fork of [Project OSRM](https://github.com/Project-OSRM/osrm-backend)
based on upstream master at `8a8f4d6dea9f985a7932ca33e39fee51bd965317`
(2026-11-27), including its compact routing datasets and storage improvements.

Production is Linux/amd64, CH, read-only mmap and one worker per region.
The Rust backend in [Dudelka](https://github.com/LesnikApps/dudelka-frontend)
uses HTTP JSON compact Route and order-only Trip in production. Nearest,
Table, conventional Route and full Trip remain available for regression tests
and diagnostics. Node.js and Python
native bindings and upstream publishing infrastructure are not part of this fork.
Match, Tile and alternative route search are removed; ordinary route options remain compatible. The shared engine and relevant upstream regression tests are retained during specialization.

## Build

Run from the repository root on a development machine with Docker:

```sh
docker build --platform linux/amd64 -f docker/Dockerfile-debian \
  --target tools -t dudelka-osrm:tools .
docker build --platform linux/amd64 -f docker/Dockerfile-debian \
  --target runtime -t dudelka-osrm:runtime .
```

The tools image ships `osrm-extract`, `osrm-contract`, `osrm-partition`
(optional CH locality experiment) and `osrm-routed`. Use Dudelka's own
walking Lua profile and the shared `profiles/lib` helpers for regional graph
builds, not a car profile. The runtime image ships only the router and runtime
libraries. All router builds support CH only. The Docker build compiles only direct mmap
runtime loading, defaults to
one worker, and rejects other loading modes. Build regional graphs with this same source revision before
deployment. Keep generated data outside Git.

```sh
docker run --rm -v "$PWD/data:/data" dudelka-osrm:tools \
  osrm-extract -p /opt/foot.lua /data/map.osm.pbf
docker run --rm -v "$PWD/data:/data" dudelka-osrm:tools \
  osrm-contract /data/map.osrm
docker run --rm -p 127.0.0.1:5000:5000 -v "$PWD/data:/data:ro" dudelka-osrm:runtime \
  osrm-routed --algorithm ch --mmap --threads 1 --ip 0.0.0.0 /data/map.osrm
```

The example uses upstream foot.lua for a standalone smoke test only.
Production requires the application profile. Stop the router before replacing
its mmap-backed graph files. Pin the built image digest in deployment.

## Development

See [the specialization plan](docs/dudelka.md), [dataset format](docs/dataset-format.md),
[tools](docs/tools.md), [HTTP API](docs/http.md), [profiles](docs/profiles.md) and
[testing](docs/testing.md). Node.js is used only for the upstream Cucumber
test harness; Python scripts remain useful for diagnostics.

The project retains the upstream BSD-2-Clause license and contributor notices
in [LICENSE.TXT](LICENSE.TXT). See the upstream repository for its original
distribution and documentation.
