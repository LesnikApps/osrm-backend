# Dudelka specialization

Upstream baseline: `8a8f4d6dea9f985a7932ca33e39fee51bd965317` (master,
2026-11-27). Do not revert the new compact graph/turn/segment storage to the
November release format. Rebuild both regional graphs from source using a
matched tools and runtime image.

## Duration-only CH datasets

The production build (`DUDELKA_CH_MMAP_ONLY=ON`) stores CH edges as 16-byte
records with a target, turn ID or shortcut middle node, direction flags,
one signed 32-bit metric, and distance. It requires `weight_name=duration` and
`weight_precision=1`. The contractor compares stored integer costs after Lua
rounding and any updater changes. It checks both directions of every geometry,
the original turn arrays, active edge-expanded edges, and every contracted edge
including shortcuts. It rejects unequal costs and turn identities outside the
29-bit field before writing the graph. The general CH and MLD build retains
separate metrics for other profiles. Direct MLD loading also works alongside
a duration-only CH archive in the same directory.

The runtime checks the CH archive layout and compares its connectivity
checksum against `.osrm.ebg_nodes`. Run extract, partition if used, and contract
with matching tools when migrating older data. The runtime package can omit
`.osrm.edges`, `.osrm.turn_weight_penalties`, and
`.osrm.turn_duration_penalties`. Keep them in the preprocessing workspace for
contraction, customization, and updates.

Verified all-enabled filters and all-invalid lane IDs have empty payloads in the
CH archive. Active filters and populated lane IDs keep their regular encoding.
The datasource archive encodes the single default `lua profile` source
implicitly. Named traffic sources retain their names and IDs. Geometry keeps
its adaptive cost encoding and constant datasource encoding. The regional
graphs each have a single 8-byte edge annotation record shared by all edge-based
nodes.

Packed OSM IDs serve Nearest's `nodes` and Route's `annotations=nodes`, as well
as preprocessing lookups for traffic updates. Entry classes and pre/post-turn
bearings serve guided Route steps. Intersection bearings also serve compact
Route navigation stress, which Dudelka's Rust client requests along with
compact geometry and smart snapping. That client uses Trip's `order_only`.
The HTTP APIs continue to return node IDs, guidance, and datasource metadata
for callers that request them.

The regional archive audit found zero mismatches and zero invalid sentinels in
the following records. Both directions of each geometry were decoded through
the runtime view.

| Region | Active edge-expanded edges | Original CH edges | Shortcuts | Preprocessing turns | Query turns | Directed segments |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Ural | 8,542,680 | 8,542,631 | 19,652,206 | 8,542,680 | 518,764 | 26,488,030 |
| Auvergne | 5,495,205 | 5,495,169 | 12,145,329 | 5,495,205 | 489,756 | 32,997,818 |

Both full regions were recontracted from their existing preprocessing outputs.
Each rebuilt graph loaded without the three turn shards, and matched regional
Nearest, guided and compact Route, Table, and Trip responses byte for byte.

Linux Docker Desktop measurements used the same edge order, coordinates and
HTTP requests before and after the format change. The seven-round mixed test
used one mmap worker and included both Table annotation modes, compact Route
with navigation stress, and order-only Trip. Response bodies matched in every
run. The size column counts runtime files including the three shards required
by the previous build. The memory and timing columns are medians.

| Region | Runtime files (MiB) | File-backed PSS (MiB) | Peak RSS (MiB) | CPU per 200 requests (s) | p95 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Ural | 973.5 → 826.3 | 150.6 → 141.3 | 155.2 → 145.9 | 4.15 → 4.11 | 39.315 → 39.269 |
| Auvergne | 796.5 → 702.2 | 131.8 → 125.7 | 136.3 → 130.1 | 3.29 → 3.24 | 31.339 → 30.959 |

Production: Linux 5.15, KVM, two Cascade Lake vCPUs, 3.82 GiB RAM,
2 GiB swap, 4096-byte pages, 64-byte cache lines. CH and mmap with one worker
per region; no CPU affinity. Optimize file-backed working set, not only the
binary or image size.

## Phase 1: repository and distribution cleanup

Removed native Node.js/Python bindings, their tests and distribution automation,
and the duplicate Dockerfile. The JS HTTP integration harness and C++ tests
stay. The tools image ships extract, partition, contract, customize and routed.
The runtime ships routed. Both regional builders use the existing
partition-based CH node reordering before contraction. Customize is available
for preparing offline MLD comparison datasets.
Upstream regression profiles remain in source for testing but only foot.lua
and shared helpers are shipped by the tools image.

No change to graph serialization, pedestrian semantics or routing algorithm
is made in this phase.

## Phase 2: engine dependency cleanup

Match and Tile HTTP/C++ services, parsers and dedicated routing implementations
are removed. Alternative route searches are removed; `alternatives=false` and
`alternatives=0` remain accepted, positive requests return `NotImplemented`.
The normal CH and MLD shortest-path and matrix searches are unchanged.
Unused CH secondary/tertiary heaps and map-matching TLS heaps are removed.
The MLD matching helper type and profile/storage fields remain for the MLD and
serialization audit; this phase does not change the serialized graph contract.


Keep Route, Nearest, Table, Trip, JSON, geometry, hints, distance annotations,
R-tree, access rules, Lua preprocessing and intersection bearings (the Rust
navigation-stress implementation reads step intersections).

The Debian production build now enables `DUDELKA_CH_MMAP_ONLY`: no MLD search
implementations or process/shared-memory allocators are compiled into ENGINE,
only CH is instantiated, and the router defaults to one worker and direct mmap.
Explicit MLD, non-mmap and shared-memory startup modes are rejected.
CH query storage ignores cells, partition, mldgr and cell_metrics files even
if present, including the native-turn-format probe. The partitioner remains
available for CH preprocessing/locality. No graph format changes.

This is an intermediate build split: a separate native developer build with
`DUDELKA_CH_MMAP_ONLY=OFF` retains the remaining upstream MLD and storage
regression tests while the shared preprocessing dependencies are audited.
FlatBuffers response serialization, schemas, and the FlatBuffers and vtzero
build dependencies are removed. Only JSON is supported by GET and POST;
unsupported binary formats are rejected as InvalidQuery. Next remove the
remaining unused MLD and storage-provider code paths from the source tree. Do not delete partitioner, guidance or storage code
merely because a related endpoint is unused. The new master compact data path
and common storage types require a fresh dependency audit. No claim of RAM
savings from removing packaging and wrappers.

## Dudelka HTTP client

`compact=true&overview=full&geometries=polyline6` on Route returns a flat
response with `geometry`, `distance`, `leg_distances`, `leg_offsets`,
`waypoints`, and `input_waypoints`. The offsets index the unsimplified
overview. The first offset is zero, intermediate offsets start their next
leg, and the last offset indexes the final point. The normal Route serializer
still serves requests for turn-by-turn steps and other overview types.

`navigation_stress=true` counts distinct locations with at least three
intersection bearings. It reads the mapped bearing class range and handles
short departure and arrival maneuvers without constructing steps. Compact
geometry uses the full coordinates before guidance endpoint trimming.

`smart_snap=initial_pair` considers two-point endpoints and
`smart_snap=last_waypoint` considers the last point. Candidate selection keeps
the existing five-nearest search, strict 40 m cutoff, and 120 s improvement
threshold. Pair selection uses the duration matrix, while multi-waypoint
selection uses the original route duration and retains the winning path.

`order_only=true` on Trip returns `order`, the optimized sequence of
zero-based input indices. It omits the final route search and reconstruction.
The Rust client requests identity encoding for this local link and reads typed
responses. Guidance lane shards and maneuver overrides can be omitted with
`--disable-feature-dataset=GUIDANCE_DETAILS`. Retain intersection bearings
and turn instructions for native stress counting.

## CPU and profiling

The amd64 Docker build tunes GCC for Cascade Lake and retains the generic
amd64 instruction set. `--build-arg OSRM_CPU_TUNE=generic` builds a control.
Use the same graph, one worker and the same requests to compare CPU time,
tail latency, cache misses, page faults, RSS and anonymous versus file-backed
memory. LTO stays enabled in the release build.

For GCC PGO, configure a release build with `-DOSRM_PGO_MODE=GENERATE`,
build `osrm-routed`, run representative requests against both graphs, and
stop the router normally to flush counters. Reconfigure the same build
directory with `-DOSRM_PGO_MODE=USE` and rebuild `osrm-routed`. Use a separate
holdout request set for the comparison. Train on the actual mix of local
snaps, multi-leg imports, ordinary routes and order-only trips. PGO remains
off in the standard image pending a production-equivalent comparison.

## Verification

Run `osrm-contract --check-weight-duration region.osrm` to inspect an existing
CH graph. The command reports raw stored cost mismatches, totals, and sentinel
counts for original edges, shortcuts, query turns, preprocessing turns if
present, and directed geometry segments if present.

Use `scripts/ch_benchmark.py` on Linux to compare CH mmap binaries on one
unchanged regional dataset. Pass the baseline and successive binaries in build
order. The script records CPU time, peak RSS, anonymous and file-backed PSS,
and p50/p95 latency for duration tables, distance tables, Trip, Route, and a
mixed workload. It also checks HTTP response bodies across the builds.

```sh
python3 scripts/ch_benchmark.py region.osrm ./baseline/osrm-routed ./build/osrm-routed \
    --center 60.60 56.84 --rounds 3 --requests 40
```

The smoke script builds a small walking graph, checks the real HTTP contract
and confirms that the runtime image does not ship preprocessing binaries.
Use the preserved upstream test suite when changing core algorithms, and test
actual regional graphs on Linux before deployment. The tools/runtime images
are built from the same source, not copied from the old v26.11.0 registry tag.

Both regional graphs were rebuilt from the existing clipped PBFs and queried
with one CH mmap worker on Docker Desktop. Eight routes per region compared
compact and conventional geometry, leg offsets, junction counts and Trip
order. The compact overview matched the ordinary full polyline6 overview.

| Region | Guided Route p95 | Compact Route p95 | Median response bytes, guided → compact | Anonymous PSS after mixed requests |
| --- | ---: | ---: | ---: | ---: |
| Ural | 7.21 ms | 2.36 ms | 69,809 → 3,039 | 7.2 MiB |
| Auvergne | 5.96 ms | 1.92 ms | 83,720 → 4,237 | 5.7 MiB |

Each mode used 160 requests per region over localhost with identity encoding.
These are local HTTP measurements on the same fork binary. The PSS values
describe retained anonymous memory after the workload. Cascade Lake, PGO and
peak memory under simultaneous regional traffic still need production-equivalent
measurements.
