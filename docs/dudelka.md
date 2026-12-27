# Dudelka specialization

Upstream baseline: `8a8f4d6dea9f985a7932ca33e39fee51bd965317` (master,
2026-11-27). Do not revert the new compact graph/turn/segment storage to the
November release format. Rebuild both regional graphs from source using a
matched tools and runtime image.

## Street names and road references

The production extractor keeps the profile's street strings in memory for
parallel-edge selection, graph compression, intersection classification and
turn guidance. It discards the table after turn guidance and removes any
stale `.osrm.names` file from the output directory. The edge-based node archive
deduplicates the remaining annotations by class mask, travel mode and driving
side. Its `/common/ebg_node_data/routing_annotations` records are two bytes each.
Lane descriptions used during extraction are already represented in the turn
lane data. Partitioning carries the reduced annotations through node reordering.

The production router reads both annotation layouts and ignores legacy name
archives. Waypoints and steps have empty `name` strings, and route legs have an
empty `summary`. Optional `ref`, `pronunciation`, rotary text, `destinations`
and `exits` are omitted. On input with street labels, the final step
post-processing uses the same rules as for unnamed roads. Preprocessed turn
instructions, compact navigation stress and routing costs still use the full
extraction results. The developer build reads reduced annotations with general CH graphs and
retains upstream name output for its regression data.

Ural and Auvergne were rebuilt with the same clipped PBFs and Dudelka foot
profile. Both passed the duration-only CH metric audit. A single-thread Ural
extraction produced identical graph, geometry and turn data before and after.
Independent parallel rebuilds kept sampled route and table durations, smart
snap choices and Trip order identical. Some geometry and distances varied
between equal-duration paths. The largest sampled distance difference was
0.8 m in Ural and 0.1 m in Auvergne. One alternate Ural path changed the
navigation stress count by one.

With graph order held fixed, the tested Nearest, guided and compact Route,
both smart-snap modes, Table, and full and order-only Trip responses matched
byte for byte. Each regional query package saved 5,632 bytes by eliminating
its empty name archive. The annotation payload dropped from eight bytes to
two within the same TAR block. Including independent contraction differences,
fresh-build query package sizes were 855,582,348 → 855,585,420 bytes in Ural
and 728,775,060 → 728,713,620 bytes in Auvergne.

The Linux Docker Desktop benchmark held each regional graph fixed and changed
the name and annotation storage. Each of seven warmed rounds used one pinned
CH mmap worker. The mixed workload sent 200 requests across duration and
distance tables, compact Route with navigation stress, and order-only Trip.
Guided Route and Nearest each used 160 requests per round. Values are medians,
with PSS sampled after the mixed workload.

| Region | Mixed peak RSS (KiB) | Mixed PSS (KiB) | Mixed CPU (s) | Mixed p95 (ms) | Guided Route p95 (ms) | Nearest p95 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Ural | 147,836 → 147,956 | 143,763 → 143,897 | 4.22 → 4.10 | 41.295 → 39.080 | 1.744 → 1.728 | 0.193 → 0.196 |
| Auvergne | 130,584 → 130,204 | 126,622 → 126,282 | 3.26 → 3.24 | 31.463 → 30.940 | 1.523 → 1.491 | 0.198 → 0.206 |

## Duration-only CH datasets

The production build (`DUDELKA_CH_MMAP_ONLY=ON`) stores CH edges as 16-byte
records with a target, turn ID or shortcut middle node, direction flags,
one signed 32-bit metric, and distance. It requires `weight_name=duration` and
`weight_precision=1`. The contractor compares stored integer costs after Lua
rounding and any updater changes. It checks both directions of every geometry,
the original turn arrays, active edge-expanded edges, and every contracted edge
including shortcuts. It rejects unequal costs and turn identities outside the
29-bit field before writing the graph. The general native CH build retains separate metrics for other profiles.
MLD query support has been removed; legacy MLD archive and offline customizer
code remains for storage/preprocessing regression coverage.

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
its adaptive cost encoding and constant datasource encoding. At this stage,
each regional graph had a single 8-byte edge annotation record shared by all
edge-based nodes.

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

## Cache-line-packed edge-based nodes

The regional audit measured each field in the original `nodes8` arrays. Both
directions of every geometry were present exactly once. Components and the
tiny flag vary and are required for snapping. The annotation table contains
one 8-byte record per region, and every node refers to annotation zero.

| Field | Stored bits | Ural, 4,063,550 nodes | Auvergne, 2,815,946 nodes |
| --- | ---: | --- | --- |
| Geometry ID | 21 | 0–2,031,774 | 0–1,407,972 |
| Direction | 1 | 2,031,775 each way | 1,407,973 each way |
| Component ID | 15 | 1–29,787 | 1–25,660 |
| Tiny | 1 | 165,884 true, 3,897,666 false | 172,420 true, 2,643,526 false |
| Annotation ID | 0 | All zero | All zero |
| Segregated | 0 | All false | All false |

Eligible production datasets store twelve little-endian 40-bit records and
four zero padding bytes per 64-byte block in `/common/ebg_node_data/node_blocks5`.
The member's metadata counts nodes. The last unused slots and the top two
bits of every record are zero. The decoder reads eight bytes beginning at the
record's first byte and masks the requested fields. The last read ends at byte
62 of the block. The archive loader calculates data offsets from the next TAR
header and the entry's 512-byte rounded payload. Both regional payloads begin
at file offset 2,560. Startup checks the mapped extent and address, block size,
node count, reserved bits and padding. The raw and 8-byte encodings
remain available for datasets with other field values, and the general
developer writer retains its previous format.

| Section | Ural before → after (bytes) | Savings (bytes) | Auvergne before → after (bytes) | Savings (bytes) |
| --- | ---: | ---: | ---: | ---: |
| Edge-based node payload | 32,508,400 → 21,672,320 | 10,836,080 | 22,527,568 → 15,018,432 | 7,509,136 |
| Shared annotation | 8 → 8 | 0 | 8 → 8 | 0 |
| Connectivity checksum | 4 → 4 | 0 | 4 → 4 | 0 |

The geometry archives already share the adaptive cost pool. Their paired constant
datasource buffers are individually 2,519 bytes in Ural and 977 bytes in
Auvergne. CH entry class IDs use 48 and 56 values, and both query penalty arrays
use 0 and 20. Both pre- and post-turn bearing arrays span all 256 codes and
match at only 1,589 of 518,764 Ural turns and 1,629 of 489,756 Auvergne turns.
The R-tree, packed OSM IDs, geometry and intersection data serve routing or
public API fields. The existing all-enabled filter and no-lane encodings
already have empty payloads.

The production writer repacked both full node arrays and the reader
round-tripped every field. Nearest, guided and compact Route, Table, and
Trip responses matched byte for byte. GCC 14.2 with LTO and
`-mtune=cascadelake` produced a multiply and shift for division by 12,
two address calculations, and one 64-bit record load. Both getters unpack
their fields with shifts and masks.

The following are medians of seven warmed rounds on Linux Docker Desktop.
Each mixed round sent 200 requests to one pinned CH mmap worker. Guided
Route and Nearest sent 160 requests each per round. File-backed PSS was
sampled after the mixed workload.

| Region | Mixed CPU (s) | Mixed p95 (ms) | File-backed PSS (KiB) | Guided Route p95 (ms) | Nearest p95 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Ural | 4.13 → 4.10 | 38.986 → 38.941 | 144,640 → 143,920 | 5.710 → 5.641 | 0.448 → 0.435 |
| Auvergne | 3.24 → 3.27 | 30.966 → 31.538 | 128,106 → 127,608 | 4.513 → 4.468 | 0.493 → 0.489 |

The Auvergne mixed result was retested over nine rounds with the same
router binary reading both layouts. Median CPU time was 3.92 → 3.91 s
per 240 requests and p95 was 30.926 → 30.929 ms. Median mixed peak RSS
in the seven-round comparison was 149,408 → 148,740 KiB in Ural and
132,756 → 132,288 KiB in Auvergne.

With warm filesystem caches, median `--trial` wall time was 1.78 → 4.22 ms
in Ural and 1.75 → 3.54 ms in Auvergne. The startup scan validates the mapped
blocks in bounded batches and releases pages as it finishes each batch.

Production: Linux 5.15, KVM, two Cascade Lake vCPUs, 3.82 GiB RAM,
2 GiB swap, 4096-byte pages, 64-byte cache lines. CH and mmap with one worker
per region; no CPU affinity. Optimize file-backed working set, not only the
binary or image size.

## Phase 1: repository and distribution cleanup

Removed native Node.js/Python bindings, their tests and distribution automation,
and the duplicate Dockerfile. The JS HTTP integration harness and C++ tests
stay. The tools image ships extract, partition, contract and routed.
The runtime ships routed. Both regional builders can use the existing
partition-based CH node reordering before contraction. The native customizer
remains solely for offline archive and preprocessing tests.
Upstream regression profiles remain in source for testing but only foot.lua
and shared helpers are shipped by the tools image.

No change to graph serialization, pedestrian semantics or routing algorithm
is made in this phase.

## Phase 2: engine dependency cleanup

Match and Tile HTTP/C++ services, parsers and dedicated routing implementations
are removed. Alternative route searches are removed; `alternatives=false` and
`alternatives=0` remain accepted, positive requests return `NotImplemented`.
CH is the only query algorithm. All builds omit the MLD query facades,
Match range search and Tile lookup. Area snapping still uses the underlying
R-tree box search. Lua profiles still set the serialized matching speed field,
which the router ignores.


Keep Route, Nearest, Table, Trip, JSON, geometry, hints, distance annotations,
R-tree, access rules, Lua preprocessing and intersection bearings (the compact
navigation-stress implementation counts intersection bearings directly).

The Debian production build now enables `DUDELKA_CH_MMAP_ONLY`: no MLD search
implementations or process/shared-memory allocators are compiled into ENGINE,
only CH is instantiated, and the router defaults to one worker and direct mmap.
Explicit MLD, non-mmap and shared-memory startup modes are rejected.
CH query storage ignores cells, partition, mldgr and cell_metrics files even
if present, including the native-turn-format probe. The partitioner remains
available for CH preprocessing/locality. No graph format changes.

This is an intermediate build split: a separate native developer build with
`DUDELKA_CH_MMAP_ONLY=OFF` retains CH regression tests, native storage loading
modes, and offline customizer/archive tests while shared preprocessing
dependencies are audited.
FlatBuffers response serialization, schemas, and the FlatBuffers and vtzero
build dependencies are removed. Only JSON is supported by GET and POST;
unsupported binary formats are rejected as InvalidQuery. Next audit the remaining MLD-specific archive/customizer and storage-provider
code separately. Do not delete partitioner, guidance or storage code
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
intersection bearings. Production extraction writes one bit per node in
`/common/intersection_bearings/navigation_junctions` in `.osrm.icd`. The loader
checks the dimensions against the coordinate count. Older graphs fall back
to the bearing class range. Guided requests still use the full bearings.
Compact routes handle short departure and arrival maneuvers without building
steps and use the full coordinates before guidance endpoint trimming.

`smart_snap=initial_pair` considers two-point endpoints and
`smart_snap=last_waypoint` considers the last point. Candidate selection keeps
the existing five-nearest search, strict 40 m cutoff, and 120 s improvement
threshold. Production pair searches bound the duration matrix by the
largest time that could win. The reverse search allows for negative source
offsets. Public Table and Trip requests always compute the full matrix.

When U-turns are allowed, the original route has no area adjustments and
none of the first point's closest candidates is on a tiny component, the
earlier legs are independent of the last snap. The router scores the final
leg with the same via search and adds the saved prefix duration. Promising
candidates still go through the full route check. Other multi-stop requests
use the full search for every candidate.

`order_only=true` on Trip returns `order`, the optimized sequence of
zero-based input indices. It omits the final route search and reconstruction.
With fixed endpoints the exact solver stores only subsets of the interior
stops and adds the destination at the end. The 15-stop cutoff and larger-trip
heuristic are unchanged. Duration matrices with up to 65,535 backward search
records use a request-local index with 16-bit links. Larger matrices and
distance queries retain the sorted lookup.

The Rust client requests identity encoding for this local link and reads typed
responses. Guidance lane shards and maneuver overrides can be omitted with
`--disable-feature-dataset=GUIDANCE_DETAILS`. Retain intersection bearings
and turn instructions for native stress counting.

### Trip and Table working memory

The exact Trip solver pairs each subset of stops with its complement in one
row. The two subsets have no possible last stop in common. Each cost is
written once, and reconstruction still selects the lowest numbered predecessor
on ties. Larger trips reuse a single buffer of forward and reverse edge costs
across 2-opt passes. CH searches retain temporary weights only for the current
source. Duration and requested distance results still cover the whole matrix.

These are calculated buffer sizes on 64-bit builds, excluding allocator
overhead, output arrays and the search heap. The baseline is `995175bdf`.

| Buffer | Before | After |
| --- | ---: | ---: |
| 15-stop fixed-endpoint Trip costs | 448 KiB | 208 KiB |
| 15-stop round trip costs without fixed destination | 960 KiB | 448 KiB |
| 100-stop 2-opt scratch space | 2,016 bytes per pass | 800 bytes reused |
| 80 × 80 CH search weights | 25,600 bytes | 320 bytes |

A standalone Windows MSVC `/O2` comparison used 12 synthetic Manhattan
distance matrices per size and nine rounds alternating solver order. Median
time per 15-stop solve fell from 808 to 383 µs with fixed endpoints and
from 1,751 to 859 µs for round trips. These measurements exclude snapping,
CH searches and HTTP processing. Use the regional benchmark below to check
end-to-end performance on Linux. No graph rebuild is needed for these changes.

## Query bundles

Run [the packager](../scripts/dudelka_package.py) on a completed production
CH graph as shown in the [quick start](../README.md#3-package-and-serve-the-walking-graph).
It checks the CH layout and connectivity checksum, copies the query files
and writes `SHA256SUMS`. It includes all three open-area files when present.
For an embedded RQL index it also checks the edge checksum and copies `.ebg`.
Use `--guidance` for routers that load `GUIDANCE_DETAILS`. Release scripts
should verify the manifest instead of assuming a fixed file count.

### Road index format

Extraction writes the only supported road index format directly to
`.osrm.fileIndex`. The 64-byte header contains `OSRMLF01`, a little-endian
32-bit record count, a 32-bit leaf capacity and 48 zero bytes. Each road
record occupies 16 bytes. Each full leaf retains 204 segments and spans
51 cache lines of 64 bytes. The separate open-area index is unchanged.

Each of the four words carries a 26-bit ID. The largest coordinate ID is
67,108,863. The largest segment ID is 67,108,862 because the all-ones value
represents a missing reverse segment. The segment position has 15 bits.
An extract exceeding the limits fails instead of truncating IDs.
Partitioning renumbers packed segment IDs in place. Packaging checks
the header and leaf count against `.ramIndex` and copies the index unchanged.

**Rebuild the graph and all readers together.** New readers reject the old
raw index. Older readers cannot safely interpret the new file with the same
name. Run extraction, optional partitioning and contraction with matching
tools in a new directory. Rebuild RQL against the same OSRM revision if it
shares this graph. Verify the manifest, run the router with `--trial=1`
and the deployment flags, then switch the graph and binaries together.
Roll back using the previous graph and its matching binaries.

The [smoke test](../scripts/dudelka-smoke.py) checks extraction, partitioning,
invalid input, and HTTP behavior with and without guidance details. See the
[regional measurements](dudelka-redundancy-audit.md). On Linux, benchmark a
regional bundle with coordinates inside the graph.

```sh
python3 scripts/ch_benchmark.py build/query/map.osrm build/osrm-routed \
  --no-guidance --center 60.5975 56.8389 --spread 0.02 --points 16 \
  --rounds 6 --samples 32 --requests 32 --workload client --workload nearest
```

### Snapping

Production snapping reuses the verified duration metric for both weight
and duration. Compact Route, its smart-snap candidates, order-only Trip and
duration-only Table skip summing distances across the rest of the geometry.
They retain both partial segment distances and direction validity checks.
Distance Table still needs the full offsets and CH edge distances.

## Spatial layout and rollout

Production extraction visits the lower-numbered endpoint of each compressed
edge pair in Hilbert order before assigning geometry IDs. Nearby paths share
more mapped pages for geometry nodes, offsets and costs. Edge orientation
is preserved. The native developer extractor keeps the previous ordering.

Query improvements work on existing compatible graphs. To use the spatial
layout and junction bitmap, extract and contract a fresh release with the
production tools. Run partitioning between those steps if used. Rebuild the
RQL index with `--rql-index` when needed. Geometry IDs are release-specific,
so replace the whole bundle together and refresh consumers of geometry IDs.

A local Ural comparison held the CH graph and requests fixed and repacked
the geometry and edge-based node references in spatial order. One mmap worker
served 168 requests around Yekaterinburg across compact routing, smart snaps
and duration tables. All four layouts returned identical HTTP bodies.
Process PSS after the workload was 183.7 MiB with the original layout,
171.9 MiB with only the bitmap, 117.3 MiB with only the spatial layout and
105.4 MiB with both. This measures a localized workload on Docker Desktop.
A broader geographic spread or guided routes can bring more pages into memory.

## CPU and profiling

A separate Ural run compared the router at `d6dfa0e16` with these query
changes on the same original graph. The test used GCC 14.2 Release without
LTO, one pinned CH mmap worker on Docker Desktop and five rounds with
alternating binary order. Values are median router CPU milliseconds per
request across rounds. Each round used 36 distinct routes or tables and
12 fixed-endpoint trips. Walking edits use consecutive input points spaced
80–400 m apart. City points were sampled independently in the same area.

| Request | Walking edits, before → after | City points, before → after |
| --- | ---: | ---: |
| Two-point initial pair | 2.921 → 0.712 | 3.702 → 2.820 |
| Four-point last waypoint | 1.461 → 0.907 | 7.301 → 4.101 |
| Twelve-point last waypoint | 5.137 → 2.263 | 25.379 → 10.602 |
| Fifteen-stop order-only Trip | 13.651 → 9.970 | 14.504 → 11.017 |
| 16 × 16 duration Table | 10.640 → 10.110 | 11.880 → 11.865 |

All 1,038 sampled HTTP responses matched byte for byte, including additional
cases for duplicate stops, continuation, endpoint constraints and larger
tables. Table CPU changed little on independent city points. These figures
describe local workloads and do not predict production CPU or latency.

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

Use `--samples` to cycle through deterministic coordinate sets. For example,
compare the client's two smart-snap modes and fixed-endpoint Trip on 24 sets.

```sh
python3 scripts/ch_benchmark.py region.osrm ./baseline/osrm-routed ./build/osrm-routed \
    --center 60.60 56.84 --spread 0.02 --samples 24 --warmup 24 --requests 120 \
    --workload smart_pair --workload smart_last --workload trip_fixed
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
