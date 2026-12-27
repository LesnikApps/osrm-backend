# Dudelka OSRM redundancy audit

26 December 2026 · OSRM `78f01d880` · frontend `503f51d4` · RQL `9ee191a`

**Follow-up results.** [Packaging](dudelka.md#query-bundles) the three local
regional graphs removed 116.50 MiB of unused files. Packing the R-tree saved
another 164.20 MiB. The combined graph payload fell from 3,775,863,052 to
3,481,532,720 bytes, a **7.8% reduction**. These measurements exclude the
manifests. The original releases remain intact.

## What the application uses

In the adjacent frontend repository, `server-rust/src/routing.rs` lines 407–510
send two kinds of walking requests. River routing normally uses a separate
Rust graph.

| Request | Required behavior |
| --- | --- |
| GET Route | Full polyline6, compact JSON, distance, leg distances and offsets, snapped and input waypoints, optional navigation stress, both smart-snap modes and ordinary snapping |
| GET Trip | Non-roundtrip, first and last fixed, order only, including unreachable-stop errors |

This is a source audit, with no live traffic sample. The release verification
script also queries Nearest, guided Route and Table with both metrics. The
[smoke test](../scripts/dudelka-smoke.py) covers hints, annotations, open areas
and conventional responses. Keep those contracts unless deliberately changing
the supported API. Smart snapping itself needs nearest candidates and duration
matrices. Trip also uses the matrix search before returning the order.

## Release packaging

I checked all 48 files against the SHA-256 manifests in the local
`build/20261226-995175bdf` release. All three CH archives have native turn
penalties, 16-byte duration edges and a connectivity checksum matching
`.ebg_nodes`. The later solver changes at the audited HEAD did not change
these layouts. Values below are uncompressed MiB. They measure disk space.
The loader already skips the redundant files, so removing them from the
package should have no effect on router RSS.

| Region | Original 16 files | Omit six files | Remaining 10 files | R-tree saving | Packed bundle |
| --- | ---: | ---: | ---: | ---: | ---: |
| Ural | 851.06 | 34.27 | 816.79 | 29.14 | 787.66 |
| Auvergne | 719.03 | 23.02 | 696.01 | 34.15 | 661.86 |
| Alps | 2,030.85 | 59.21 | 1,971.65 | 100.91 | 1,870.74 |
| **Total** | **3,600.94** | **116.50** | **3,484.45** | **164.20** | **3,320.25** |

- Keep `.edges`, `.turn_weight_penalties` and `.turn_duration_penalties` in
  preprocessing. Omit them from these query bundles for **116.46 MiB**.
  [Storage](../src/storage/storage.cpp#L215) checks the embedded layout and
  [selects the files to map](../src/storage/storage.cpp#L397).
- All three routers in the frontend's `docker-compose.yml` disable
  `GUIDANCE_DETAILS`. Under that setting [the required file list](../include/storage/storage_config.hpp#L50)
  also drops `.tld`, `.tls` and `.maneuver_overrides` for **42 KiB** total.
  Retain these three for default startup. The
  [benchmark launcher](../scripts/ch_benchmark.py) accepts `--no-guidance`.
- The ten suffixes after `.osrm.` for these specific bundles are
  `datasource_names`, `ebg_nodes`, `fileIndex`, `geometry`, `hsgr`, `icd`,
  `nbg_nodes`, `properties`, `ramIndex` and `timestamp`. Preserve the open-area
  files when generated. RQL releases also need `.ebg` and a matching
  [index built during contraction](../src/contractor/contractor.cpp#L105).

The local release's `graph.sh` selects 16 files and `stage.py` asserts that
count. Replace both with one manifest for the intended consumers and regenerate
the hashes for a fresh staging directory. Run the router with `--trial=1`,
CH, mmap and the deployment flags, then compare the same HTTP probes on both
packages. Leave existing releases and preprocessing inputs intact.

## Storage experiments

**R-tree leaves.** I decoded all 43,043,751 [segment records](../include/extractor/edge_based_node_segment.hpp#L18)
in the three `.fileIndex` files and round-tripped their fields through a
16-byte in-memory encoding. Each of four 32-bit words holds a 26-bit ID.
The remaining bits hold the 15-bit segment position, startpoint flag and both
direction flags, with six bits spare. Reserve the all-ones segment ID for
the missing direction. The Alps have 54 disabled reverse segments. The
largest ordinary segment ID was 7,506,509, node ID 25,666,505 and position
3,082. All fields matched. The test excluded the two padding bytes per
20-byte source record.

The initial experiment converted existing regional indexes after partitioning.
It preserved the original leaf capacity. An isolated C++ comparison checked
the [decoder](../include/extractor/packed_rtree.hpp) against every source
record. All 15,000 regional nearest searches returned the same five segments
in the same order. Those isolated checks used Windows file mapping and
local substitutes for build dependencies. Linux HTTP results follow below.

The [production cache-line optimization](dudelka.md#cache-line-packed-edge-based-nodes)
applies to twelve 5-byte node records per 64-byte block in `.ebg_nodes`.
The 20-byte R-tree segment layout predates the fork. Upstream commit
`1c3cb897c` sized leaves by dividing a 4,096-byte page by the record size.
The original contiguous 204-record leaves span 4,080 bytes each, so their
starts drift by 16 bytes relative to page boundaries. Each packed leaf
occupies exactly 51 cache lines (3,264 bytes) after a 64-byte header.
Neither layout guarantees that a leaf stays within one page. During nearest
search the router reads just the endpoints when scoring the leaf, then
decodes the full record for candidates popped from the queue.

**CH distance.** Four bytes per edge across 92,330,005 edges occupy 352.21 MiB.
Compact Route [measures the emitted geometry](../src/engine/api/compact_route.cpp#L57).
Trip requests durations alone. Distance Table reads the edge distances, and
RQL's `osrm/network.hpp` maps the exact CH record layout. A separate distance
array could reduce the bytes touched by ordinary searches while keeping Table
available. Splitting alone saves no disk space. Dropping distances would
require a different contract and a coordinated RQL reader change.

**Node and guidance data.** Packed OSM IDs occupy 197.63 MiB. Nearest, node
annotations and RQL read them. Full intersection classes and bearings beyond
the junction bitmap occupy 79.63 MiB. Guided steps use those fields. The
[facade](../include/engine/datafacade/contiguous_internalmem_datafacade.hpp#L307)
currently initializes the full view alongside the bitmap. Keep `.icd` and
turn instructions for stress and duplicate-point handling. The Alps also need
22 geometry bits and 17 component bits plus two flags, exceeding the
[five-byte node format](../include/extractor/compact_edge_based_nodes.hpp#L21).

## Query cleanup

- Removed the unused Match range search, matching speed getter, Tile box
  lookup and vector tile helpers. Open areas still use the R-tree box search.
  Walking profiles still set the serialized Lua matching speed property.
- Removed MLD query traits, facades, storage selectors and debugger support.
  The router loads CH only. The CH partitioner, offline customizer, archive
  views and rejection tests remain.
- [Snapping](../include/engine/geospatial_query.hpp) computes costs once per
  direction in production. The [contractor](../src/contractor/contractor.cpp)
  checks that duration and weight agree. Developer builds support distinct
  metrics with the same rounding logic. Requests that do not need distance
  offsets skip those calculations. Isolated comparisons with the original
  implementation passed 18,324 cases in each build mode. Skipping offsets
  reduced coordinate lookups from 512 to 2 on a synthetic 256-segment geometry.

## Further candidates

1. [ResultT](../include/engine/api/base_result.hpp) has one JSON alternative,
   leaving the string error renderer unreachable. Collapsing the variant
   also requires reconciling the public C++ overloads.
2. [Matrix buckets](../src/engine/routing_algorithms/many_to_many_ch.cpp#L58)
   likewise carry both metrics. Check seed offsets, area approaches, loops
   and ties before merging them.

## Linux comparison before the format switch

The production CH mmap router built with GCC, LTO and Cascade Lake tuning.
The Docker smoke test passed with the existing `995175bdf` preprocessing
tools. The general build passed 86 engine tests and 13 R-tree tests.

On Docker Desktop, one pinned Linux worker ran the original `78f01d880`
router on the original release, then the new router on both layouts.
The test rotated through all six execution orders. Across 21,888 measured
HTTP requests, response hashes matched for Nearest, compact Route, both
smart snaps, order-only and full Trip, guided Route, and Table with and
without distance. Repeated requests used 32 coordinate sets per region.

The table gives medians across six rounds of 128 requests each, mixing
four-stop compact Route, both smart snaps and fixed-endpoint order-only
Trip. Each cell lists the original router, the new router with wide records
and the new router with packed records, in that order.

| Region | CPU ms/request | p95 ms | File-backed PSS MiB |
| --- | --- | --- | --- |
| Ural | 3.84 / 3.87 / 4.01 | 7.68 / 7.89 / 8.13 | 103.0 / 103.2 / 102.6 |
| Auvergne | 2.48 / 2.48 / 2.46 | 5.00 / 4.99 / 4.96 | 105.3 / 105.4 / 105.2 |
| Alps | 1.37 / 1.36 / 1.34 | 3.62 / 3.61 / 3.60 | 131.1 / 132.2 / 131.0 |

Ural had the largest initial difference. A second run alternated wide and
packed data on the same new router for ten rounds of 256 requests per
layout. All 5,120 responses matched across layouts by hash. Median p95
was **7.39 ms wide and 7.42 ms packed**. Both used 3.63 ms of CPU per
request. Median file-backed PSS was 128.3 and 128.1 MiB respectively.

## Final migration

The extractor now writes only 16-byte road records. The partitioner updates
their IDs directly, and the router and packager reject raw indexes. This
saves 164.20 MiB on disk across the three regions. The local measurements
show no consistent latency or memory benefit. The deployment host was
outside this test.

On the Ural graph with a contractor-built RQL index, RQL `9ee191a` rebuilt
against the packed reader returned the same health metadata and bindings
for 160 coordinates as the original RQL binary on the wide layout. A fastest-path solve matched on trace, coordinates,
cost and certificate. Timing and execution statistics varied.

After query cleanup, the Linux build passed 86 engine, 15 focused spatial,
90 library, 53 server, 40 storage and five offline customizer tests. The
storage suite disables its 10 GiB tar test by default. All 39 CLI checks and
six packager tests passed. The CH area report snapped 160 of 160 points over
seven fixtures. The Docker smoke test exercised extraction, partitioning,
contraction and serving. The regional fixtures used the previously verified packed
records. The final router matched baseline response hashes for another
1,536 requests across all three regions. The final RQL build repeated the
160 binding comparisons and solve on the packed Ural fixture. Follow the
[migration instructions](dudelka.md#road-index-format) for new releases.
