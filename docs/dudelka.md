# Dudelka specialization

Upstream baseline: `8a8f4d6dea9f985a7932ca33e39fee51bd965317` (master,
2026-11-27). Do not revert the new compact graph/turn/segment storage to the
November release format. Rebuild both regional graphs from source using a
matched tools and runtime image.

Production: Linux 5.15, KVM, two Cascade Lake vCPUs, 3.82 GiB RAM,
2 GiB swap, 4096-byte pages, 64-byte cache lines. CH and mmap with one worker
per region; no CPU affinity. Optimize file-backed working set, not only the
binary or image size.

## Phase 1: repository and distribution cleanup

Removed native Node.js/Python bindings, their tests and distribution automation,
and the duplicate Dockerfile. The JS HTTP integration harness and C++ tests
stay. The tools image builds and ships only extract, contract, partition and
routed; the runtime ships routed only. Partition is deliberately retained:
upstream documents optional partition-based CH node reordering for cache
locality. This is not an instruction to enable it in production without testing.
Upstream regression profiles remain in source for testing but only foot.lua
and shared helpers are shipped by the tools image.

No change to graph serialization, pedestrian semantics or routing algorithm
is made in this phase.

## Phase 2: engine dependency cleanup

Match and Tile HTTP/C++ services, parsers and dedicated routing implementations
are removed. Alternative route searches are removed; `alternatives=false` and
`alternatives=0` remain accepted, positive requests return `NotImplemented`.
CH shortest-path and matrix searches are unchanged. Unused CH secondary and tertiary heaps and Map Matching heaps are removed.

Keep Route, Nearest, Table, Trip, JSON, geometry, hints, distance annotations,
R-tree, access rules, Lua preprocessing and intersection bearings (the Rust
navigation-stress implementation reads step intersections).

All builds now instantiate CH only with direct read-only mmap, defaulting to one
worker per region. MLD query code, alternate memory allocators, shared memory
monitoring and osrm-customize/osrm-datastore sources and build targets are
removed. Legacy startup flags are retained only for explicit rejection.
The CH loader ignores unused MLD/partition shards and validates connectivity
checksums against guidance before mapping. JSON is the only response format.

Partitioner remains available for optional locality improvements; its
partition and cell-storage structures (including the metric helper needed by
cell-storage tests) are retained. The compact query format and CH algorithms
are unchanged. The C++ and Cucumber suites now target CH/mmap; obsolete
MLD-only tests are removed. No memory savings are claimed for removing code
that was already excluded from production builds.

## Verification

The smoke script builds a small walking graph, checks the real HTTP contract
and confirms that the runtime image does not ship preprocessing binaries.
Use the preserved upstream test suite when changing core algorithms, and test
actual regional graphs on Linux before deployment. The tools/runtime images
are built from the same source, not copied from the old v26.11.0 registry tag.
