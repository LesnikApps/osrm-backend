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

## Verification

The smoke script builds a small walking graph, checks the real HTTP contract
and confirms that the runtime image does not ship preprocessing binaries.
Use the preserved upstream test suite when changing core algorithms, and test
actual regional graphs on Linux before deployment. The tools/runtime images
are built from the same source, not copied from the old v26.11.0 registry tag.
