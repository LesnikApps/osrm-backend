#ifndef SEARCH_ENGINE_DATA_HPP
#define SEARCH_ENGINE_DATA_HPP

#include "engine/algorithm.hpp"
#include "engine/concepts.hpp"
#include "util/browse_resistant_cache.hpp"
#include "util/query_heap.hpp"
#include "util/typedefs.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace osrm::engine
{

// Algorithm-dependent heaps
// - CH algorithms use CH heaps
// - MLD algorithms use MLD heaps

template <routing_algorithms::RoutingAlgorithm Algorithm> struct SearchEngineData
{
};

struct HeapData
{
    NodeID parent;
    /* explicit */ HeapData(NodeID p) : parent(p) {}
};

template <> struct SearchEngineData<routing_algorithms::ch::Algorithm>
{
    using QueryHeap =
        util::QueryHeap<NodeID, NodeID, EdgeWeight, HeapData, util::FlatMapStorage<NodeID, int>>;

    using SearchEngineHeapPtr = std::unique_ptr<QueryHeap>;

    static thread_local SearchEngineHeapPtr forward_heap_1;
    static thread_local SearchEngineHeapPtr reverse_heap_1;

    void InitializeOrClearFirstThreadLocalStorage(unsigned number_of_nodes);
};

struct MultiLayerDijkstraHeapData
{
    NodeID parent;
    bool from_clique_arc;
    MultiLayerDijkstraHeapData(NodeID p) : parent(p), from_clique_arc(false) {}
    MultiLayerDijkstraHeapData(NodeID p, bool from) : parent(p), from_clique_arc(from) {}
};

struct MapMatchingMultiLayerDijkstraHeapData
{
    NodeID parent;
    bool from_clique_arc;
    EdgeDistance distance = {0};
    MapMatchingMultiLayerDijkstraHeapData(NodeID p) : parent(p), from_clique_arc(false) {}
    MapMatchingMultiLayerDijkstraHeapData(NodeID p, bool from) : parent(p), from_clique_arc(from) {}
    MapMatchingMultiLayerDijkstraHeapData(NodeID p, bool from, EdgeDistance d)
        : parent(p), from_clique_arc(from), distance(d)
    {
    }
};

struct ManyToManyMultiLayerDijkstraHeapData : MultiLayerDijkstraHeapData
{
    EdgeDuration duration;
    EdgeDistance distance;
    //! The walk into an open area, carried unchanged from PhantomNode::approach_weight.
    EdgeWeight approach;
    ManyToManyMultiLayerDijkstraHeapData(NodeID p,
                                         EdgeDuration duration,
                                         EdgeDistance distance,
                                         EdgeWeight approach = EdgeWeight{0})
        : MultiLayerDijkstraHeapData(p), duration(duration), distance(distance), approach(approach)
    {
    }
    ManyToManyMultiLayerDijkstraHeapData(NodeID p,
                                         bool from,
                                         EdgeDuration duration,
                                         EdgeDistance distance,
                                         EdgeWeight approach = EdgeWeight{0})
        : MultiLayerDijkstraHeapData(p, from), duration(duration), distance(distance),
          approach(approach)
    {
    }
};

struct MLDUnpackingCacheKey
{
    NodeID source;
    NodeID target;
    LevelID level;
    CellID cell_id;
    std::uint64_t facade_id;

    bool operator==(const MLDUnpackingCacheKey &) const = default;
};

struct MLDUnpackingCacheKeyHash
{
    size_t operator()(const MLDUnpackingCacheKey &k) const
    {
        auto h = std::hash<NodeID>{}(k.source);
        h ^= std::hash<NodeID>{}(k.target) + 0x9e3779b9 + (h << 6) + (h >> 2);
        h ^= std::hash<LevelID>{}(k.level) + 0x9e3779b9 + (h << 6) + (h >> 2);
        h ^= std::hash<CellID>{}(k.cell_id) + 0x9e3779b9 + (h << 6) + (h >> 2);
        h ^= std::hash<std::uint64_t>{}(k.facade_id) + 0x9e3779b9 + (h << 6) + (h >> 2);
        return h;
    }
};

struct MLDUnpackingCacheValue
{
    std::vector<NodeID> nodes;
    std::vector<EdgeID> edges;
};

struct MLDUnpackingCacheCostFn
{
    size_t operator()(const MLDUnpackingCacheValue &v) const
    {
        return sizeof(MLDUnpackingCacheKey) + sizeof(MLDUnpackingCacheValue) +
               v.nodes.capacity() * sizeof(NodeID) + v.edges.capacity() * sizeof(EdgeID) +
               kPerEntryOverhead;
    }

    static constexpr size_t kPerEntryOverhead = 96;
};

using MLDUnpackingCache = util::BrowseResistantCache<MLDUnpackingCacheKey,
                                                     MLDUnpackingCacheValue,
                                                     MLDUnpackingCacheCostFn,
                                                     MLDUnpackingCacheKeyHash>;

template <> struct SearchEngineData<routing_algorithms::mld::Algorithm>
{
    using IndexStorage =
        util::TwoLevelStorage<NodeID, int, util::UnorderedMapStorage, util::CompactArrayStorage>;
    using QueryHeap =
        util::QueryHeap<NodeID, NodeID, EdgeWeight, MultiLayerDijkstraHeapData, IndexStorage>;

    using ManyToManyQueryHeap = util::
        QueryHeap<NodeID, NodeID, EdgeWeight, ManyToManyMultiLayerDijkstraHeapData, IndexStorage>;
    using MapMatchingQueryHeap = util::
        QueryHeap<NodeID, NodeID, EdgeWeight, MapMatchingMultiLayerDijkstraHeapData, IndexStorage>;

    using SearchEngineHeapPtr = std::unique_ptr<QueryHeap>;
    using ManyToManyHeapPtr = std::unique_ptr<ManyToManyQueryHeap>;
    using UnpackingCachePtr = std::unique_ptr<MLDUnpackingCache>;

    static thread_local SearchEngineHeapPtr forward_heap_1;
    static thread_local SearchEngineHeapPtr reverse_heap_1;

    static thread_local ManyToManyHeapPtr many_to_many_heap;
    static thread_local UnpackingCachePtr unpacking_cache;
    static thread_local unsigned unpacking_cache_node_count;
    static thread_local unsigned unpacking_cache_edge_count;

    void InitializeOrClearFirstThreadLocalStorage(unsigned number_of_nodes,
                                                  unsigned number_of_boundary_nodes);
    void InitializeOrClearManyToManyThreadLocalStorage(unsigned number_of_nodes,
                                                       unsigned number_of_boundary_nodes);

    void InitializeUnpackingCache(unsigned number_of_nodes, unsigned number_of_edges);
};
} // namespace osrm::engine

#endif // SEARCH_ENGINE_DATA_HPP
