#ifndef SEARCH_ENGINE_DATA_HPP
#define SEARCH_ENGINE_DATA_HPP

#include "engine/algorithm.hpp"
#include "engine/concepts.hpp"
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

template <routing_algorithms::RoutingAlgorithm Algorithm> struct SearchEngineData
{
};

struct HeapData
{
    NodeID parent;
    /* explicit */ HeapData(NodeID p) : parent(p) {}
};

struct ManyToManyHeapData : HeapData
{
    EdgeDuration duration;
    EdgeDistance distance;
    // How much of the weight is the walk into an open area rather than travel through the
    // graph (PhantomNode::approach_weight). Set by the seed and carried unchanged as the
    // search relaxes, because a walk to where the graph starts is not made up by
    // travelling along it.
    //
    // It has to be separable. A source and a target on one edge-based node with the target
    // the earlier of the two need a loop, and the graph part of the weight going negative
    // is what says so. A walk charged at both ends lifts the sum back above zero and hides
    // it, and the cell then comes out short by the stretch in between.
    EdgeWeight approach;
    ManyToManyHeapData(NodeID p,
                       EdgeDuration duration,
                       EdgeDistance distance,
                       EdgeWeight approach = EdgeWeight{0})
        : HeapData(p), duration(duration), distance(distance), approach(approach)
    {
    }
};

template <> struct SearchEngineData<routing_algorithms::ch::Algorithm>
{
    using QueryHeap = util::
        QueryHeap<NodeID, NodeID, EdgeWeight, HeapData, util::UnorderedMapStorage<NodeID, int>>;

    using ManyToManyQueryHeap = util::QueryHeap<NodeID,
                                                NodeID,
                                                EdgeWeight,
                                                ManyToManyHeapData,
                                                util::UnorderedMapStorage<NodeID, int>>;

    using SearchEngineHeapPtr = std::unique_ptr<QueryHeap>;

    using ManyToManyHeapPtr = std::unique_ptr<ManyToManyQueryHeap>;

    static thread_local SearchEngineHeapPtr forward_heap_1;
    static thread_local SearchEngineHeapPtr reverse_heap_1;
    static thread_local ManyToManyHeapPtr many_to_many_heap;

    void InitializeOrClearFirstThreadLocalStorage(unsigned number_of_nodes);

    void InitializeOrClearManyToManyThreadLocalStorage(unsigned number_of_nodes);
};

} // namespace osrm::engine

#endif // SEARCH_ENGINE_DATA_HPP
