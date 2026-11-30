#include "engine/routing_algorithms/many_to_many.hpp"
#include "engine/routing_algorithms/routing_base_ch.hpp"

#include <algorithm>
#include <cstddef>
#include <ranges>
#include <tuple>
#include <utility>
#include <vector>

#include <boost/assert.hpp>

namespace osrm::engine::routing_algorithms
{
namespace ch
{
namespace
{
struct DurationData
{
    EdgeDuration duration;
    // The walk into an open area is carried unchanged from PhantomNode::approach_weight.
    EdgeWeight approach;
};

struct DistanceData : DurationData
{
    EdgeDistance distance;

    DistanceData(NodeID, EdgeDuration duration, EdgeDistance distance, EdgeWeight approach)
        : DurationData{duration, approach}, distance(distance)
    {
    }
};

using DurationHeap =
    util::QueryHeap<NodeID, NodeID, EdgeWeight, DurationData, util::FlatMapStorage<NodeID, int>>;

struct TableHeap : DurationHeap
{
    using DurationHeap::DurationHeap;
    using DurationHeap::Insert;

    void Insert(NodeID node, EdgeWeight weight, const DistanceData &data)
    {
        DurationHeap::Insert(node, weight, data);
        distances.push_back(data.distance);
    }

    // Indexed by insertion order, regardless of the order in which the heap settles nodes.
    std::vector<EdgeDistance> distances;
};

struct Bucket
{
    NodeID middle_node;
    unsigned column_index;
    EdgeWeight weight;
    EdgeDuration duration;
    EdgeWeight approach;
};

struct DistanceBucket : Bucket
{
    EdgeDistance distance;
};

template <bool CALCULATE_DISTANCE>
using TableBucket = std::conditional_t<CALCULATE_DISTANCE, DistanceBucket, Bucket>;

struct LoopMetrics
{
    EdgeWeight weight = INVALID_EDGE_WEIGHT;
    EdgeDuration duration = INVALID_EDGE_DURATION;
    EdgeID duration_edge = SPECIAL_EDGEID;
};

template <bool CALCULATE_DISTANCE>
LoopMetrics getLoopMetrics(const CHGraphFacade &facade, NodeID node)
{
    LoopMetrics loop;
    for (const auto edge : facade.GetAdjacentEdgeRange(node))
    {
        if (facade.GetTarget(edge) != node)
            continue;

        const auto &data = facade.GetEdgeData(edge);
        if (!data.forward)
            continue;

        loop.weight = std::min(loop.weight, data.weight);
        const auto duration = to_alias<EdgeDuration>(data.duration);
        if (duration < loop.duration)
        {
            loop.duration = duration;
            if constexpr (CALCULATE_DISTANCE)
                loop.duration_edge = edge;
        }
    }
    return loop;
}

template <bool DIRECTION, bool CALCULATE_DISTANCE>
void relaxOutgoingEdges(const CHGraphFacade &facade,
                        const TableHeap::HeapNode heap_node,
                        const std::size_t storage_index,
                        TableHeap &query_heap)
{
    if (stallAtNode<DIRECTION>(facade, heap_node, query_heap))
        return;

    for (const auto edge : facade.GetAdjacentEdgeRange(heap_node.node))
    {
        const auto &data = facade.GetEdgeData(edge);
        if (!(DIRECTION == FORWARD_DIRECTION ? data.forward : data.backward))
            continue;

        const NodeID to = facade.GetTarget(edge);
        BOOST_ASSERT_MSG(data.weight > EdgeWeight{0}, "edge_weight invalid");
        const auto to_weight = heap_node.weight + data.weight;
        const auto to_duration = heap_node.data.duration + to_alias<EdgeDuration>(data.duration);
        auto *next = query_heap.GetHeapNodeIfWasInserted(to);
        if (next && std::tie(next->weight, next->data.duration) <= std::tie(to_weight, to_duration))
            continue;

        const DurationData next_data{to_duration, heap_node.data.approach};
        if (next)
        {
            if constexpr (CALCULATE_DISTANCE)
                query_heap.distances[query_heap.getStorageIndex(*next)] =
                    query_heap.distances[storage_index] + data.distance;
            next->data = next_data;
            next->weight = to_weight;
            query_heap.DecreaseKey(*next);
        }
        else
        {
            if constexpr (CALCULATE_DISTANCE)
                query_heap.distances.push_back(query_heap.distances[storage_index] + data.distance);
            query_heap.Insert(to, to_weight, next_data);
        }
    }
}

template <bool CALCULATE_DISTANCE>
void forwardRoutingStep(
    const CHGraphFacade &facade,
    const std::size_t row_offset,
    TableHeap &query_heap,
    const std::vector<TableBucket<CALCULATE_DISTANCE>> &search_space_with_buckets,
    std::vector<EdgeWeight> &weights_table,
    std::vector<EdgeDuration> &durations_table,
    std::vector<EdgeDistance> &distances_table)
{
    const auto &heap_node = query_heap.DeleteMinGetHeapNode();
    const auto storage_index = query_heap.getStorageIndex(heap_node);

    const auto buckets = std::ranges::equal_range(
        search_space_with_buckets, heap_node.node, std::ranges::less{}, &Bucket::middle_node);
    for (const auto &bucket : buckets)
    {
        const auto entry = row_offset + bucket.column_index;
        auto &current_weight = weights_table[entry];
        auto &current_duration = durations_table[entry];
        auto new_weight = heap_node.weight + bucket.weight;
        const auto new_duration = heap_node.data.duration + bucket.duration;

        // A downstream source on the same edge-based node needs a loop. Subtract the
        // walks into open areas to test the graph weight independently of those walks.
        const auto approach = heap_node.data.approach + bucket.approach;
        if (new_weight - approach < EdgeWeight{0})
        {
            const auto loop = getLoopMetrics<CALCULATE_DISTANCE>(facade, heap_node.node);
            if (loop.weight == INVALID_EDGE_WEIGHT)
                continue;
            new_weight += loop.weight;
            if (new_weight - approach < EdgeWeight{0})
                continue;

            current_weight = std::min(current_weight, new_weight);
            current_duration = std::min(current_duration, new_duration + loop.duration);
            if constexpr (CALCULATE_DISTANCE)
            {
                const auto loop_distance = loop.duration_edge == SPECIAL_EDGEID
                                               ? MAXIMAL_EDGE_DISTANCE
                                               : facade.GetEdgeData(loop.duration_edge).distance;
                auto &current_distance = distances_table[entry];
                current_distance =
                    std::min(current_distance,
                             query_heap.distances[storage_index] + bucket.distance + loop_distance);
            }
        }
        else if (std::tie(new_weight, new_duration) < std::tie(current_weight, current_duration))
        {
            current_weight = new_weight;
            current_duration = new_duration;
            if constexpr (CALCULATE_DISTANCE)
                distances_table[entry] = query_heap.distances[storage_index] + bucket.distance;
        }
    }

    relaxOutgoingEdges<FORWARD_DIRECTION, CALCULATE_DISTANCE>(
        facade, heap_node, storage_index, query_heap);
}

template <bool CALCULATE_DISTANCE>
void backwardRoutingStep(const CHGraphFacade &facade,
                         const unsigned column_index,
                         TableHeap &query_heap,
                         std::vector<TableBucket<CALCULATE_DISTANCE>> &search_space_with_buckets)
{
    const auto &heap_node = query_heap.DeleteMinGetHeapNode();
    const auto storage_index = query_heap.getStorageIndex(heap_node);

    const Bucket bucket{heap_node.node,
                        column_index,
                        heap_node.weight,
                        heap_node.data.duration,
                        heap_node.data.approach};
    if constexpr (CALCULATE_DISTANCE)
        search_space_with_buckets.emplace_back(bucket, query_heap.distances[storage_index]);
    else
        search_space_with_buckets.push_back(bucket);

    relaxOutgoingEdges<REVERSE_DIRECTION, CALCULATE_DISTANCE>(
        facade, heap_node, storage_index, query_heap);
}

template <bool CALCULATE_DISTANCE>
std::pair<std::vector<EdgeDuration>, std::vector<EdgeDistance>>
searchTable(const CHGraphFacade &facade,
            const std::vector<PhantomNodeCandidates> &candidates_list,
            const std::vector<std::size_t> &source_indices,
            const std::vector<std::size_t> &target_indices,
            TableHeap &query_heap)
{
    const auto number_of_targets = target_indices.size();
    const auto number_of_entries = source_indices.size() * number_of_targets;

    std::vector<EdgeWeight> weights_table(number_of_entries, INVALID_EDGE_WEIGHT);
    std::vector<EdgeDuration> durations_table(number_of_entries, MAXIMAL_EDGE_DURATION);
    std::vector<EdgeDistance> distances_table(CALCULATE_DISTANCE ? number_of_entries : 0,
                                              MAXIMAL_EDGE_DISTANCE);
    std::vector<TableBucket<CALCULATE_DISTANCE>> search_space_with_buckets;

    // Populate buckets with paths from all accessible nodes to destinations via backward searches.
    for (unsigned column_index = 0; column_index < number_of_targets; ++column_index)
    {
        query_heap.Clear();
        if constexpr (CALCULATE_DISTANCE)
            query_heap.distances.clear();
        insertTargetInHeap<CALCULATE_DISTANCE>(query_heap,
                                               candidates_list[target_indices[column_index]]);
        while (!query_heap.Empty())
        {
            backwardRoutingStep<CALCULATE_DISTANCE>(
                facade, column_index, query_heap, search_space_with_buckets);
        }
    }

    std::ranges::sort(search_space_with_buckets,
                      [](const auto &a, const auto &b)
                      {
                          return std::tie(a.middle_node, a.column_index) <
                                 std::tie(b.middle_node, b.column_index);
                      });

    for (std::size_t row_index = 0; row_index < source_indices.size(); ++row_index)
    {
        query_heap.Clear();
        if constexpr (CALCULATE_DISTANCE)
            query_heap.distances.clear();
        insertSourceInHeap<CALCULATE_DISTANCE>(query_heap,
                                               candidates_list[source_indices[row_index]]);
        const auto row_offset = row_index * number_of_targets;
        while (!query_heap.Empty())
        {
            forwardRoutingStep<CALCULATE_DISTANCE>(facade,
                                                   row_offset,
                                                   query_heap,
                                                   search_space_with_buckets,
                                                   weights_table,
                                                   durations_table,
                                                   distances_table);
        }
    }

    return {std::move(durations_table), std::move(distances_table)};
}
} // namespace
} // namespace ch

std::pair<std::vector<EdgeDuration>, std::vector<EdgeDistance>>
manyToManySearch(const CHGraphFacade &facade,
                 const std::vector<PhantomNodeCandidates> &candidates_list,
                 const std::vector<std::size_t> &source_indices,
                 const std::vector<std::size_t> &target_indices,
                 const bool calculate_distance)
{
    static thread_local ch::TableHeap heap(facade.GetNumberOfNodes());
    if (calculate_distance)
        return ch::searchTable<true>(facade, candidates_list, source_indices, target_indices, heap);

    return ch::searchTable<false>(facade, candidates_list, source_indices, target_indices, heap);
}

} // namespace osrm::engine::routing_algorithms
