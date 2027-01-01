#include "engine/routing_algorithms/many_to_many.hpp"
#include "engine/routing_algorithms/routing_base_ch.hpp"

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <ranges>
#include <tuple>
#include <type_traits>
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
#ifndef DUDELKA_CH_MMAP_ONLY
    EdgeDuration duration;
#endif
    EdgeWeight approach;

    EdgeDuration getDuration() const
    {
#ifdef DUDELKA_CH_MMAP_ONLY
        // The duration-only graph and its snapped endpoints use the same metric.
        return alias_cast<EdgeDuration>(weight);
#else
        return duration;
#endif
    }
};

struct DistanceBucket : Bucket
{
    EdgeDistance distance;
};

template <bool CALCULATE_DISTANCE>
using TableBucket = std::conditional_t<CALCULATE_DISTANCE, DistanceBucket, Bucket>;

// Small duration matrices have few columns per middle node. Keep the
// column-major buckets in place and link matching nodes instead of sorting.
class BucketIndex
{
    using Index = std::uint16_t;
    static constexpr auto End = std::numeric_limits<Index>::max();
    std::vector<Index> m_heads;
    std::vector<Index> m_next;

  public:
    template <typename T> explicit BucketIndex(std::vector<T> &buckets)
    {
        if constexpr (std::is_same_v<T, Bucket>)
        {
            if (buckets.size() <= End)
            {
                m_heads.assign(std::bit_ceil(buckets.size()), End);
                m_next.resize(buckets.size());
                for (auto i = buckets.size(); i > 0; --i)
                {
                    const auto slot = buckets[i - 1].middle_node & (m_heads.size() - 1);
                    m_next[i - 1] = std::exchange(m_heads[slot], static_cast<Index>(i - 1));
                }
                return;
            }
        }
        std::ranges::sort(buckets,
                          [](const auto &a, const auto &b)
                          {
                              return std::tie(a.middle_node, a.column_index) <
                                     std::tie(b.middle_node, b.column_index);
                          });
    }

    template <typename T, typename Callback>
    void visit(const std::vector<T> &buckets, NodeID node, Callback apply) const
    {
        if constexpr (std::is_same_v<T, Bucket>)
        {
            if (!m_heads.empty())
            {
                for (auto i = m_heads[node & (m_heads.size() - 1)]; i != End; i = m_next[i])
                    if (buckets[i].middle_node == node)
                        apply(buckets[i]);
                return;
            }
        }
        for (const auto &bucket :
             std::ranges::equal_range(buckets, node, std::ranges::less{}, &Bucket::middle_node))
            apply(bucket);
    }
};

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
        const auto duration = data.GetDuration();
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
        const auto to_duration = heap_node.data.duration + data.GetDuration();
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
    const BucketIndex &index,
    std::vector<EdgeWeight> &row_weights,
    std::vector<EdgeDuration> &durations_table,
    std::vector<EdgeDistance> &distances_table)
{
    const auto &heap_node = query_heap.DeleteMinGetHeapNode();
    const auto storage_index = query_heap.getStorageIndex(heap_node);

    const auto update = [&](const auto &bucket)
    {
        const auto entry = row_offset + bucket.column_index;
        auto &current_weight = row_weights[bucket.column_index];
        auto &current_duration = durations_table[entry];
        auto new_weight = heap_node.weight + bucket.weight;
        const auto new_duration = heap_node.data.duration + bucket.getDuration();

        // A downstream source on the same edge-based node needs a loop. Subtract the
        // walks into open areas to test the graph weight independently of those walks.
        const auto approach = heap_node.data.approach + bucket.approach;
        if (new_weight - approach < EdgeWeight{0})
        {
            const auto loop = getLoopMetrics<CALCULATE_DISTANCE>(facade, heap_node.node);
            if (loop.weight == INVALID_EDGE_WEIGHT)
                return;
            new_weight += loop.weight;
            if (new_weight - approach < EdgeWeight{0})
                return;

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
    };
    index.visit(search_space_with_buckets, heap_node.node, update);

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
#ifndef DUDELKA_CH_MMAP_ONLY
                        heap_node.data.duration,
#endif
                        heap_node.data.approach};
    BOOST_ASSERT(heap_node.data.duration == bucket.getDuration());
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
            TableHeap &query_heap,
            const EdgeDuration duration_limit = MAXIMAL_EDGE_DURATION)
{
    const auto number_of_targets = target_indices.size();
    const auto number_of_entries = source_indices.size() * number_of_targets;

    std::vector<EdgeDuration> durations_table(number_of_entries, MAXIMAL_EDGE_DURATION);
    std::vector<EdgeDistance> distances_table(CALCULATE_DISTANCE ? number_of_entries : 0,
                                              MAXIMAL_EDGE_DISTANCE);
    std::vector<TableBucket<CALCULATE_DISTANCE>> search_space_with_buckets;

    // Production weights equal durations. Target seeds are nonnegative, but
    // the reverse search must allow for the most negative source offset.
    auto forward_limit = INVALID_EDGE_WEIGHT;
    auto reverse_limit = INVALID_EDGE_WEIGHT;
#ifdef DUDELKA_CH_MMAP_ONLY
    if (duration_limit != MAXIMAL_EDGE_DURATION)
    {
        auto min_source = EdgeWeight{0};
        for (const auto index : source_indices)
        {
            for (const auto &source : candidates_list[index])
            {
                if (source.IsValidForwardSource())
                    min_source = std::min(min_source, source.GetForwardWeightAsSource());
                if (source.IsValidReverseSource())
                    min_source = std::min(min_source, source.GetReverseWeightAsSource());
            }
        }
        forward_limit = alias_cast<EdgeWeight>(duration_limit);
        const auto limit =
            from_alias<std::int64_t>(forward_limit) - from_alias<std::int64_t>(min_source);
        if (limit < from_alias<std::int64_t>(INVALID_EDGE_WEIGHT))
            reverse_limit = to_alias<EdgeWeight>(limit);
    }
#else
    (void)duration_limit;
#endif

    // Populate buckets with paths from all accessible nodes to destinations via backward searches.
    for (unsigned column_index = 0; column_index < number_of_targets; ++column_index)
    {
        query_heap.Clear();
        if constexpr (CALCULATE_DISTANCE)
            query_heap.distances.clear();
        insertTargetInHeap<CALCULATE_DISTANCE>(query_heap,
                                               candidates_list[target_indices[column_index]]);
        while (!query_heap.Empty() && query_heap.MinKey() <= reverse_limit)
        {
            backwardRoutingStep<CALCULATE_DISTANCE>(
                facade, column_index, query_heap, search_space_with_buckets);
        }
    }

    const BucketIndex index(search_space_with_buckets);

    // Only the active source needs weights to compare paths to each target.
    std::vector<EdgeWeight> row_weights;
    for (std::size_t row_index = 0; row_index < source_indices.size(); ++row_index)
    {
        row_weights.assign(number_of_targets, INVALID_EDGE_WEIGHT);
        query_heap.Clear();
        if constexpr (CALCULATE_DISTANCE)
            query_heap.distances.clear();
        insertSourceInHeap<CALCULATE_DISTANCE>(query_heap,
                                               candidates_list[source_indices[row_index]]);
        const auto row_offset = row_index * number_of_targets;
        while (!query_heap.Empty() && query_heap.MinKey() <= forward_limit)
        {
            forwardRoutingStep<CALCULATE_DISTANCE>(facade,
                                                   row_offset,
                                                   query_heap,
                                                   search_space_with_buckets,
                                                   index,
                                                   row_weights,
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
                 const bool calculate_distance,
                 const EdgeDuration duration_limit)
{
    static thread_local ch::TableHeap heap(facade.GetNumberOfNodes());
    if (calculate_distance)
        return ch::searchTable<true>(facade, candidates_list, source_indices, target_indices, heap);

    return ch::searchTable<false>(
        facade, candidates_list, source_indices, target_indices, heap, duration_limit);
}

} // namespace osrm::engine::routing_algorithms
