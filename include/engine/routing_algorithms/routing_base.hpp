#ifndef OSRM_ENGINE_ROUTING_BASE_HPP
#define OSRM_ENGINE_ROUTING_BASE_HPP

#include "guidance/turn_bearing.hpp"
#include "guidance/turn_instruction.hpp"

#include "engine/algorithm.hpp"
#include "engine/datafacade.hpp"
#include "engine/internal_route_result.hpp"
#include "engine/packed_route_result.hpp"
#include "engine/phantom_node.hpp"
#include "engine/search_engine_data.hpp"

#include "util/coordinate_calculation.hpp"
#include "util/typedefs.hpp"

#include <boost/assert.hpp>

#include <cstddef>

#include <algorithm>
#include <iterator>
#include <numeric>
#include <stack>
#include <vector>

namespace osrm::engine::routing_algorithms
{

namespace details
{
template <typename Heap>
void insertSourceInForwardHeap(Heap &forward_heap, const PhantomNode &source)
{
    if (source.IsValidForwardSource())
    {
        forward_heap.Insert(source.forward_segment_id.id,
                            source.GetForwardWeightAsSource(),
                            source.forward_segment_id.id);
    }

    if (source.IsValidReverseSource())
    {
        forward_heap.Insert(source.reverse_segment_id.id,
                            source.GetReverseWeightAsSource(),
                            source.reverse_segment_id.id);
    }
}

template <typename Heap>
void insertTargetInReverseHeap(Heap &reverse_heap, const PhantomNode &target)
{
    if (target.IsValidForwardTarget())
    {
        reverse_heap.Insert(target.forward_segment_id.id,
                            target.GetForwardWeightAsTarget(),
                            target.forward_segment_id.id);
    }

    if (target.IsValidReverseTarget())
    {
        reverse_heap.Insert(target.reverse_segment_id.id,
                            target.GetReverseWeightAsTarget(),
                            target.reverse_segment_id.id);
    }
}
} // namespace details
static constexpr bool FORWARD_DIRECTION = true;
static constexpr bool REVERSE_DIRECTION = false;

// Identify nodes in the forward(reverse) search direction that will require step forcing
// e.g. if source and destination nodes are on the same segment.
std::vector<NodeID> getForwardForceNodes(const PhantomEndpointCandidates &candidates);
std::vector<NodeID> getForwardForceNodes(const PhantomCandidatesToTarget &candidates);
std::vector<NodeID> getBackwardForceNodes(const PhantomEndpointCandidates &candidates);
std::vector<NodeID> getBackwardForceNodes(const PhantomCandidatesToTarget &candidates);

// Both lists at once, for a search that seeds both directions of every target into one
// heap.  A source and a target on one edge-based node with the source the further along
// need a loop, and the direct and alternative searches told them apart at the seed by the
// sign of the weight alone: the graph part of a source's key is negative, a target's
// positive, and their sum is negative exactly when the target sits before the source.
// That holds only while a phantom's weight is nothing but its share of the node; a
// phantom carrying a cost of its own at either end, as one snapped into an open area
// is about to, lifts the sum above zero and the seed is taken for a path.  Naming the
// nodes is what the via search has always done, and costs nothing.
std::vector<NodeID> getForceStepNodes(const PhantomEndpointCandidates &candidates);

// Find the specific phantom node endpoints for a given path from a list of candidates.
PhantomEndpoints
endpointsFromCandidates(const PhantomEndpointCandidates &candidates, NodeID source, NodeID target);

template <typename HeapNodeT>
inline bool shouldForceStep(const std::vector<NodeID> &force_nodes,
                            const HeapNodeT &forward_heap_node,
                            const HeapNodeT &reverse_heap_node)
{
    // routing steps are forced when the node is a source of both forward and reverse search heaps.
    return forward_heap_node.data.parent == forward_heap_node.node &&
           reverse_heap_node.data.parent == reverse_heap_node.node &&
           std::find(force_nodes.begin(), force_nodes.end(), forward_heap_node.node) !=
               force_nodes.end();
}

template <typename Heap>
void insertNodesInHeaps(Heap &forward_heap, Heap &reverse_heap, const PhantomEndpoints &endpoints)
{
    details::insertSourceInForwardHeap(forward_heap, endpoints.source_phantom);
    details::insertTargetInReverseHeap(reverse_heap, endpoints.target_phantom);
}

template <typename Heap>
void insertNodesInHeaps(Heap &forward_heap,
                        Heap &reverse_heap,
                        const PhantomEndpointCandidates &endpoint_candidates)
{
    for (const auto &source : endpoint_candidates.source_phantoms)
    {
        details::insertSourceInForwardHeap(forward_heap, source);
    }

    for (const auto &target : endpoint_candidates.target_phantoms)
    {
        details::insertTargetInReverseHeap(reverse_heap, target);
    }
}

template <bool CALCULATE_DISTANCE, typename Heap>
void insertManyToManyPhantom(Heap &heap,
                             NodeID node,
                             EdgeWeight weight,
                             EdgeDuration duration,
                             const PhantomNode &phantom,
                             EdgeDistance (PhantomNode::*get_distance)() const)
{
    if constexpr (CALCULATE_DISTANCE)
        heap.Insert(
            node, weight, {node, duration, (phantom.*get_distance)(), phantom.approach_weight});
    else
        heap.Insert(node, weight, {duration, phantom.approach_weight});
}

template <bool CALCULATE_DISTANCE = true, typename ManyToManyQueryHeap>
void insertSourceInHeap(ManyToManyQueryHeap &heap, const PhantomNodeCandidates &source_candidates)
{
    for (const auto &phantom_node : source_candidates)
    {
        if (phantom_node.IsValidForwardSource())
        {
            insertManyToManyPhantom<CALCULATE_DISTANCE>(heap,
                                                        phantom_node.forward_segment_id.id,
                                                        phantom_node.GetForwardWeightAsSource(),
                                                        phantom_node.GetForwardDurationAsSource(),
                                                        phantom_node,
                                                        &PhantomNode::GetForwardDistanceAsSource);
        }
        if (phantom_node.IsValidReverseSource())
        {
            insertManyToManyPhantom<CALCULATE_DISTANCE>(heap,
                                                        phantom_node.reverse_segment_id.id,
                                                        phantom_node.GetReverseWeightAsSource(),
                                                        phantom_node.GetReverseDurationAsSource(),
                                                        phantom_node,
                                                        &PhantomNode::GetReverseDistanceAsSource);
        }
    }
}

template <bool CALCULATE_DISTANCE = true, typename ManyToManyQueryHeap>
void insertTargetInHeap(ManyToManyQueryHeap &heap, const PhantomNodeCandidates &target_candidates)
{
    for (const auto &phantom_node : target_candidates)
    {
        if (phantom_node.IsValidForwardTarget())
        {
            insertManyToManyPhantom<CALCULATE_DISTANCE>(heap,
                                                        phantom_node.forward_segment_id.id,
                                                        phantom_node.GetForwardWeightAsTarget(),
                                                        phantom_node.GetForwardDurationAsTarget(),
                                                        phantom_node,
                                                        &PhantomNode::GetForwardDistanceAsTarget);
        }
        if (phantom_node.IsValidReverseTarget())
        {
            insertManyToManyPhantom<CALCULATE_DISTANCE>(heap,
                                                        phantom_node.reverse_segment_id.id,
                                                        phantom_node.GetReverseWeightAsTarget(),
                                                        phantom_node.GetReverseDurationAsTarget(),
                                                        phantom_node,
                                                        &PhantomNode::GetReverseDistanceAsTarget);
        }
    }
}

inline std::size_t phantomSegmentIndex(std::size_t count, const PhantomNode &phantom, bool reverse)
{
    const auto position = static_cast<std::size_t>(phantom.fwd_segment_position);
    return reverse ? count - position - 1 : position;
}

template <typename FacadeT>
void annotatePath(const FacadeT &facade,
                  const PhantomEndpoints &endpoints,
                  const std::vector<NodeID> &unpacked_nodes,
                  const std::vector<EdgeID> &unpacked_edges,
                  std::vector<PathData> &unpacked_path)
{
    BOOST_ASSERT(!unpacked_nodes.empty());
    BOOST_ASSERT(unpacked_nodes.size() == unpacked_edges.size() + 1);

    const auto source_node_id = unpacked_nodes.front();
    const auto target_node_id = unpacked_nodes.back();
    const bool start_traversed_in_reverse =
        endpoints.source_phantom.forward_segment_id.id != source_node_id;
    const bool target_traversed_in_reverse =
        endpoints.target_phantom.forward_segment_id.id != target_node_id;

    BOOST_ASSERT(endpoints.source_phantom.forward_segment_id.id == source_node_id ||
                 endpoints.source_phantom.reverse_segment_id.id == source_node_id);
    BOOST_ASSERT(endpoints.target_phantom.forward_segment_id.id == target_node_id ||
                 endpoints.target_phantom.reverse_segment_id.id == target_node_id);

    // Segment ranges borrow the mapped geometry. Decode only entries on the route.
    const auto append_geometry = [&](GeometryID geometry, NodeID node_id, auto indices)
    {
        const auto append = [&](const auto &nodes,
                                const auto &weights,
                                const auto &durations,
                                const auto &datasources)
        {
            BOOST_ASSERT(weights.size() + 1 == nodes.size());
            BOOST_ASSERT(durations.size() == weights.size());
            BOOST_ASSERT(datasources.size() == weights.size());
            const auto [start, end] = indices(weights.size());
            const bool forward = start < end;
            for (auto i = start; i != end; forward ? ++i : --i)
            {
                BOOST_ASSERT(i < weights.size());
                unpacked_path.push_back(PathData{node_id,
                                                 nodes[forward ? i + 1 : i - 1],
                                                 alias_cast<EdgeWeight>(weights[i]),
                                                 {0},
                                                 alias_cast<EdgeDuration>(durations[i]),
                                                 {0},
                                                 datasources[i],
                                                 std::nullopt});
            }
        };
        if (geometry.forward)
            append(facade.GetUncompressedForwardGeometry(geometry.id),
                   facade.GetUncompressedForwardWeights(geometry.id),
                   facade.GetUncompressedForwardDurations(geometry.id),
                   facade.GetUncompressedForwardDatasources(geometry.id));
        else
            append(facade.GetUncompressedReverseGeometry(geometry.id),
                   facade.GetUncompressedReverseWeights(geometry.id),
                   facade.GetUncompressedReverseDurations(geometry.id),
                   facade.GetUncompressedReverseDatasources(geometry.id));
    };

    auto node_from = unpacked_nodes.begin(), node_last = std::prev(unpacked_nodes.end());
    for (auto edge = unpacked_edges.begin(); node_from != node_last; ++node_from, ++edge)
    {
        const auto &edge_data = facade.GetEdgeData(*edge);
        const auto turn_id = edge_data.turn_id; // edge-based graph edge index
        const auto node_id = *node_from;        // edge-based graph node index

        append_geometry(facade.GetGeometryIndex(node_id),
                        node_id,
                        [&](std::size_t size)
                        {
                            const auto start = unpacked_path.empty()
                                                   ? phantomSegmentIndex(size,
                                                                         endpoints.source_phantom,
                                                                         start_traversed_in_reverse)
                                                   : 0;
                            BOOST_ASSERT(start < size);
                            return std::pair{start, size};
                        });
        BOOST_ASSERT(!unpacked_path.empty());

        const auto turn_duration = facade.GetDurationPenaltyForEdgeID(turn_id);
        const auto turn_weight = facade.GetWeightPenaltyForEdgeID(turn_id);

        unpacked_path.back().duration_until_turn += alias_cast<EdgeDuration>(turn_duration);
        unpacked_path.back().duration_of_turn = alias_cast<EdgeDuration>(turn_duration);
        unpacked_path.back().weight_until_turn += alias_cast<EdgeWeight>(turn_weight);
        unpacked_path.back().weight_of_turn = alias_cast<EdgeWeight>(turn_weight);
        unpacked_path.back().turn_edge = turn_id;
    }

    const auto target_geometry = facade.GetGeometryIndex(target_node_id);
    const auto is_local_path =
        unpacked_path.empty() && facade.GetGeometryIndex(source_node_id).id == target_geometry.id;

    // The segment containing the destination is represented by the target phantom.
    append_geometry(target_geometry,
                    target_node_id,
                    [&](std::size_t size)
                    {
                        const auto start = is_local_path
                                               ? phantomSegmentIndex(size,
                                                                     endpoints.source_phantom,
                                                                     target_traversed_in_reverse)
                                               : 0;
                        const auto end = phantomSegmentIndex(
                            size, endpoints.target_phantom, target_traversed_in_reverse);
                        return std::pair{start, end};
                    });

    if (!unpacked_path.empty())
    {
        const auto source_weight = start_traversed_in_reverse
                                       ? endpoints.source_phantom.reverse_weight
                                       : endpoints.source_phantom.forward_weight;
        const auto source_duration = start_traversed_in_reverse
                                         ? endpoints.source_phantom.reverse_duration
                                         : endpoints.source_phantom.forward_duration;
        // The above code will create segments for (v, w), (w,x), (x, y) and (y, Z).
        // However the first segment duration needs to be adjusted to the fact that the source
        // phantom is in the middle of the segment. We do this by subtracting v--s from the
        // duration.

        // Since it's possible duration_until_turn can be less than source_weight here if
        // a negative enough turn penalty is used to modify this edge weight during
        // osrm-contract, we clamp to 0 here so as not to return a negative duration
        // for this segment.

        // TODO this creates a scenario where it's possible the duration from a phantom
        // node to the first turn would be the same as from end to end of a segment,
        // which is obviously incorrect and not ideal...
        unpacked_path.front().weight_until_turn =
            std::max(unpacked_path.front().weight_until_turn - source_weight, {0});
        unpacked_path.front().duration_until_turn =
            std::max(unpacked_path.front().duration_until_turn - source_duration, {0});
    }
}

template <typename AlgorithmT>
InternalRouteResult extractRoute(const DataFacade<AlgorithmT> &facade,
                                 const EdgeWeight weight,
                                 const PhantomEndpointCandidates &endpoint_candidates,
                                 const std::vector<NodeID> &unpacked_nodes,
                                 const std::vector<EdgeID> &unpacked_edges)
{
    InternalRouteResult raw_route_data;

    // No path found for both target nodes?
    if (INVALID_EDGE_WEIGHT == weight)
    {
        return raw_route_data;
    }

    auto phantom_endpoints =
        endpointsFromCandidates(endpoint_candidates, unpacked_nodes.front(), unpacked_nodes.back());
    raw_route_data.leg_endpoints = {phantom_endpoints};

    raw_route_data.shortest_path_weight = weight;
    raw_route_data.unpacked_path_segments.resize(1);
    raw_route_data.source_traversed_in_reverse.push_back(
        (unpacked_nodes.front() != phantom_endpoints.source_phantom.forward_segment_id.id));
    raw_route_data.target_traversed_in_reverse.push_back(
        (unpacked_nodes.back() != phantom_endpoints.target_phantom.forward_segment_id.id));

    annotatePath(facade,
                 phantom_endpoints,
                 unpacked_nodes,
                 unpacked_edges,
                 raw_route_data.unpacked_path_segments.front());

    return raw_route_data;
}

template <typename FacadeT>
InternalRouteResult unpackRoute(const FacadeT &facade, const PackedRouteResult &packed)
{
    InternalRouteResult route;
    route.shortest_path_weight = packed.weight;
    route.unpacked_path_segments.resize(packed.legs.size());
    route.leg_endpoints.reserve(packed.legs.size());
    route.source_traversed_in_reverse.reserve(packed.legs.size());
    route.target_traversed_in_reverse.reserve(packed.legs.size());
    for (std::size_t i = 0; i < packed.legs.size(); ++i)
    {
        const auto &leg = packed.legs[i];
        const auto path = packed.path(leg);
        unpackPath(
            facade, path.begin(), path.end(), leg.endpoints, route.unpacked_path_segments[i]);
        route.leg_endpoints.push_back(leg.endpoints);
        route.source_traversed_in_reverse.push_back(
            path.front() != leg.endpoints.source_phantom.forward_segment_id.id);
        route.target_traversed_in_reverse.push_back(
            path.back() != leg.endpoints.target_phantom.forward_segment_id.id);
    }
    return route;
}

template <typename FacadeT> EdgeDistance computeEdgeDistance(const FacadeT &facade, NodeID node_id)
{
    const auto geometry_index = facade.GetGeometryIndex(node_id);

    EdgeDistance total_distance = {0};

    auto geometry_range = facade.GetUncompressedForwardGeometry(geometry_index.id);
    for (auto current = geometry_range.begin(); current < geometry_range.end() - 1; ++current)
    {
        total_distance += util::coordinate_calculation::greatCircleDistance(
            facade.GetCoordinateOfNode(*current), facade.GetCoordinateOfNode(*std::next(current)));
    }

    return total_distance;
}

} // namespace osrm::engine::routing_algorithms

#endif // OSRM_ENGINE_ROUTING_BASE_HPP
