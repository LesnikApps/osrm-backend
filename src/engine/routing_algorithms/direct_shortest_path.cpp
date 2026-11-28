#include "engine/routing_algorithms/direct_shortest_path.hpp"
#include "engine/routing_algorithms/routing_base.hpp"
#include "engine/routing_algorithms/routing_base_ch.hpp"
#ifndef DUDELKA_CH_MMAP_ONLY
#include "engine/routing_algorithms/routing_base_mld.hpp"
#endif

namespace osrm::engine::routing_algorithms
{

/// This is a stripped down version of the general shortest path algorithm.
/// The general algorithm always computes two queries for each leg. This is only
/// necessary in case of vias, where the directions of the start node is constrained
/// by the previous route.
/// This variation is only an optimization for graphs with slow queries, for example
/// not fully contracted graphs.
PackedRouteResult
directPackedShortestPathSearch(SearchEngineData<ch::Algorithm> &engine_working_data,
                               const DataFacade<ch::Algorithm> &facade,
                               const PhantomEndpointCandidates &endpoint_candidates)
{
    engine_working_data.InitializeOrClearFirstThreadLocalStorage(facade.GetNumberOfNodes());
    auto &forward_heap = *engine_working_data.forward_heap_1;
    auto &reverse_heap = *engine_working_data.reverse_heap_1;

    PackedRouteResult route;
    insertNodesInHeaps(forward_heap, reverse_heap, endpoint_candidates);

    search(engine_working_data,
           facade,
           forward_heap,
           reverse_heap,
           route.weight,
           route.nodes,
           getForceStepNodes(endpoint_candidates),
           endpoint_candidates);

    if (route.is_valid())
    {
        BOOST_ASSERT(!route.nodes.empty());
        route.legs.push_back(
            {endpointsFromCandidates(endpoint_candidates, route.nodes.front(), route.nodes.back()),
             0,
             route.nodes.size()});
    }
    return route;
}

template <>
InternalRouteResult directShortestPathSearch(SearchEngineData<ch::Algorithm> &engine_working_data,
                                             const DataFacade<ch::Algorithm> &facade,
                                             const PhantomEndpointCandidates &endpoint_candidates)
{
    return unpackRoute(
        facade, directPackedShortestPathSearch(engine_working_data, facade, endpoint_candidates));
}

#ifndef DUDELKA_CH_MMAP_ONLY
template <>
InternalRouteResult directShortestPathSearch(SearchEngineData<mld::Algorithm> &engine_working_data,
                                             const DataFacade<mld::Algorithm> &facade,
                                             const PhantomEndpointCandidates &endpoint_candidates)
{
    engine_working_data.InitializeOrClearFirstThreadLocalStorage(facade.GetNumberOfNodes(),
                                                                 facade.GetMaxBorderNodeID() + 1);
    engine_working_data.InitializeUnpackingCache(facade.GetNumberOfNodes(),
                                                 facade.GetNumberOfEdges());
    auto &forward_heap = *engine_working_data.forward_heap_1;
    auto &reverse_heap = *engine_working_data.reverse_heap_1;
    insertNodesInHeaps(forward_heap, reverse_heap, endpoint_candidates);

    auto unpacked_path = mld::search(engine_working_data,
                                     facade,
                                     forward_heap,
                                     reverse_heap,
                                     getForceStepNodes(endpoint_candidates),
                                     INVALID_EDGE_WEIGHT,
                                     endpoint_candidates);

    return extractRoute(facade,
                        unpacked_path.weight,
                        endpoint_candidates,
                        unpacked_path.nodes,
                        unpacked_path.edges);
}

#endif

} // namespace osrm::engine::routing_algorithms
