#ifndef OSRM_ENGINE_PACKED_ROUTE_RESULT_HPP
#define OSRM_ENGINE_PACKED_ROUTE_RESULT_HPP

#include "engine/phantom_node.hpp"

#include <span>
#include <vector>

namespace osrm::engine
{
struct PackedRouteResult
{
    struct Leg
    {
        PhantomEndpoints endpoints;
        std::size_t begin;
        std::size_t end;
    };

    std::vector<NodeID> nodes;
    std::vector<Leg> legs;
    EdgeWeight weight = INVALID_EDGE_WEIGHT;

    bool is_valid() const { return weight != INVALID_EDGE_WEIGHT; }

    std::span<const NodeID> path(const Leg &leg) const
    { return std::span{nodes}.subspan(leg.begin, leg.end - leg.begin); }
};
} // namespace osrm::engine

#endif
