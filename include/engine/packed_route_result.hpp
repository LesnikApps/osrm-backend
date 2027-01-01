#ifndef OSRM_ENGINE_PACKED_ROUTE_RESULT_HPP
#define OSRM_ENGINE_PACKED_ROUTE_RESULT_HPP

#include "engine/phantom_node.hpp"

#include <boost/assert.hpp>

#include <span>
#include <utility>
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
    // Available for via searches that allow U-turns at waypoints.
    EdgeWeight last_leg_weight = INVALID_EDGE_WEIGHT;

    bool is_valid() const { return weight != INVALID_EDGE_WEIGHT; }

    std::span<const NodeID> path(const Leg &leg) const
    { return std::span{nodes}.subspan(leg.begin, leg.end - leg.begin); }

    bool replaceLastLeg(PackedRouteResult &&tail)
    {
        BOOST_ASSERT(!legs.empty() && tail.legs.size() == 1);
        BOOST_ASSERT(last_leg_weight != INVALID_EDGE_WEIGHT && tail.is_valid());

        const auto new_weight = weight - last_leg_weight + tail.weight;
        if (new_weight == INVALID_EDGE_WEIGHT)
            return false;

        auto &last_leg = legs.back();
        nodes.resize(last_leg.begin);
        nodes.insert(nodes.end(), tail.nodes.begin(), tail.nodes.end());
        last_leg.endpoints = std::move(tail.legs.front().endpoints);
        last_leg.end = nodes.size();
        weight = new_weight;
        last_leg_weight = tail.weight;
        return true;
    }
};
} // namespace osrm::engine

#endif
