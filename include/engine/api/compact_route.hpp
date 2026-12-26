#ifndef OSRM_ENGINE_API_COMPACT_ROUTE_HPP
#define OSRM_ENGINE_API_COMPACT_ROUTE_HPP

#include "engine/api/base_result.hpp"
#include "engine/api/route_parameters.hpp"
#include "engine/area_route.hpp"
#include "engine/datafacade.hpp"
#include "engine/internal_route_result.hpp"
#include "engine/packed_route_result.hpp"

namespace osrm::engine::api
{
struct CompactRoute
{
    struct AreaLeg
    {
        std::optional<area::LegGeodesic> geodesic;
        std::optional<area::EndpointWalk> departure;
        std::optional<area::EndpointWalk> arrival;
    };

    PackedRouteResult packed;
    std::vector<AreaLeg> area_legs;

    bool is_valid() const { return packed.is_valid(); }
};

CompactRoute prepareCompactRoute(const datafacade::BaseDataFacade &facade,
                                 PackedRouteResult packed,
                                 std::vector<PhantomNodeCandidates> &candidates);

struct CompactDurations
{
    EdgeDuration Total{0};
    EdgeDuration Prefix{0};
};

CompactDurations compactRouteDurations(const DataFacade<routing_algorithms::ch::Algorithm> &facade,
                                       const CompactRoute &route);

void makeCompactRoute(const DataFacade<routing_algorithms::ch::Algorithm> &facade,
                      const RouteParameters &parameters,
                      const CompactRoute &route,
                      const std::vector<PhantomNodeCandidates> &candidates,
                      const std::vector<util::Coordinate> &inputs,
                      ResultT &result);

} // namespace osrm::engine::api

#endif
