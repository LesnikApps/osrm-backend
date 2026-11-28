#ifndef OSRM_ENGINE_API_COMPACT_ROUTE_HPP
#define OSRM_ENGINE_API_COMPACT_ROUTE_HPP

#include "engine/api/base_result.hpp"
#include "engine/api/route_parameters.hpp"
#include "engine/datafacade/datafacade_base.hpp"
#include "engine/internal_route_result.hpp"

namespace osrm::engine::api
{
void makeCompactRoute(const datafacade::BaseDataFacade &facade,
                      const RouteParameters &parameters,
                      const InternalRouteResult &route,
                      const std::vector<PhantomNodeCandidates> &candidates,
                      const std::vector<util::Coordinate> &inputs,
                      ResultT &result);
}

#endif
