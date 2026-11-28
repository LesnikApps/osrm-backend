#include "engine/api/compact_route.hpp"

#include "engine/api/json_factory.hpp"
#include "engine/polyline_compressor.hpp"

#include "util/coordinate_calculation.hpp"

#include <boost/unordered/unordered_flat_set.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numeric>

namespace osrm::engine::api
{
namespace
{
std::uint64_t junctionKey(util::Coordinate coordinate)
{
    const auto round = [](int value)
    { return static_cast<std::uint32_t>(static_cast<int>(std::nearbyint(value / 10.))); };
    return (std::uint64_t{round(static_cast<int>(coordinate.lon))} << 32) |
           round(static_cast<int>(coordinate.lat));
}
} // namespace

void makeCompactRoute(const datafacade::BaseDataFacade &facade,
                      const RouteParameters &parameters,
                      const InternalRouteResult &route,
                      const std::vector<PhantomNodeCandidates> &candidates,
                      const std::vector<util::Coordinate> &inputs,
                      ResultT &result)
{
    const auto leg_count = route.leg_endpoints.size();
    const auto estimated_size =
        std::accumulate(route.unpacked_path_segments.begin(),
                        route.unpacked_path_segments.end(),
                        leg_count + 1,
                        [](std::size_t size, const auto &path) { return size + path.size(); });
    PolylineEncoder<1000000> encoder(estimated_size);
    util::json::Array distances, offsets;
    distances.values.reserve(leg_count);
    offsets.values.reserve(leg_count + 1);
    boost::unordered_flat_set<std::uint64_t> junctions;
    std::size_t offset = 0;
    double total_distance = 0.;

    for (std::size_t i = 0; i < leg_count; ++i)
    {
        const auto &leg = route.leg_endpoints[i];
        const auto &source = leg.source_phantom;
        const auto &path = route.unpacked_path_segments[i];
        offsets.values.emplace_back(static_cast<double>(offset));
        encoder.append(source.location);
        ++offset;
        auto previous = source.location;
        auto previous_node = SPECIAL_NODEID;
        double distance = 0.;
        double since_turn = 0.;
        bool first_turn = true;
        std::optional<std::uint64_t> pending_junction;
        for (const auto &point : path)
        {
            const auto coord = coordinateOf(facade, point);
            const auto stretch = util::coordinate_calculation::greatCircleDistance(previous, coord);
            distance += stretch;
            const auto turn =
                point.turn_edge && facade.GetTurnInstructionForEdgeID(*point.turn_edge).type !=
                                       osrm::guidance::TurnType::NoTurn;
            // Resolve the source segment's node only for a possible duplicate.
            if (previous_node == SPECIAL_NODEID && coord == previous)
            {
                const auto reverse = route.source_traversed_in_reverse[i];
                const auto id =
                    reverse ? source.reverse_segment_id.id : source.forward_segment_id.id;
                const auto geometry =
                    facade.GetUncompressedForwardGeometry(facade.GetGeometryIndex(id).id);
                previous_node = geometry[source.fwd_segment_position + (reverse ? 1 : 0)];
            }
            if (coord != previous || point.turn_via_node != previous_node || turn)
            {
                encoder.append(coord);
                ++offset;
            }
            if (parameters.navigation_stress)
            {
                since_turn += stretch;
                if (turn)
                {
                    if (pending_junction)
                        junctions.insert(*pending_junction);
                    pending_junction.reset();
                    // Guidance promotes a short first maneuver to the departure.
                    if ((!first_turn || since_turn > 1.) &&
                        facade.GetBearingCount(point.turn_via_node) >= 3)
                        pending_junction = junctionKey(coord);
                    first_turn = false;
                    since_turn = 0.;
                }
            }
            previous = coord;
            previous_node = point.turn_via_node;
        }
        const auto last_stretch = util::coordinate_calculation::greatCircleDistance(
            previous, leg.target_phantom.location);
        // A short last maneuver becomes the arrival. Intermediate maneuvers
        // retain their locations even when guidance merges their steps.
        if (pending_junction && since_turn + last_stretch > 1.)
            junctions.insert(*pending_junction);
        distance = std::round((distance + last_stretch) * 10.) / 10.;
        distances.values.emplace_back(distance);
        total_distance += distance;
    }

    encoder.append(route.leg_endpoints.back().target_phantom.location);
    offsets.values.emplace_back(static_cast<double>(offset));
    auto &response = std::get<util::json::Object>(result);
    response.values.emplace("code", "Ok");
    response.values.emplace("geometry", std::move(encoder).finish());
    response.values.emplace("distance", std::round(total_distance * 10.) / 10.);
    response.values.emplace("leg_distances", std::move(distances));
    response.values.emplace("leg_offsets", std::move(offsets));
    if (parameters.navigation_stress)
        response.values.emplace("navigation_stress", static_cast<double>(junctions.size()));
    if (!parameters.skip_waypoints)
    {
        util::json::Array waypoints, input_waypoints;
        waypoints.values.reserve(candidates.size());
        input_waypoints.values.reserve(candidates.size());
        for (std::size_t i = 0; i < candidates.size(); ++i)
        {
            const auto used = i == 0 ? route.leg_endpoints.front().source_phantom.location
                                     : route.leg_endpoints[i - 1].target_phantom.location;
            const auto &group = candidates[i];
            const auto has_used = std::ranges::any_of(
                group, [used](const auto &phantom) { return phantom.location == used; });
            waypoints.values.push_back(
                json::detail::coordinateToLonLat(has_used ? used : group.front().location));
            input_waypoints.values.push_back(json::detail::coordinateToLonLat(inputs[i]));
        }
        response.values.emplace("waypoints", std::move(waypoints));
        response.values.emplace("input_waypoints", std::move(input_waypoints));
    }
}
} // namespace osrm::engine::api
