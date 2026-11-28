#include "engine/api/compact_route.hpp"

#include "engine/api/json_factory.hpp"
#include "engine/polyline_compressor.hpp"
#include "engine/routing_algorithms/routing_base_ch.hpp"

#include "util/coordinate_calculation.hpp"

#include <boost/unordered/unordered_flat_set.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <ranges>

namespace osrm::engine::api
{
namespace
{
using CHFacade = DataFacade<routing_algorithms::ch::Algorithm>;
using util::coordinate_calculation::greatCircleDistance;

std::uint64_t junctionKey(util::Coordinate coordinate)
{
    const auto round = [](int value)
    { return static_cast<std::uint32_t>(static_cast<int>(std::nearbyint(value / 10.))); };
    return (std::uint64_t{round(static_cast<int>(coordinate.lon))} << 32) |
           round(static_cast<int>(coordinate.lat));
}

class CompactRouteWriter
{
  public:
    CompactRouteWriter(const datafacade::BaseDataFacade &facade,
                       const RouteParameters &parameters,
                       std::size_t leg_count,
                       std::size_t estimated_size)
        : facade(facade), parameters(parameters), encoder(estimated_size)
    {
        distances.values.reserve(leg_count);
        offsets.values.reserve(leg_count + 1);
    }

    void startLeg(const PhantomNode &source, bool reverse)
    {
        offsets.values.emplace_back(static_cast<double>(offset));
        encoder.append(source.location);
        ++offset;
        source_phantom = &source;
        source_reversed = reverse;
        previous = source.location;
        previous_node = SPECIAL_NODEID;
        distance = 0.;
        since_turn = 0.;
        first_turn = true;
        pending_junction.reset();
    }

    void append(NodeID node, util::Coordinate coord, EdgeID turn_id = SPECIAL_EDGEID)
    {
        const auto stretch = greatCircleDistance(previous, coord);
        distance += stretch;

        if (coord == previous && previous_node == SPECIAL_NODEID)
        {
            const auto id = source_reversed ? source_phantom->reverse_segment_id.id
                                            : source_phantom->forward_segment_id.id;
            const auto geometry =
                facade.GetUncompressedForwardGeometry(facade.GetGeometryIndex(id).id);
            previous_node =
                geometry[source_phantom->fwd_segment_position + (source_reversed ? 1 : 0)];
        }
        const bool duplicate = coord == previous && node == previous_node;
        const bool turn =
            turn_id != SPECIAL_EDGEID && (parameters.navigation_stress || duplicate) &&
            facade.GetTurnInstructionForEdgeID(turn_id).type != osrm::guidance::TurnType::NoTurn;
        if (!duplicate || turn)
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
                if ((!first_turn || since_turn > 1.) && facade.GetBearingCount(node) >= 3)
                    pending_junction = junctionKey(coord);
                first_turn = false;
                since_turn = 0.;
            }
        }
        previous = coord;
        previous_node = node;
    }

    void endLeg(util::Coordinate target)
    {
        const auto last_stretch = greatCircleDistance(previous, target);
        // A short last maneuver becomes the arrival.
        if (pending_junction && since_turn + last_stretch > 1.)
            junctions.insert(*pending_junction);
        const auto rounded = std::round((distance + last_stretch) * 10.) / 10.;
        distances.values.emplace_back(rounded);
        total_distance += rounded;
    }

    template <typename WaypointLocation>
    void finish(const std::vector<PhantomNodeCandidates> &candidates,
                const std::vector<util::Coordinate> &inputs,
                WaypointLocation location,
                ResultT &result)
    {
        encoder.append(location(candidates.size() - 1));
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
                const auto used = location(i);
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

  private:
    const datafacade::BaseDataFacade &facade;
    const RouteParameters &parameters;
    PolylineEncoder<1000000> encoder;
    util::json::Array distances, offsets;
    boost::unordered_flat_set<std::uint64_t> junctions;
    std::size_t offset = 0;
    double total_distance = 0.;

    const PhantomNode *source_phantom = nullptr;
    bool source_reversed = false;
    util::Coordinate previous;
    NodeID previous_node = SPECIAL_NODEID;
    double distance = 0.;
    double since_turn = 0.;
    bool first_turn = true;
    std::optional<std::uint64_t> pending_junction;
};

// The indices address segments in the geometry's travel orientation. As in
// annotatePath, the target phantom accounts for its own segment.
template <typename Callback>
void visitGeometrySlices(const CHFacade &facade,
                         std::span<const NodeID> path,
                         const PhantomEndpoints &endpoints,
                         Callback callback)
{
    using routing_algorithms::phantomSegmentIndex;
    const auto reversed_source = path.front() != endpoints.source_phantom.forward_segment_id.id;
    const auto reversed_target = path.back() != endpoints.target_phantom.forward_segment_id.id;
    bool first = true;
    routing_algorithms::ch::forEachUnpackedEdge(
        facade,
        path.begin(),
        path.end(),
        [&](NodeID from, NodeID, EdgeID, EdgeID turn)
        {
            const auto geometry = facade.GetGeometryIndex(from);
            const auto nodes = facade.GetUncompressedForwardGeometry(geometry.id);
            const auto size = nodes.size() - 1;
            const auto begin =
                first ? phantomSegmentIndex(size, endpoints.source_phantom, reversed_source) : 0;
            BOOST_ASSERT(begin < size);
            callback(geometry, nodes, begin, size, turn);
            first = false;
        });

    const auto geometry = facade.GetGeometryIndex(path.back());
    const auto nodes = facade.GetUncompressedForwardGeometry(geometry.id);
    const auto size = nodes.size() - 1;
    const auto begin =
        first ? phantomSegmentIndex(size, endpoints.source_phantom, reversed_target) : 0;
    const auto end = phantomSegmentIndex(size, endpoints.target_phantom, reversed_target);
    if (begin != end)
        callback(geometry, nodes, begin, end, SPECIAL_EDGEID);
}

EdgeDuration walkDuration(double seconds)
{ return to_alias<EdgeDuration>(std::lround(seconds * 10.)); }
} // namespace

CompactRoute prepareCompactRoute(const datafacade::BaseDataFacade &facade,
                                 PackedRouteResult packed,
                                 std::vector<PhantomNodeCandidates> &candidates)
{
    CompactRoute route{std::move(packed), {}};
    const auto count = route.packed.legs.size();
    const auto area_leg = [&](std::size_t i) -> CompactRoute::AreaLeg &
    {
        if (route.area_legs.empty())
            route.area_legs.resize(count);
        return route.area_legs[i];
    };
    // Report all geodesics before access walks, as in the conventional pipeline.
    for (std::size_t i = 0; i < count; ++i)
    {
        auto &ends = route.packed.legs[i].endpoints;
        if (auto geodesic = area::findLegGeodesic(facade, ends))
        {
            area_leg(i).geodesic = std::move(geodesic);
            candidates[i].front().location = ends.source_phantom.location =
                ends.source_phantom.input_location;
            candidates[i + 1].front().location = ends.target_phantom.location =
                ends.target_phantom.input_location;
        }
    }
    for (std::size_t i = 0; i < count; ++i)
    {
        auto &ends = route.packed.legs[i].endpoints;
        if (const auto walk = area::findEndpointWalk(facade, ends.source_phantom))
        {
            area_leg(i).departure = walk;
            candidates[i].front().location = ends.source_phantom.location =
                ends.source_phantom.input_location;
        }
        if (const auto walk = area::findEndpointWalk(facade, ends.target_phantom))
        {
            area_leg(i).arrival = walk;
            candidates[i + 1].front().location = ends.target_phantom.location =
                ends.target_phantom.input_location;
        }
    }
    return route;
}

EdgeDuration compactRouteDuration(const CHFacade &facade, const CompactRoute &route)
{
    EdgeDuration duration{0};
    for (std::size_t i = 0; i < route.packed.legs.size(); ++i)
    {
        const auto &leg = route.packed.legs[i];
        const auto &source = leg.endpoints.source_phantom;
        const auto &target = leg.endpoints.target_phantom;
        const auto *area_leg = route.area_legs.empty() ? nullptr : &route.area_legs[i];
        if (area_leg && area_leg->geodesic)
        {
            const auto &geodesic = *area_leg->geodesic;
            auto previous = source.location;
            for (const auto bend : geodesic.bends)
            {
                duration +=
                    walkDuration(greatCircleDistance(previous, bend) / geodesic.walking_speed);
                previous = bend;
            }
            duration += walkDuration(greatCircleDistance(previous, target.location) /
                                     geodesic.walking_speed);
            continue;
        }

        const auto path = route.packed.path(leg);
        const auto source_reversed = path.front() != source.forward_segment_id.id;
        const auto target_reversed = path.back() != target.forward_segment_id.id;
        const auto source_duration =
            source_reversed ? source.reverse_duration : source.forward_duration;
        const auto target_duration =
            target_reversed ? target.reverse_duration : target.forward_duration;
        EdgeDuration leg_duration = target_duration;
        bool first = true;
        visitGeometrySlices(
            facade,
            path,
            leg.endpoints,
            [&](GeometryID geometry, auto, auto begin, auto end, EdgeID turn)
            {
                const auto append = [&](const auto &durations)
                {
                    const bool forward = begin < end;
                    for (auto j = begin; j != end;)
                    {
                        auto stretch = alias_cast<EdgeDuration>(durations[j]);
                        forward ? ++j : --j;
                        if (j == end && turn != SPECIAL_EDGEID)
                            stretch +=
                                alias_cast<EdgeDuration>(facade.GetDurationPenaltyForEdgeID(turn));
                        if (first)
                        {
                            stretch = std::max(EdgeDuration{0}, stretch - source_duration);
                            first = false;
                        }
                        leg_duration += stretch;
                    }
                };
                if (geometry.forward)
                    append(facade.GetUncompressedForwardDurations(geometry.id));
                else
                    append(facade.GetUncompressedReverseDurations(geometry.id));
            });

        const bool walked = area_leg && (area_leg->departure || area_leg->arrival);
        if (first && !walked)
        {
            const auto local_source =
                target_reversed ? source.reverse_duration : source.forward_duration;
            leg_duration = std::max(EdgeDuration{0}, leg_duration - local_source);
        }
        if (area_leg && area_leg->departure)
            leg_duration += walkDuration(area_leg->departure->seconds);
        if (area_leg && area_leg->arrival)
            leg_duration += walkDuration(area_leg->arrival->seconds);
        duration += leg_duration;
    }
    return duration;
}

void makeCompactRoute(const CHFacade &facade,
                      const RouteParameters &parameters,
                      const CompactRoute &route,
                      const std::vector<PhantomNodeCandidates> &candidates,
                      const std::vector<util::Coordinate> &inputs,
                      ResultT &result)
{
    const auto count = route.packed.legs.size();
    std::size_t packed_size = 0;
    for (const auto &leg : route.packed.legs)
        packed_size += leg.end - leg.begin;
    CompactRouteWriter writer(facade, parameters, count, packed_size + count + 1);
    const auto append = [&](NodeID node, EdgeID turn = SPECIAL_EDGEID)
    { writer.append(node, facade.GetCoordinateOfNode(node), turn); };

    for (std::size_t i = 0; i < count; ++i)
    {
        const auto &leg = route.packed.legs[i];
        const auto &source = leg.endpoints.source_phantom;
        const auto path = route.packed.path(leg);
        const auto *area_leg = route.area_legs.empty() ? nullptr : &route.area_legs[i];
        const bool use_geodesic = area_leg && area_leg->geodesic;
        writer.startLeg(source, !use_geodesic && path.front() != source.forward_segment_id.id);
        if (use_geodesic)
        {
            for (const auto node : area_leg->geodesic->nodes)
                append(node);
        }
        else
        {
            if (area_leg && area_leg->departure)
                append(area_leg->departure->vertex);
            visitGeometrySlices(
                facade,
                path,
                leg.endpoints,
                [&](GeometryID geometry, auto nodes, auto begin, auto end, EdgeID turn)
                {
                    const auto append_range = [&](const auto &ordered_nodes)
                    {
                        const bool forward = begin < end;
                        for (auto j = begin; j != end;)
                        {
                            forward ? ++j : --j;
                            append(ordered_nodes[j], j == end ? turn : SPECIAL_EDGEID);
                        }
                    };
                    if (geometry.forward)
                        append_range(nodes);
                    else
                        append_range(std::views::reverse(nodes));
                });
            if (area_leg && area_leg->arrival)
                append(area_leg->arrival->vertex);
        }
        writer.endLeg(leg.endpoints.target_phantom.location);
    }

    writer.finish(
        candidates,
        inputs,
        [&](std::size_t i)
        {
            return i == 0 ? route.packed.legs.front().endpoints.source_phantom.location
                          : route.packed.legs[i - 1].endpoints.target_phantom.location;
        },
        result);
}

void makeCompactRoute(const datafacade::BaseDataFacade &facade,
                      const RouteParameters &parameters,
                      const InternalRouteResult &route,
                      const std::vector<PhantomNodeCandidates> &candidates,
                      const std::vector<util::Coordinate> &inputs,
                      ResultT &result)
{
    const auto count = route.leg_endpoints.size();
    auto estimated_size = count + 1;
    for (const auto &path : route.unpacked_path_segments)
        estimated_size += path.size();
    CompactRouteWriter writer(facade, parameters, count, estimated_size);
    for (std::size_t i = 0; i < count; ++i)
    {
        const auto &leg = route.leg_endpoints[i];
        writer.startLeg(leg.source_phantom, route.source_traversed_in_reverse[i]);
        for (const auto &point : route.unpacked_path_segments[i])
            writer.append(point.turn_via_node,
                          coordinateOf(facade, point),
                          point.turn_edge.value_or(SPECIAL_EDGEID));
        writer.endLeg(leg.target_phantom.location);
    }
    writer.finish(
        candidates,
        inputs,
        [&](std::size_t i)
        {
            return i == 0 ? route.leg_endpoints.front().source_phantom.location
                          : route.leg_endpoints[i - 1].target_phantom.location;
        },
        result);
}
} // namespace osrm::engine::api
