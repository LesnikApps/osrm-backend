#include "engine/plugins/viaroute.hpp"
#include "engine/api/compact_route.hpp"
#include "engine/api/route_api.hpp"
#include "engine/area_route.hpp"
#include "engine/routing_algorithms.hpp"
#include "engine/status.hpp"

#include "util/for_each_pair.hpp"
#include "util/integer_range.hpp"

#include <cstdlib>

#include <algorithm>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

namespace osrm::engine::plugins
{

ViaRoutePlugin::ViaRoutePlugin(int max_locations_viaroute, std::optional<double> default_radius)
    : BasePlugin(default_radius), max_locations_viaroute(max_locations_viaroute)
{
}

Status ViaRoutePlugin::HandleRequest(const RoutingAlgorithmsInterface &algorithms,
                                     const api::RouteParameters &route_parameters,
                                     osrm::engine::api::ResultT &result) const
{
    BOOST_ASSERT(route_parameters.IsValid());

    if (!algorithms.HasShortestPathSearch() && route_parameters.coordinates.size() > 2)
    {
        return Error("NotImplemented",
                     "Shortest path search is not implemented for the chosen search algorithm. "
                     "Only two coordinates supported.",
                     result);
    }

    if (!algorithms.HasDirectShortestPathSearch() && !algorithms.HasShortestPathSearch())
    {
        return Error(
            "NotImplemented",
            "Direct shortest path search is not implemented for the chosen search algorithm.",
            result);
    }

    if (max_locations_viaroute > 0 &&
        (static_cast<int>(route_parameters.coordinates.size()) > max_locations_viaroute))
    {
        return Error("TooBig",
                     "Number of entries " + std::to_string(route_parameters.coordinates.size()) +
                         " is higher than current maximum (" +
                         std::to_string(max_locations_viaroute) + ")",
                     result);
    }

    // Keep accepting alternatives=false/0 for the existing HTTP client.
    if (route_parameters.alternatives || route_parameters.number_of_alternatives > 0)
    {
        return Error("NotImplemented", "Alternative routes are not supported", result);
    }

    if (!CheckAllCoordinates(route_parameters.coordinates))
    {
        return Error("InvalidValue", "Invalid coordinate value.", result);
    }

    // Error: first and last points should be waypoints
    if (!route_parameters.waypoints.empty() &&
        (route_parameters.waypoints[0] != 0 ||
         route_parameters.waypoints.back() != (route_parameters.coordinates.size() - 1)))
    {
        return Error(
            "InvalidValue", "First and last coordinates must be specified as waypoints.", result);
    }

    if (!CheckAlgorithms(route_parameters, algorithms, result))
        return Status::Error;

    const auto &facade = algorithms.GetFacade();
    const auto offsets =
        route_parameters.compact ? DistanceOffsets::Skip : DistanceOffsets::Compute;
    auto phantom_node_pairs = GetPhantomNodes(facade, route_parameters, offsets);
    if (phantom_node_pairs.size() != route_parameters.coordinates.size())
    {
        return Error("NoSegment",
                     MissingPhantomErrorMessage(phantom_node_pairs, route_parameters.coordinates),
                     result);
    }
    BOOST_ASSERT(phantom_node_pairs.size() == route_parameters.coordinates.size());

    const auto search = [&](std::vector<PhantomNodeCandidates> &snapped)
    {
        InternalRouteResult route;
        if (snapped.size() == 2 && algorithms.HasDirectShortestPathSearch())
            route = algorithms.DirectShortestPathSearch({snapped[0], snapped[1]});
        else
            route = algorithms.ShortestPathSearch(snapped, route_parameters.continue_straight);

        if (route.is_valid())
        {
            std::vector<PhantomNodeCandidates *> waypoints;
            waypoints.reserve(snapped.size());
            for (auto &group : snapped)
                waypoints.push_back(&group);
            area::useGeodesicWhereShorter(facade, route, waypoints);
        }
        return route;
    };

    using SmartSnap = api::RouteParameters::SmartSnap;
    const auto &coordinates = route_parameters.coordinates;
    const auto smart =
        route_parameters.smart_snap == SmartSnap::LastWaypoint ||
        (route_parameters.smart_snap == SmartSnap::InitialPair && coordinates.size() == 2);
    auto snapped_phantoms = smart ? SnapPhantomNodes(phantom_node_pairs)
                                  : SnapPhantomNodes(std::move(phantom_node_pairs));
    if (route_parameters.compact)
    {
        const auto respond =
            [&](const auto &run_search, const auto &duration, const auto &route_facade)
        {
            auto route = run_search(snapped_phantoms);
            if (!route.is_valid())
                return false;

            std::vector<util::Coordinate> adjusted_coordinates;
            if (smart)
            {
                const auto initial = duration(route);
                auto best = initial.Total;
                const auto threshold = best - EdgeDuration{1200};
                const auto nearby = [&](util::Coordinate input)
                {
                    std::vector<util::Coordinate> locations;
                    for (const auto &candidate : facade.NearestPhantomNodes(input,
                                                                            5,
                                                                            default_radius,
                                                                            std::nullopt,
                                                                            Approach::UNRESTRICTED,
                                                                            offsets))
                    {
                        const auto location = candidate.phantom_node.location;
                        if (candidate.distance < 40. &&
                            std::ranges::find(locations, location) == locations.end())
                            locations.push_back(location);
                    }
                    if (locations.empty())
                        locations.push_back(input);
                    return locations;
                };
                const auto use_trial = [&](auto &&alternatives)
                {
                    auto snapped =
                        SnapPhantomNodes(std::forward<decltype(alternatives)>(alternatives));
                    auto trial = run_search(snapped);
                    if (!trial.is_valid())
                        return false;
                    if (coordinates.size() > 2)
                    {
                        const auto trial_duration = duration(trial).Total;
                        if (trial_duration > threshold || trial_duration >= best)
                            return false;
                        best = trial_duration;
                    }
                    snapped_phantoms = std::move(snapped);
                    route = std::move(trial);
                    return true;
                };
                if (best >= EdgeDuration{1200})
                {
                    const auto targets = nearby(coordinates.back());
                    if (coordinates.size() == 2 && algorithms.HasManyToManySearch())
                    {
                        auto starts = route_parameters.smart_snap == SmartSnap::InitialPair
                                          ? nearby(coordinates.front())
                                          : std::vector{coordinates.front()};
                        api::BaseParameters matrix;
                        matrix.coordinates = std::move(starts);
                        const auto num_starts = matrix.coordinates.size();
                        matrix.coordinates.insert(
                            matrix.coordinates.end(), targets.begin(), targets.end());
                        auto alternatives = GetPhantomNodes(facade, matrix, offsets);
                        if (alternatives.size() == matrix.coordinates.size())
                        {
                            std::vector<std::size_t> sources(num_starts),
                                destinations(targets.size());
                            std::iota(sources.begin(), sources.end(), 0);
                            std::iota(destinations.begin(), destinations.end(), num_starts);
                            auto [durations, distances] =
                                routing_algorithms::manyToManySearch(route_facade,
                                                                     SnapPhantomNodes(alternatives),
                                                                     sources,
                                                                     destinations,
                                                                     false,
                                                                     threshold);
                            area::useGeodesicInTable(facade,
                                                     matrix.coordinates,
                                                     sources,
                                                     destinations,
                                                     durations,
                                                     distances);
                            const auto winner = std::ranges::min_element(durations);
                            if (winner != durations.end() && *winner <= threshold)
                            {
                                const auto index =
                                    static_cast<std::size_t>(winner - durations.begin());
                                const auto row = index / targets.size();
                                const auto column = num_starts + index % targets.size();
                                const auto start = matrix.coordinates[row];
                                const auto target = matrix.coordinates[column];
                                // A table's interior positions have the via role in open areas.
                                // Ordinary road phantoms can be reused directly.
                                const auto start_changed = start != coordinates.front();
                                const auto target_changed = target != coordinates.back();
                                if (start_changed)
                                    phantom_node_pairs.front() =
                                        row == 0 || facade.GetOpenAreasAt(start).empty()
                                            ? std::move(alternatives[row])
                                            : GetPhantomNode(
                                                  facade, route_parameters, 0, start, offsets);
                                if (target_changed)
                                    phantom_node_pairs.back() =
                                        column + 1 == alternatives.size() ||
                                                facade.GetOpenAreasAt(target).empty()
                                            ? std::move(alternatives[column])
                                            : GetPhantomNode(
                                                  facade, route_parameters, 1, target, offsets);
                                if (!phantom_node_pairs.front().first.empty() &&
                                    !phantom_node_pairs.back().first.empty() &&
                                    use_trial(std::move(phantom_node_pairs)) &&
                                    (start_changed || target_changed))
                                    adjusted_coordinates = {start, target};
                            }
                        }
                    }
                    else
                    {
                        // A non-tiny start prevents the last point from changing the
                        // component selection at any earlier waypoint.
                        const bool independent =
                            coordinates.size() > 2 && route.area_legs.empty() &&
                            !route_parameters.continue_straight.value_or(
                                facade.GetContinueStraightDefault()) &&
                            std::ranges::none_of(phantom_node_pairs.front().first,
                                                 [](const auto &node)
                                                 { return node.component.is_tiny; });
                        for (const auto target : targets)
                        {
                            if (target == coordinates.back())
                                continue;
                            phantom_node_pairs.back() = GetPhantomNode(
                                facade, route_parameters, coordinates.size() - 1, target, offsets);
                            const auto &last = phantom_node_pairs.back();
                            if (last.first.empty())
                                continue;
                            if (independent)
                            {
                                // Only promising endpoints need a full route reconstruction.
                                const auto &previous = phantom_node_pairs[coordinates.size() - 2];
                                std::vector<PhantomNodeCandidates> tail;
                                tail.reserve(2);
                                tail.push_back(previous.second.empty() ? previous.first
                                                                       : previous.second);
                                tail.push_back(last.second.empty() ? last.first : last.second);
                                const auto leg = run_search(tail);
                                if (!leg.is_valid())
                                    continue;
                                const auto score = initial.Prefix + duration(leg).Total;
                                if (score > threshold || score >= best)
                                    continue;
                            }
                            if (use_trial(phantom_node_pairs))
                            {
                                if (adjusted_coordinates.empty())
                                    adjusted_coordinates = coordinates;
                                adjusted_coordinates.back() = target;
                            }
                        }
                    }
                }
            }
            const auto &inputs = adjusted_coordinates.empty() ? coordinates : adjusted_coordinates;
            api::makeCompactRoute(
                route_facade, route_parameters, route, snapped_phantoms, inputs, result);
            return true;
        };
        if (const auto *ch = algorithms.GetCHAlgorithms())
        {
            const auto &ch_facade = ch->GetAlgorithmFacade();
            const auto run_search = [&](auto &snapped)
            {
                return api::prepareCompactRoute(
                    ch_facade,
                    coordinates.size() > 2
                        ? ch->packedViaPathSearch(snapped, route_parameters.continue_straight)
                        : ch->PackedShortestPathSearch(snapped, route_parameters.continue_straight),
                    snapped);
            };
            const auto duration = [&](const api::CompactRoute &route)
            { return api::compactRouteDurations(ch_facade, route); };
            if (respond(run_search, duration, ch_facade))
                return Status::Ok;
        }
    }
    else if (auto route = search(snapped_phantoms); route.is_valid())
    {
        auto collapse_legs = !route_parameters.waypoints.empty();
        if (collapse_legs)
        {
            std::vector<bool> waypoint_legs(route_parameters.coordinates.size(), false);
            std::for_each(route_parameters.waypoints.begin(),
                          route_parameters.waypoints.end(),
                          [&](const std::size_t waypoint_index)
                          {
                              BOOST_ASSERT(waypoint_index < waypoint_legs.size());
                              waypoint_legs[waypoint_index] = true;
                          });
            // First and last coordinates should always be waypoints
            // This gets validated earlier, but double-checking here, jic
            BOOST_ASSERT(waypoint_legs.front());
            BOOST_ASSERT(waypoint_legs.back());
            route = CollapseInternalRouteResult(route, waypoint_legs);
        }

        api::RouteAPI{facade, route_parameters}.MakeResponse(route, snapped_phantoms, result);
        return Status::Ok;
    }

    const auto all_in_same_component =
        [](const std::vector<PhantomNodeCandidates> &waypoint_candidates)
    {
        return std::any_of(waypoint_candidates.front().begin(),
                           waypoint_candidates.front().end(),
                           [&](const PhantomNode &phantom)
                           {
                               const auto component_id = phantom.component.id;
                               return std::all_of(
                                   std::next(waypoint_candidates.begin()),
                                   std::end(waypoint_candidates),
                                   [component_id](const PhantomNodeCandidates &candidates)
                                   { return candidatesHaveComponent(candidates, component_id); });
                           });
    };

    return Error("NoRoute",
                 all_in_same_component(snapped_phantoms) ? "No route found between points"
                                                         : "Impossible route between points",
                 result);
}
} // namespace osrm::engine::plugins
