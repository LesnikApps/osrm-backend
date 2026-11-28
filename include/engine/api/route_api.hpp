#ifndef ENGINE_API_ROUTE_HPP
#define ENGINE_API_ROUTE_HPP

#include "extractor/maneuver_override.hpp"
#include "engine/api/base_api.hpp"
#include "engine/api/base_result.hpp"
#include "engine/api/json_factory.hpp"
#include "engine/api/route_parameters.hpp"

#include "engine/datafacade/datafacade_base.hpp"

#include "engine/guidance/assemble_geometry.hpp"
#include "engine/guidance/assemble_leg.hpp"
#include "engine/guidance/assemble_overview.hpp"
#include "engine/guidance/assemble_route.hpp"
#include "engine/guidance/assemble_steps.hpp"
#include "engine/guidance/collapse_turns.hpp"
#include "engine/guidance/lane_processing.hpp"
#include "engine/guidance/post_processing.hpp"
#include "engine/guidance/verbosity_reduction.hpp"

#include "engine/internal_route_result.hpp"

#include "guidance/turn_instruction.hpp"

#include "util/coordinate.hpp"
#include "util/integer_range.hpp"
#include "util/json_util.hpp"

#include <bitset>
#include <iterator>
#include <map>
#include <vector>

namespace osrm::engine::api
{

class RouteAPI : public BaseAPI
{
  public:
    RouteAPI(const datafacade::BaseDataFacade &facade_, const RouteParameters &parameters_)
        : BaseAPI(facade_, parameters_), parameters(parameters_)
    {
    }

    void
    MakeResponse(const InternalManyRoutesResult &raw_routes,
                 const std::vector<PhantomNodeCandidates>
                     &waypoint_candidates, // all used coordinates, ignoring waypoints= parameter
                 osrm::engine::api::ResultT &response) const
    {
        BOOST_ASSERT(!raw_routes.routes.empty());

        auto &json_result = std::get<util::json::Object>(response);
        MakeResponse(raw_routes, waypoint_candidates, json_result);

    }

    void
    MakeResponse(const InternalManyRoutesResult &raw_routes,
                 const std::vector<PhantomNodeCandidates>
                     &waypoint_candidates, // all used coordinates, ignoring waypoints= parameter
                 util::json::Object &response) const
    {
        util::json::Array jsRoutes;

        for (const auto &route : raw_routes.routes)
        {
            if (!route.is_valid())
                continue;

            jsRoutes.values.push_back(MakeRoute(route.leg_endpoints,
                                                route.unpacked_path_segments,
                                                route.source_traversed_in_reverse,
                                                route.target_traversed_in_reverse));
        }

        if (!parameters.skip_waypoints)
        {
            response.values.emplace(
                "waypoints",
                BaseAPI::MakeWaypoints(waypointsAsRouted(raw_routes, waypoint_candidates)));
        }
        response.values.emplace("routes", std::move(jsRoutes));
        response.values.emplace("code", "Ok");
        auto data_timestamp = facade.GetTimestamp();
        if (!data_timestamp.empty())
        {
            response.values.emplace("data_version", data_timestamp);
        }
    }

  protected:
    /**
     * @brief Put the candidate the route actually set off from at the head of its list.
     *
     * A waypoint reports `candidates.front()`, which is right when every candidate for a
     * coordinate sits at the same snapped point -- the usual case, alternatives at one
     * intersection.  Snapping inside an open area breaks that assumption on purpose: the
     * candidates are the area's visible vertices, spread right across it, and only the
     * search knows which one the journey used.  Reporting the first would put the
     * waypoint somewhere the route never goes.
     *
     * The route carries the phantoms it used in `leg_endpoints`, so use those.  The list
     * is only reordered when it would change the reported location, which leaves every
     * ordinary route -- including the order names are joined in -- exactly as it was.
     */
    std::vector<PhantomNodeCandidates>
    waypointsAsRouted(const InternalManyRoutesResult &raw_routes,
                      const std::vector<PhantomNodeCandidates> &waypoint_candidates) const
    {
        const auto route = std::find_if(raw_routes.routes.begin(),
                                        raw_routes.routes.end(),
                                        [](const auto &r) { return r.is_valid(); });
        if (route == raw_routes.routes.end() ||
            route->leg_endpoints.size() + 1 != waypoint_candidates.size())
        {
            return waypoint_candidates;
        }

        auto candidates = waypoint_candidates;
        for (std::size_t i = 0; i < candidates.size(); ++i)
        {
            const auto &used = i == 0 ? route->leg_endpoints.front().source_phantom
                                      : route->leg_endpoints[i - 1].target_phantom;
            if (candidates[i].empty() || candidates[i].front().location == used.location)
            {
                continue;
            }
            auto found = std::find_if(candidates[i].begin(),
                                      candidates[i].end(),
                                      [&used](const PhantomNode &candidate)
                                      { return candidate.location == used.location; });
            if (found != candidates[i].end())
            {
                std::iter_swap(candidates[i].begin(), found);
            }
        }
        return candidates;
    }

    std::optional<util::json::Value>
    MakeGeometry(std::optional<std::vector<Coordinate>> &&geometry) const
    {
        std::optional<util::json::Value> json_geometry;
        if (geometry)
        {
            return MakeGeometry(*geometry);
        }
        return std::nullopt;
    }

    util::json::Value MakeGeometry(const std::vector<Coordinate> &geometry) const
    {
        util::json::Value json_geometry;
        auto begin = geometry.cbegin();
        auto end = geometry.cend();
        if (parameters.geometries == RouteParameters::GeometriesType::Polyline)
        {
            json_geometry = json::makePolyline<100000>(begin, end);
        }
        else if (parameters.geometries == RouteParameters::GeometriesType::Polyline6)
        {
            json_geometry = json::makePolyline<1000000>(begin, end);
        }
        else
        {
            BOOST_ASSERT(parameters.geometries == RouteParameters::GeometriesType::GeoJSON);
            json_geometry = json::makeGeoJSONGeometry(begin, end);
        }
        return json_geometry;
    }

    template <typename GetFn>
    util::json::Array GetAnnotations(const guidance::LegGeometry &leg, GetFn Get) const
    {
        util::json::Array annotations_store;
        annotations_store.values.reserve(leg.annotations.size());

        for (const auto &step : leg.annotations)
        {
            annotations_store.values.push_back(Get(step));
        }

        return annotations_store;
    }

    util::json::Object MakeRoute(const std::vector<PhantomEndpoints> &leg_endpoints,
                                 const std::vector<std::vector<PathData>> &unpacked_path_segments,
                                 const std::vector<bool> &source_traversed_in_reverse,
                                 const std::vector<bool> &target_traversed_in_reverse) const
    {
        auto legs_info = MakeLegs(leg_endpoints,
                                  unpacked_path_segments,
                                  source_traversed_in_reverse,
                                  target_traversed_in_reverse);
        std::vector<guidance::RouteLeg> &legs = legs_info.first;
        std::vector<guidance::LegGeometry> &leg_geometries = legs_info.second;

        auto route = guidance::assembleRoute(legs);
        std::optional<util::json::Value> json_overview = MakeGeometry(MakeOverview(leg_geometries));

        std::vector<util::json::Value> json_overview_by_legs;
        if (parameters.overview == RouteParameters::OverviewType::ByLegs)
        {
            json_overview_by_legs.reserve(leg_geometries.size());
            for (const auto &leg_geometry : leg_geometries)
            {
                json_overview_by_legs.emplace_back(MakeGeometry(leg_geometry.locations));
            }
        }

        std::vector<util::json::Value> step_geometries;
        const auto total_step_count =
            std::accumulate(legs.begin(),
                            legs.end(),
                            0,
                            [](const auto &v, const auto &leg) { return v + leg.steps.size(); });
        step_geometries.reserve(total_step_count);

        for (const auto idx : util::irange<std::size_t>(0UL, legs.size()))
        {
            auto &leg_geometry = leg_geometries[idx];

            std::transform(
                legs[idx].steps.begin(),
                legs[idx].steps.end(),
                std::back_inserter(step_geometries),
                [this, &leg_geometry](const guidance::RouteStep &step)
                {
                    if (parameters.geometries == RouteParameters::GeometriesType::Polyline)
                    {
                        return static_cast<util::json::Value>(json::makePolyline<100000>(
                            leg_geometry.locations.begin() + step.geometry_begin,
                            leg_geometry.locations.begin() + step.geometry_end));
                    }

                    if (parameters.geometries == RouteParameters::GeometriesType::Polyline6)
                    {
                        return static_cast<util::json::Value>(json::makePolyline<1000000>(
                            leg_geometry.locations.begin() + step.geometry_begin,
                            leg_geometry.locations.begin() + step.geometry_end));
                    }

                    BOOST_ASSERT(parameters.geometries == RouteParameters::GeometriesType::GeoJSON);
                    return static_cast<util::json::Value>(json::makeGeoJSONGeometry(
                        leg_geometry.locations.begin() + step.geometry_begin,
                        leg_geometry.locations.begin() + step.geometry_end));
                });
        }

        std::vector<util::json::Object> annotations;

        // To maintain support for uses of the old default constructors, we check
        // if annotations property was set manually after default construction
        auto requested_annotations = parameters.annotations_type;
        if (parameters.annotations &&
            (parameters.annotations_type == RouteParameters::AnnotationsType::None))
        {
            requested_annotations = RouteParameters::AnnotationsType::All;
        }

        if (requested_annotations != RouteParameters::AnnotationsType::None)
        {
            for (const auto idx : util::irange<std::size_t>(0UL, leg_geometries.size()))
            {
                auto &leg_geometry = leg_geometries[idx];
                util::json::Object annotation;

                // AnnotationsType uses bit flags, & operator checks if a property is set
                if (requested_annotations & RouteParameters::AnnotationsType::Speed)
                {
                    double prev_speed = 0;
                    annotation.values.emplace(
                        "speed",
                        GetAnnotations(leg_geometry,
                                       [&prev_speed](const guidance::LegGeometry::Annotation &anno)
                                       {
                                           if (anno.duration < std::numeric_limits<double>::min())
                                           {
                                               return prev_speed;
                                           }
                                           else
                                           {
                                               auto speed =
                                                   std::round(anno.distance / anno.duration * 10.) /
                                                   10.;
                                               prev_speed = speed;
                                               return util::json::clamp_float(speed);
                                           }
                                       }));
                }

                if (requested_annotations & RouteParameters::AnnotationsType::Duration)
                {
                    annotation.values.emplace(
                        "duration",
                        GetAnnotations(leg_geometry,
                                       [](const guidance::LegGeometry::Annotation &anno)
                                       { return anno.duration; }));
                }
                if (requested_annotations & RouteParameters::AnnotationsType::Distance)
                {
                    annotation.values.emplace(
                        "distance",
                        GetAnnotations(leg_geometry,
                                       [](const guidance::LegGeometry::Annotation &anno)
                                       { return anno.distance; }));
                }
                if (requested_annotations & RouteParameters::AnnotationsType::Weight)
                {
                    annotation.values.emplace(
                        "weight",
                        GetAnnotations(leg_geometry,
                                       [](const guidance::LegGeometry::Annotation &anno)
                                       { return anno.weight; }));
                }
                if (requested_annotations & RouteParameters::AnnotationsType::Datasources)
                {
                    annotation.values.emplace(
                        "datasources",
                        GetAnnotations(leg_geometry,
                                       [](const guidance::LegGeometry::Annotation &anno)
                                       { return anno.datasource; }));
                }
                if (requested_annotations & RouteParameters::AnnotationsType::Nodes)
                {
                    util::json::Array nodes;
                    nodes.values.reserve(leg_geometry.node_ids.size());
                    for (const auto node_id : leg_geometry.node_ids)
                    {
                        nodes.values.push_back(
                            static_cast<std::uint64_t>(facade.GetOSMNodeIDOfNode(node_id)));
                    }
                    annotation.values.emplace("nodes", std::move(nodes));
                }
                // Add any supporting metadata, if needed
                if (requested_annotations & RouteParameters::AnnotationsType::Datasources)
                {
                    const auto MAX_DATASOURCE_ID = 255u;
                    util::json::Object metadata;
                    util::json::Array datasource_names;
                    for (auto i = 0u; i < MAX_DATASOURCE_ID; i++)
                    {
                        const auto name = facade.GetDatasourceName(i);
                        // Length of 0 indicates the first empty name, so we can stop here
                        if (name.empty())
                            break;
                        datasource_names.values.push_back(std::string(facade.GetDatasourceName(i)));
                    }
                    metadata.values.emplace("datasource_names", datasource_names);
                    annotation.values.emplace("metadata", metadata);
                }

                annotations.push_back(std::move(annotation));
            }
        }

        auto result = json::makeRoute(route,
                                      json::makeRouteLegs(std::move(legs),
                                                          std::move(json_overview_by_legs),
                                                          std::move(step_geometries),
                                                          std::move(annotations)),
                                      std::move(json_overview),
                                      facade.GetWeightName());

        return result;
    }

    const RouteParameters &parameters;

    std::pair<std::vector<guidance::RouteLeg>, std::vector<guidance::LegGeometry>>
    MakeLegs(const std::vector<PhantomEndpoints> &leg_endpoints,
             const std::vector<std::vector<PathData>> &unpacked_path_segments,
             const std::vector<bool> &source_traversed_in_reverse,
             const std::vector<bool> &target_traversed_in_reverse) const
    {
        auto result =
            std::make_pair(std::vector<guidance::RouteLeg>(), std::vector<guidance::LegGeometry>());
        auto &legs = result.first;
        auto &leg_geometries = result.second;
        auto number_of_legs = leg_endpoints.size();
        legs.reserve(number_of_legs);
        leg_geometries.reserve(number_of_legs);

        for (auto idx : util::irange<std::size_t>(0UL, number_of_legs))
        {
            const auto &phantoms = leg_endpoints[idx];
            const auto &path_data = unpacked_path_segments[idx];

            const bool reversed_source = source_traversed_in_reverse[idx];
            const bool reversed_target = target_traversed_in_reverse[idx];

            auto leg = guidance::assembleLeg(facade,
                                             path_data,
                                             phantoms.source_phantom,
                                             phantoms.target_phantom,
                                             reversed_target);

            guidance::LegGeometry leg_geometry;

            // Generate additional geometry data if request includes turn-by-turn steps,
            // overview geometry or route geometry annotations.
            // Note that overview geometry and route geometry annotations can return different
            // results depending on whether turn-by-turn steps are also requested.
            if (parameters.steps || parameters.annotations ||
                parameters.overview != RouteParameters::OverviewType::False)
            {

                leg_geometry = guidance::assembleGeometry(BaseAPI::facade,
                                                          path_data,
                                                          phantoms.source_phantom,
                                                          phantoms.target_phantom,
                                                          reversed_source,
                                                          reversed_target);

                util::Log(logDEBUG) << "Assembling steps " << std::endl;
                if (parameters.steps)
                {
                    leg.summary = guidance::assembleSummary(
                        facade, path_data, phantoms.target_phantom, reversed_target);

                    auto steps = guidance::assembleSteps(BaseAPI::facade,
                                                         path_data,
                                                         leg_geometry,
                                                         phantoms.source_phantom,
                                                         phantoms.target_phantom,
                                                         reversed_source,
                                                         reversed_target);

                    // Apply maneuver overrides before any other post
                    // processing is performed
                    guidance::applyOverrides(BaseAPI::facade, steps, leg_geometry);

                    // Collapse segregated steps before others
                    const auto max_collapse_distance = BaseAPI::facade.GetMaxCollapseDistance();
                    steps = guidance::collapseSegregatedTurnInstructions(std::move(steps),
                                                                         max_collapse_distance);

                    /* Perform step-based post-processing.
                     *
                     * Using post-processing on basis of route-steps for a single leg at a time
                     * comes at the cost that we cannot count the correct exit for roundabouts.
                     * We can only emit the exit nr/intersections up to/starting at a part of the
                     *leg. If a roundabout is not terminated in a leg, we will end up with a
                     *enter-roundabout
                     * and exit-roundabout-nr where the exit nr is out of sync with the previous
                     *enter.
                     *
                     *         | S |
                     *         *   *
                     *  ----*        * ----
                     *                  T
                     *  ----*        * ----
                     *       V *   *
                     *         |   |
                     *         |   |
                     *
                     * Coming from S via V to T, we end up with the legs S->V and V->T. V-T will say
                     *to take the second exit, even though counting from S it would be the third.
                     * For S, we only emit `roundabout` without an exit number, showing that we
                     *enter a roundabout to find a via point. The same exit will be emitted, though,
                     *if we should start routing at S, making the overall response consistent.
                     *
                     * ⚠ CAUTION: order of post-processing steps is important
                     *    - handleRoundabouts must be called before collapseTurnInstructions that
                     *      expects post-processed roundabouts
                     */

                    guidance::trimShortSegments(steps, leg_geometry);
                    leg.steps = guidance::handleRoundabouts(std::move(steps));
                    leg.steps = guidance::collapseTurnInstructions(std::move(leg.steps),
                                                                   max_collapse_distance);
                    leg.steps = guidance::anticipateLaneChange(std::move(leg.steps));
                    leg.steps = guidance::buildIntersections(std::move(leg.steps));
                    leg.steps = guidance::suppressShortNameSegments(std::move(leg.steps));
                    leg.steps = guidance::assignRelativeLocations(std::move(leg.steps),
                                                                  leg_geometry,
                                                                  phantoms.source_phantom,
                                                                  phantoms.target_phantom);
                    leg_geometry = guidance::resyncGeometry(std::move(leg_geometry), leg.steps);
                }
            }

            leg_geometries.push_back(std::move(leg_geometry));
            legs.push_back(std::move(leg));
        }
        return result;
    }

    std::optional<std::vector<Coordinate>>
    MakeOverview(const std::vector<guidance::LegGeometry> &leg_geometries) const
    {
        std::optional<std::vector<Coordinate>> overview;
        if (parameters.overview != RouteParameters::OverviewType::False &&
            parameters.overview != RouteParameters::OverviewType::ByLegs)
        {
            const auto use_simplification =
                parameters.overview == RouteParameters::OverviewType::Simplified;
            BOOST_ASSERT(use_simplification ||
                         parameters.overview == RouteParameters::OverviewType::Full);

            overview = guidance::assembleOverview(leg_geometries, use_simplification);
        }
        return overview;
    }
};

} // namespace osrm::engine::api

#endif
