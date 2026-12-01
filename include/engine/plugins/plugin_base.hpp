#ifndef BASE_PLUGIN_HPP
#define BASE_PLUGIN_HPP

#include "engine/api/base_parameters.hpp"
#include "engine/api/base_result.hpp"
#include "engine/area_snapping.hpp"
#include "engine/datafacade/datafacade_base.hpp"
#include "engine/phantom_node.hpp"
#include "engine/routing_algorithms.hpp"
#include "engine/status.hpp"

#include "util/coordinate.hpp"

#include "util/integer_range.hpp"
#include "util/json_container.hpp"

#include <algorithm>
#include <format>
#include <iterator>
#include <string>
#include <utility>
#include <vector>

#include <util/log.hpp>

namespace osrm::engine::plugins
{

class BasePlugin
{
  protected:
    BasePlugin() = default;

    BasePlugin(const std::optional<double> default_radius_) : default_radius(default_radius_) {}

    bool CheckAllCoordinates(const std::vector<util::Coordinate> &coordinates) const
    {
        return !std::any_of(std::begin(coordinates),
                            std::end(coordinates),
                            [](const util::Coordinate coordinate)
                            { return !coordinate.IsValid(); });
    }

    bool CheckAlgorithms(const api::BaseParameters &params,
                         const RoutingAlgorithmsInterface &algorithms,
                         osrm::engine::api::ResultT &result) const
    {
        if (algorithms.IsValid())
        {
            return true;
        }

        if (!algorithms.HasExcludeFlags() && !params.exclude.empty())
        {
            Error("NotImplemented", "This algorithm does not support exclude flags.", result);
            return false;
        }
        if (algorithms.HasExcludeFlags() && !params.exclude.empty())
        {
            Error("InvalidValue", "Exclude flag combination is not supported.", result);
            return false;
        }

        BOOST_ASSERT_MSG(false,
                         "There are only two reasons why the algorithm interface can be invalid.");
        return false;
    }

    struct ErrorRenderer
    {
        std::string code;
        std::string message;

        ErrorRenderer(std::string code, std::string message)
            : code(std::move(code)), message(std::move(message)) {};

        void operator()(util::json::Object &json_result)
        {
            json_result.values["code"] = code;
            json_result.values["message"] = message;
        };
        void operator()(std::string &str_result)
        { str_result = std::format("code={} message={}", code, message); };
    };

    Status Error(const std::string &code,
                 const std::string &message,
                 osrm::engine::api::ResultT &result) const
    {
        std::visit(ErrorRenderer(code, message), result);
        return Status::Error;
    }

    // Decides whether to use the phantom candidates from big or small components if both are found.
    std::vector<PhantomNodeCandidates>
    SnapPhantomNodes(const std::vector<PhantomCandidateAlternatives> &alternatives_list) const
    { return selectPhantomNodes<false>(alternatives_list); }

    std::vector<PhantomNodeCandidates>
    SnapPhantomNodes(std::vector<PhantomCandidateAlternatives> &&alternatives_list) const
    {
        auto owned_alternatives = std::move(alternatives_list);
        return selectPhantomNodes<true>(owned_alternatives);
    }

    // Falls back to default_radius for non-set radii
    std::vector<std::vector<PhantomNodeWithDistance>>
    GetPhantomNodesInRange(const datafacade::BaseDataFacade &facade,
                           const api::BaseParameters &parameters,
                           const std::vector<double> &radiuses,
                           bool use_all_edges = false) const
    {
        std::vector<std::vector<PhantomNodeWithDistance>> phantom_nodes(
            parameters.coordinates.size());
        BOOST_ASSERT(radiuses.size() == parameters.coordinates.size());

        const bool use_bearings = !parameters.bearings.empty();
        const bool use_approaches = !parameters.approaches.empty();

        for (const auto i : util::irange<std::size_t>(0UL, parameters.coordinates.size()))
        {
            phantom_nodes[i] = facade.NearestPhantomNodesInRange(
                parameters.coordinates[i],
                radiuses[i],
                use_bearings ? parameters.bearings[i] : std::nullopt,
                use_approaches && parameters.approaches[i] ? parameters.approaches[i].value()
                                                           : engine::Approach::UNRESTRICTED,
                use_all_edges);
        }

        return phantom_nodes;
    }

    std::vector<std::vector<PhantomNodeWithDistance>>
    GetPhantomNodes(const datafacade::BaseDataFacade &facade,
                    const api::BaseParameters &parameters,
                    size_t number_of_results) const
    {
        std::vector<std::vector<PhantomNodeWithDistance>> phantom_nodes(
            parameters.coordinates.size());

        const bool use_bearings = !parameters.bearings.empty();
        const bool use_radiuses = !parameters.radiuses.empty();
        const bool use_approaches = !parameters.approaches.empty();

        BOOST_ASSERT(parameters.IsValid());
        for (const auto i : util::irange<std::size_t>(0UL, parameters.coordinates.size()))
        {
            phantom_nodes[i] = facade.NearestPhantomNodes(
                parameters.coordinates[i],
                number_of_results,
                use_radiuses ? parameters.radiuses[i] : default_radius,
                use_bearings ? parameters.bearings[i] : std::nullopt,
                use_approaches && parameters.approaches[i] ? parameters.approaches[i].value()
                                                           : engine::Approach::UNRESTRICTED);

            // we didn't find a fitting node, return error
            if (phantom_nodes[i].empty())
            {
                continue;
            }
        }
        return phantom_nodes;
    }

    std::vector<PhantomCandidateAlternatives>
    GetPhantomNodes(const datafacade::BaseDataFacade &facade,
                    const api::BaseParameters &parameters) const
    {
        std::vector<PhantomCandidateAlternatives> alternatives(parameters.coordinates.size());

        BOOST_ASSERT(parameters.IsValid());
        for (std::size_t i = 0; i < parameters.coordinates.size(); ++i)
        {
            alternatives[i] = GetPhantomNode(facade, parameters, i, parameters.coordinates[i]);

            // we didn't find a fitting node, return error
            if (alternatives[i].first.empty())
            {
                // This ensures the list of phantom nodes only consists of valid nodes.
                // We can use this on the call-site to detect an error.
                alternatives.pop_back();
                break;
            }

            BOOST_ASSERT(!alternatives[i].first.empty());
        }
        return alternatives;
    }

    PhantomCandidateAlternatives GetPhantomNode(const datafacade::BaseDataFacade &facade,
                                                const api::BaseParameters &parameters,
                                                std::size_t i,
                                                util::Coordinate coordinate) const
    {
        const auto approach = !parameters.approaches.empty() && parameters.approaches[i]
                                  ? *parameters.approaches[i]
                                  : engine::Approach::UNRESTRICTED;
        const auto role = i + 1 == parameters.coordinates.size() ? area::ApproachRole::Arrival
                          : i == 0                               ? area::ApproachRole::Departure
                                                                 : area::ApproachRole::Via;
        if (auto in_area = area::SnapInsideOpenArea(facade, coordinate, approach, role))
            return {std::move(*in_area), PhantomNodeCandidates{}};

        return facade.NearestCandidatesWithAlternativeFromBigComponent(
            coordinate,
            parameters.radiuses.empty() ? default_radius : parameters.radiuses[i],
            parameters.bearings.empty() ? std::nullopt : parameters.bearings[i],
            approach,
            parameters.snapping == api::BaseParameters::SnappingType::Any);
    }

    std::string
    MissingPhantomErrorMessage(const std::vector<PhantomCandidateAlternatives> &alternatives,
                               const std::vector<util::Coordinate> &coordinates) const
    {
        BOOST_ASSERT(alternatives.size() < coordinates.size());
        auto mismatch =
            std::mismatch(alternatives.begin(),
                          alternatives.end(),
                          coordinates.begin(),
                          coordinates.end(),
                          [](const auto &candidates_pair, const auto &coordinate)
                          {
                              return std::any_of(candidates_pair.first.begin(),
                                                 candidates_pair.first.end(),
                                                 [&](const auto &phantom)
                                                 { return phantom.input_location == coordinate; });
                          });
        std::size_t missing_index = std::distance(alternatives.begin(), mismatch.first);
        return std::string("Could not find a matching segment for coordinate ") +
               std::to_string(missing_index);
    }

    const std::optional<double> default_radius;

  private:
    template <bool move_candidates, typename AlternativesList>
    static std::vector<PhantomNodeCandidates>
    selectPhantomNodes(AlternativesList &alternatives_list)
    {
        const auto no_alternatives = std::ranges::all_of(alternatives_list,
                                                         [](const auto &alternatives)
                                                         { return alternatives.second.empty(); });
        const auto all_in_same_tiny_component = [&]
        {
            // Look for a tiny component shared by the closest candidates at every waypoint.
            return std::ranges::any_of(
                alternatives_list.front().first,
                [&](const PhantomNode &phantom)
                {
                    if (!phantom.component.is_tiny)
                        return false;
                    const auto component_id = phantom.component.id;
                    return std::all_of(
                        std::next(alternatives_list.begin()),
                        alternatives_list.end(),
                        [component_id](const auto &alternatives)
                        { return candidatesHaveComponent(alternatives.first, component_id); });
                });
        };
        const auto use_closest = no_alternatives || all_in_same_tiny_component();

        std::vector<PhantomNodeCandidates> snapped_phantoms;
        snapped_phantoms.reserve(alternatives_list.size());
        for (auto &alternatives : alternatives_list)
        {
            auto &selected = use_closest || alternatives.second.empty() ? alternatives.first
                                                                        : alternatives.second;
            if constexpr (move_candidates)
                snapped_phantoms.push_back(std::move(selected));
            else
                snapped_phantoms.push_back(selected);
        }
        return snapped_phantoms;
    }
};
} // namespace osrm::engine::plugins

#endif /* BASE_PLUGIN_HPP */
