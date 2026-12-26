#ifndef OSRM_ENGINE_ROUTING_ALGORITHM_HPP
#define OSRM_ENGINE_ROUTING_ALGORITHM_HPP

#include "engine/algorithm.hpp"
#include "engine/concepts.hpp"
#include "engine/internal_route_result.hpp"
#include "engine/phantom_node.hpp"
#include "engine/routing_algorithms/direct_shortest_path.hpp"
#include "engine/routing_algorithms/many_to_many.hpp"
#include "engine/routing_algorithms/shortest_path.hpp"

#include <numeric>
#include <type_traits>

namespace osrm::engine
{

template <routing_algorithms::RoutingAlgorithm Algorithm> class RoutingAlgorithms;

class RoutingAlgorithmsInterface
{
  public:
    virtual ~RoutingAlgorithmsInterface() = default;

    virtual InternalRouteResult
    ShortestPathSearch(const std::vector<PhantomNodeCandidates> &waypoint_candidates,
                       const std::optional<bool> continue_straight_at_waypoint) const = 0;

    virtual InternalRouteResult
    DirectShortestPathSearch(const PhantomEndpointCandidates &endpoint_candidates) const = 0;

    virtual std::pair<std::vector<EdgeDuration>, std::vector<EdgeDistance>>
    ManyToManySearch(const std::vector<PhantomNodeCandidates> &candidates_list,
                     const std::vector<std::size_t> &source_indices,
                     const std::vector<std::size_t> &target_indices,
                     const bool calculate_distance) const = 0;

    virtual const DataFacadeBase &GetFacade() const = 0;
    virtual const RoutingAlgorithms<routing_algorithms::ch::Algorithm> *GetCHAlgorithms() const
    { return nullptr; }

    virtual bool HasShortestPathSearch() const = 0;
    virtual bool HasDirectShortestPathSearch() const = 0;
    virtual bool HasManyToManySearch() const = 0;
    virtual bool SupportsDistanceAnnotationType() const = 0;
    virtual bool HasExcludeFlags() const = 0;
    virtual bool IsValid() const = 0;
};

// Short-lived object passed to each plugin in request to wrap routing algorithms
template <routing_algorithms::RoutingAlgorithm Algorithm>
class RoutingAlgorithms final : public RoutingAlgorithmsInterface
{
  public:
    RoutingAlgorithms(SearchEngineData<Algorithm> &heaps,
                      std::shared_ptr<const DataFacade<Algorithm>> facade)
        : heaps(heaps), facade(std::move(facade))
    {
    }

    virtual ~RoutingAlgorithms() override = default;

    InternalRouteResult ShortestPathSearch(
        const std::vector<PhantomNodeCandidates> &waypoint_candidates,
        const std::optional<bool> continue_straight_at_waypoint) const final override;

    InternalRouteResult DirectShortestPathSearch(
        const PhantomEndpointCandidates &endpoint_candidates) const final override;

    std::pair<std::vector<EdgeDuration>, std::vector<EdgeDistance>>
    ManyToManySearch(const std::vector<PhantomNodeCandidates> &candidates_list,
                     const std::vector<std::size_t> &source_indices,
                     const std::vector<std::size_t> &target_indices,
                     const bool calculate_distance) const final override;

    const DataFacadeBase &GetFacade() const final override { return *facade; }

    const RoutingAlgorithms<routing_algorithms::ch::Algorithm> *
    GetCHAlgorithms() const final override
    {
        if constexpr (std::is_same_v<Algorithm, routing_algorithms::ch::Algorithm>)
            return this;
        else
            return nullptr;
    }

    const DataFacade<Algorithm> &GetAlgorithmFacade() const { return *facade; }

    PackedRouteResult
    PackedShortestPathSearch(const std::vector<PhantomNodeCandidates> &waypoint_candidates,
                             std::optional<bool> continue_straight_at_waypoint) const
        requires std::is_same_v<Algorithm, routing_algorithms::ch::Algorithm>
    {
        if (waypoint_candidates.size() == 2)
            return routing_algorithms::directPackedShortestPathSearch(
                heaps, *facade, {waypoint_candidates[0], waypoint_candidates[1]});
        return packedViaPathSearch(waypoint_candidates, continue_straight_at_waypoint);
    }

    PackedRouteResult
    packedViaPathSearch(const std::vector<PhantomNodeCandidates> &waypoint_candidates,
                        std::optional<bool> continue_straight_at_waypoint) const
        requires std::is_same_v<Algorithm, routing_algorithms::ch::Algorithm>
    {
        return routing_algorithms::packedShortestPathSearch(
            heaps, *facade, waypoint_candidates, continue_straight_at_waypoint);
    }

    bool HasShortestPathSearch() const final override
    { return routing_algorithms::HasShortestPathSearch<Algorithm>::value; }

    bool HasDirectShortestPathSearch() const final override
    { return routing_algorithms::HasDirectShortestPathSearch<Algorithm>::value; }

    bool HasManyToManySearch() const final override
    { return routing_algorithms::HasManyToManySearch<Algorithm>::value; }

    bool SupportsDistanceAnnotationType() const final override
    { return routing_algorithms::SupportsDistanceAnnotationType<Algorithm>::value; }

    bool HasExcludeFlags() const final override
    { return routing_algorithms::HasExcludeFlags<Algorithm>::value; }

    bool IsValid() const final override { return static_cast<bool>(facade); }

  private:
    SearchEngineData<Algorithm> &heaps;
    std::shared_ptr<const DataFacade<Algorithm>> facade;
};

template <routing_algorithms::RoutingAlgorithm Algorithm>
InternalRouteResult RoutingAlgorithms<Algorithm>::ShortestPathSearch(
    const std::vector<PhantomNodeCandidates> &waypoint_candidates,
    const std::optional<bool> continue_straight_at_waypoint) const
{
    return routing_algorithms::shortestPathSearch(
        heaps, *facade, waypoint_candidates, continue_straight_at_waypoint);
}

template <routing_algorithms::RoutingAlgorithm Algorithm>
InternalRouteResult RoutingAlgorithms<Algorithm>::DirectShortestPathSearch(
    const PhantomEndpointCandidates &endpoint_candidates) const
{ return routing_algorithms::directShortestPathSearch(heaps, *facade, endpoint_candidates); }

template <routing_algorithms::RoutingAlgorithm Algorithm>
std::pair<std::vector<EdgeDuration>, std::vector<EdgeDistance>>
RoutingAlgorithms<Algorithm>::ManyToManySearch(
    const std::vector<PhantomNodeCandidates> &candidates_list,
    const std::vector<std::size_t> &_source_indices,
    const std::vector<std::size_t> &_target_indices,
    const bool calculate_distance) const
{
    BOOST_ASSERT(!candidates_list.empty());

    auto source_indices = _source_indices;
    auto target_indices = _target_indices;

    if (source_indices.empty())
    {
        source_indices.resize(candidates_list.size());
        std::iota(source_indices.begin(), source_indices.end(), 0);
    }
    if (target_indices.empty())
    {
        target_indices.resize(candidates_list.size());
        std::iota(target_indices.begin(), target_indices.end(), 0);
    }

    if constexpr (std::is_same_v<Algorithm, routing_algorithms::ch::Algorithm>)
        return routing_algorithms::manyToManySearch(
            *facade, candidates_list, source_indices, target_indices, calculate_distance);
    else
        return routing_algorithms::manyToManySearch(
            heaps, *facade, candidates_list, source_indices, target_indices, calculate_distance);
}

} // namespace osrm::engine

#endif
