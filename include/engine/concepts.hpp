#ifndef OSRM_ENGINE_CONCEPTS_HPP
#define OSRM_ENGINE_CONCEPTS_HPP

#include "engine/algorithm.hpp"
#include <concepts>

namespace osrm::engine::routing_algorithms
{

template <typename T>
concept RoutingAlgorithm = std::same_as<T, ch::Algorithm>;

} // namespace osrm::engine::routing_algorithms

#endif // OSRM_ENGINE_CONCEPTS_HPP
