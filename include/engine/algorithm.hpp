#ifndef OSRM_ENGINE_ALGORITHM_HPP
#define OSRM_ENGINE_ALGORITHM_HPP

namespace osrm::engine::routing_algorithms
{

// Contraction Hierarchies
namespace ch
{
struct Algorithm final
{
};
} // namespace ch
// Algorithm names
template <typename AlgorithmT> const char *name();
template <> inline const char *name<ch::Algorithm>() { return "CH"; }

// Algorithm identifier
template <typename AlgorithmT> const char *identifier();
template <> inline const char *identifier<ch::Algorithm>() { return "ch"; }

} // namespace osrm::engine::routing_algorithms

#endif
