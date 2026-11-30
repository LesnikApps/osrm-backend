#ifndef OSRM_CONTRACTOR_QUERY_GRAPH_HPP
#define OSRM_CONTRACTOR_QUERY_GRAPH_HPP

#include "contractor/query_edge.hpp"

#include "util/static_graph.hpp"
#include "util/typedefs.hpp"

namespace osrm::contractor
{

namespace detail
{
template <storage::Ownership Ownership>
using QueryGraph = util::StaticGraph<QueryEdge::EdgeData, Ownership>;
} // namespace detail

using QueryGraph = detail::QueryGraph<storage::Ownership::Container>;
using QueryGraphView = detail::QueryGraph<storage::Ownership::View>;
using DurationGraphView = util::StaticGraph<DurationEdgeData, storage::Ownership::View>;
static_assert(sizeof(DurationGraphView::EdgeArrayEntry) == 16);

inline constexpr auto DURATION_EDGE_ARRAY = "/contracted_graph/edge_array16";
#ifdef DUDELKA_CH_MMAP_ONLY
using RuntimeQueryGraphView = DurationGraphView;
inline constexpr auto RUNTIME_EDGE_ARRAY = DURATION_EDGE_ARRAY;
#else
using RuntimeQueryGraphView = QueryGraphView;
inline constexpr auto RUNTIME_EDGE_ARRAY = "/contracted_graph/edge_array";
#endif
} // namespace osrm::contractor

#endif // QUERYEDGE_HPP
