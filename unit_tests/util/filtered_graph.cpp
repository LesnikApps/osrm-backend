#include "util/filtered_graph.hpp"

#include "contractor/query_graph.hpp"

#include <array>
#include <limits>
#include <vector>

#include <boost/test/unit_test.hpp>

namespace osrm::test
{
BOOST_AUTO_TEST_SUITE(filtered_graph)

BOOST_AUTO_TEST_CASE(packed_filters_keep_order_and_ignore_padding)
{
    using Graph = contractor::QueryGraphView;
    using Word = util::vector_view<bool>::Word;
    std::array<Graph::NodeArrayEntry, 4> nodes{{{0}, {66}, {66}, {66}}};
    std::array<Graph::EdgeArrayEntry, 66> edges;
    for (auto &edge : edges)
    {
        edge.target = 0;
        edge.data.weight = EdgeWeight{1};
        edge.data.forward = true;
    }
    for (const auto index : {63, 64, 65})
    {
        edges[index].target = 1;
        edges[index].data.weight = EdgeWeight{3};
    }
    edges[63].data.forward = false;

    const Graph graph({nodes.data(), nodes.size()}, {edges.data(), edges.size()});
    std::array<Word, 2> words{std::numeric_limits<Word>::max(), 3};
    const util::vector_view<bool> all(words.data(), edges.size());
    BOOST_CHECK(all.all());
    const util::FilteredGraphView<Graph> unfiltered(graph, all);
    const auto forward = [](const auto &data) { return data.forward; };
    BOOST_CHECK_EQUAL(unfiltered.GetOutDegree(0), 66);
    BOOST_CHECK_EQUAL(unfiltered.GetOutDegree(1), 0);
    BOOST_CHECK_EQUAL(unfiltered.FindEdge(0, 1), 63);
    BOOST_CHECK_EQUAL(unfiltered.FindSmallestEdge(0, 1, forward), 64);
    BOOST_CHECK_EQUAL(unfiltered.FindSmallestEdge<true>(0, 1, forward), 64);
    BOOST_CHECK_EQUAL(unfiltered.FindSmallestEdge<true>(0, 2, forward), SPECIAL_EDGEID);

    std::array<Word, 2> filtered_words{words[0], 2};
    const util::vector_view<bool> partial(filtered_words.data(), edges.size());
    BOOST_CHECK(!partial.all());
    const util::FilteredGraphView<Graph> filtered(graph, partial);
    BOOST_CHECK_EQUAL(filtered.GetOutDegree(0), 65);
    BOOST_CHECK_EQUAL(filtered.FindSmallestEdge(0, 1, forward), 65);
    BOOST_CHECK_EQUAL(filtered.FindSmallestEdge<true>(0, 1, forward), 65);
    const auto adjacent = filtered.GetAdjacentEdgeRange(0);
    const std::vector<EdgeID> edge_ids(adjacent.begin(), adjacent.end());
    BOOST_REQUIRE_EQUAL(edge_ids.size(), 65);
    BOOST_CHECK_EQUAL(edge_ids[63], 63);
    BOOST_CHECK_EQUAL(edge_ids[64], 65);
}

BOOST_AUTO_TEST_SUITE_END()
} // namespace osrm::test
