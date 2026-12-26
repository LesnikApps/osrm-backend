#include "engine/routing_algorithms/many_to_many.hpp"

#include "contractor/query_graph.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <boost/test/unit_test.hpp>

namespace osrm::test
{
namespace
{
using Graph = contractor::QueryGraphView;
using Edge = Graph::EdgeArrayEntry;
using Facade = engine::routing_algorithms::CHGraphFacade;

struct TableData final : engine::datafacade::ContiguousBlockAllocator
{
    TableData(std::vector<Graph::NodeArrayEntry> node_entries, std::vector<Edge> edge_entries)
        : nodes(std::move(node_entries)), edges(std::move(edge_entries))
    {
        std::vector<storage::SharedDataIndex::AllocatedRegion> regions;
        auto add_block =
            [&](const std::string &name, void *data, std::size_t count, std::size_t size)
        {
            auto layout = std::make_unique<storage::TarDataLayout>();
            layout->SetBlock("/ch/metrics/duration" + name, {count, size, 0});
            regions.push_back({data, std::move(layout)});
        };
        add_block("/contracted_graph/node_array",
                  nodes.data(),
                  nodes.size(),
                  nodes.size() * sizeof(nodes[0]));
        add_block("/contracted_graph/edge_array",
                  edges.data(),
                  edges.size(),
                  edges.size() * sizeof(edges[0]));
        add_block("/exclude/0/edge_filter", &filter, edges.size(), sizeof(filter));
        index = storage::SharedDataIndex(std::move(regions));
    }

    const storage::SharedDataIndex &GetIndex() override { return index; }

    std::vector<Graph::NodeArrayEntry> nodes;
    std::vector<Edge> edges;
    std::uint64_t filter = std::numeric_limits<std::uint64_t>::max();
    storage::SharedDataIndex index;
};

Edge edgeTo(NodeID target, int weight, int duration, float distance, bool forward = true)
{
    return {target,
            {0,
             false,
             EdgeWeight{weight},
             EdgeDuration{duration},
             EdgeDistance{distance},
             forward,
             !forward}};
}

engine::PhantomNode phantom(NodeID node, int weight, int duration, float distance)
{
    engine::PhantomNode seed;
    seed.forward_segment_id = {node, true};
    return engine::PhantomNode(seed,
                               ComponentID{0, false},
                               EdgeWeight{weight},
                               EdgeWeight{0},
                               EdgeWeight{0},
                               EdgeWeight{0},
                               EdgeDistance{distance},
                               EdgeDistance{0},
                               EdgeDistance{0},
                               EdgeDistance{0},
                               EdgeDuration{duration},
                               EdgeDuration{0},
                               EdgeDuration{0},
                               EdgeDuration{0},
                               true,
                               true,
                               false,
                               false,
                               {},
                               {},
                               0);
}
} // namespace

BOOST_AUTO_TEST_SUITE(ch_tables)

BOOST_AUTO_TEST_CASE(loop_retains_independent_minima_and_first_duration_tie)
{
    auto data = std::make_shared<TableData>(std::vector<Graph::NodeArrayEntry>{{0}, {4}},
                                            std::vector<Edge>{edgeTo(0, 11, 22, 100),
                                                              edgeTo(0, 25, 6, 20),
                                                              edgeTo(0, 25, 6, 10),
                                                              edgeTo(0, 1, 1, 1, false)});
    const Facade facade(std::move(data), "duration", 0);
    auto source = phantom(0, 12, 8, 15);
    auto target = phantom(0, 2, 2, 3);
    source.approach_weight = target.approach_weight = EdgeWeight{20};
    source.approach_duration = target.approach_duration = EdgeDuration{4};
    source.approach_distance = target.approach_distance = EdgeDistance{5};
    auto too_far = source;
    too_far.forward_weight = EdgeWeight{20};

    const std::vector<engine::PhantomNodeCandidates> candidates{{source}, {target}, {too_far}};
    for (const bool calculate_distance : {true, false, true})
    {
        const auto [durations, distances] = engine::routing_algorithms::manyToManySearch(
            facade, candidates, {0, 2}, {1}, calculate_distance);
        BOOST_REQUIRE_EQUAL(durations.size(), 2);
        BOOST_CHECK_EQUAL(durations[0], EdgeDuration{8});
        BOOST_CHECK_EQUAL(durations[1], MAXIMAL_EDGE_DURATION);
        if (calculate_distance)
        {
            BOOST_REQUIRE_EQUAL(distances.size(), 2);
            BOOST_CHECK_EQUAL(distances[0], EdgeDistance{18});
            BOOST_CHECK_EQUAL(distances[1], MAXIMAL_EDGE_DISTANCE);
        }
        else
        {
            BOOST_CHECK(distances.empty());
        }
    }
}

BOOST_AUTO_TEST_CASE(each_source_gets_fresh_weights_for_every_target)
{
    auto data = std::make_shared<TableData>(
        std::vector<Graph::NodeArrayEntry>{{0}, {2}, {2}, {2}},
        std::vector<Edge>{edgeTo(1, 10, 20, 100), edgeTo(2, 15, 30, 200)});
    const Facade facade(std::move(data), "duration", 0);
    const std::vector<engine::PhantomNodeCandidates> candidates{{phantom(0, 5, 8, 15)},
                                                                {phantom(0, 0, 0, 0)},
                                                                {phantom(1, 0, 0, 0)},
                                                                {phantom(2, 0, 0, 0)}};
    const std::vector<EdgeDuration> expected_times{{22}, {12}, {30}, {20}};
    const std::vector<EdgeDistance> expected_distances{{185}, {85}, {200}, {100}};
    for (const bool calculate_distance : {false, true})
    {
        const auto [durations, distances] = engine::routing_algorithms::manyToManySearch(
            facade, candidates, {0, 1}, {3, 2}, calculate_distance);
        BOOST_CHECK_EQUAL_COLLECTIONS(
            durations.begin(), durations.end(), expected_times.begin(), expected_times.end());
        if (calculate_distance)
            BOOST_CHECK_EQUAL_COLLECTIONS(distances.begin(),
                                          distances.end(),
                                          expected_distances.begin(),
                                          expected_distances.end());
        else
            BOOST_CHECK(distances.empty());
    }
}

BOOST_AUTO_TEST_CASE(relaxation_uses_duration_for_equal_weight_and_retains_exact_ties)
{
    auto data = std::make_shared<TableData>(std::vector<Graph::NodeArrayEntry>{{0}, {4}, {4}},
                                            std::vector<Edge>{edgeTo(1, 10, 20, 100),
                                                              edgeTo(1, 10, 7, 101),
                                                              edgeTo(1, 10, 7, 50),
                                                              edgeTo(1, 11, 1, 1)});
    const Facade facade(std::move(data), "duration", 0);
    const std::vector<engine::PhantomNodeCandidates> candidates{{phantom(0, 0, 0, 0)},
                                                                {phantom(1, 0, 0, 0)}};
    const auto [durations, distances] =
        engine::routing_algorithms::manyToManySearch(facade, candidates, {0}, {1}, true);
    BOOST_REQUIRE_EQUAL(durations.size(), 1);
    BOOST_REQUIRE_EQUAL(distances.size(), 1);
    BOOST_CHECK_EQUAL(durations[0], EdgeDuration{7});
    BOOST_CHECK_EQUAL(distances[0], EdgeDistance{101});
}

BOOST_AUTO_TEST_SUITE_END()
} // namespace osrm::test
