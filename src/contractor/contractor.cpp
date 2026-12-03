#include "contractor/contractor.hpp"
#include "contractor/files.hpp"
#include "contractor/graph_contractor.hpp"
#include "contractor/graph_contractor_adaptors.hpp"
#include "contractor/metric_validation.hpp"
#include "contractor/rql_index.hpp"
#include "extractor/files.hpp"

#include "storage/storage.hpp"

#include "updater/updater.hpp"

#include "util/exclude_flag.hpp"
#include "util/log.hpp"
#include "util/timing_util.hpp"
#include "util/typedefs.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include <tbb/global_control.h>

namespace osrm::contractor
{
#ifdef DUDELKA_CH_MMAP_ONLY
namespace
{
void writeDurationGraph(const std::filesystem::path &path,
                        const QueryGraph &graph,
                        const std::vector<std::vector<bool>> &filters,
                        std::uint32_t connectivity_checksum,
                        const guidance::QueryTurnData &turns,
                        const std::vector<extractor::EdgeBasedEdge> *rql_edges)
{
    for (const auto edge : util::irange(0u, graph.GetNumberOfEdges()))
    {
        const auto &data = graph.GetEdgeData(edge);
        if (alias_cast<EdgeDuration>(data.weight) != data.GetDuration() ||
            data.turn_id > DurationEdgeData::MAX_TURN_ID)
            throw util::exception("CH edge cannot be represented in the duration-only format: " +
                                  std::to_string(edge));
    }

    storage::tar::FileWriter writer{path, storage::tar::FileWriter::GenerateFingerprint};
    writer.WriteElementCount64("/ch/connectivity_checksum", 1);
    writer.WriteFrom("/ch/connectivity_checksum", connectivity_checksum);
    const std::string metric = "/ch/metrics/duration";
    using Node = DurationGraphView::NodeArrayEntry;
    using Edge = DurationGraphView::EdgeArrayEntry;
    const auto write_array =
        [&]<typename Record>(const std::string &name, std::size_t count, auto make_record)
    {
        writer.WriteElementCount64(name, count);
        writer.WriteBatches<Record>(name,
                                    count,
                                    [&](auto write)
                                    {
                                        std::array<Record, 4096> batch;
                                        for (std::size_t first = 0; first < count;
                                             first += batch.size())
                                        {
                                            const auto size = std::min(batch.size(), count - first);
                                            for (std::size_t i = 0; i < size; ++i)
                                                batch[i] = make_record(first + i);
                                            write(std::span<const Record>{batch.data(), size});
                                        }
                                    });
    };
    write_array.template operator()<Node>(metric + "/contracted_graph/node_array",
                                          std::size_t{graph.GetNumberOfNodes()} + 1,
                                          [&](NodeID node)
                                          {
                                              return Node{node == graph.GetNumberOfNodes()
                                                              ? graph.GetNumberOfEdges()
                                                              : graph.BeginEdges(node)};
                                          });
    write_array.template operator()<Edge>(metric + DURATION_EDGE_ARRAY,
                                          graph.GetNumberOfEdges(),
                                          [&](EdgeID edge)
                                          {
                                              const auto &data = graph.GetEdgeData(edge);
                                              return Edge{graph.GetTarget(edge),
                                                          {data.turn_id,
                                                           data.shortcut,
                                                           data.forward,
                                                           data.backward,
                                                           data.weight,
                                                           data.distance}};
                                          });

    for (std::size_t i = 0; i < filters.size(); ++i)
    {
        const auto name = metric + "/exclude/" + std::to_string(i) + "/edge_filter";
        const auto &filter = filters[i];
        if (std::ranges::all_of(filter, [](bool enabled) { return enabled; }))
            storage::serialization::write(writer, name, std::vector<bool>{});
        else
            storage::serialization::write(writer, name, filter);
    }
    turns.write(writer, "/ch", true);
    if (rql_edges)
        writeRqlIndex(writer, graph.GetNumberOfNodes(), *rql_edges);
    writer.Close();
}
} // namespace
#endif

int Contractor::Run()
{
    if (config.rql_index)
    {
#ifdef DUDELKA_CH_MMAP_ONLY
        if (!config.updater_config.segment_speed_lookup_paths.empty() ||
            !config.updater_config.turn_penalty_lookup_paths.empty() ||
            config.updater_config.valid_now)
            throw util::exception("RQL v1 requires static extraction metrics");
#else
        throw util::exception("RQL indexing requires DUDELKA_CH_MMAP_ONLY");
#endif
    }
    tbb::global_control gc(tbb::global_control::max_allowed_parallelism,
                           config.requested_num_threads);

    TIMER_START(preparing);

    {
        util::Log() << "Reading node weights.";
        std::vector<EdgeWeight> node_weights;
        extractor::files::readEdgeBasedNodeWeights(config.GetPath(".osrm.enw"), node_weights);
        util::Log() << "Done reading node weights.";

        util::Log() << "Loading edge-expanded graph representation";

        std::vector<extractor::EdgeBasedEdge> edge_based_edge_list;

        auto updater_config = config.updater_config;
        updater_config.output_path = config.output_path;
        extractor::ProfileProperties properties;
        extractor::files::readProfileProperties(config.GetPath(".osrm.properties"), properties);
#ifdef DUDELKA_CH_MMAP_ONLY
        if (std::string_view(properties.GetWeightName()) != "duration" ||
            properties.weight_precision != 1)
            throw util::exception(
                "Duration-only CH requires weight_name=duration and weight_precision=1");
#endif
        updater::Updater updater(updater_config);
        std::uint32_t connectivity_checksum = 0;
        EdgeID number_of_edge_based_nodes = updater.LoadAndUpdateEdgeExpandedGraph(
            edge_based_edge_list, node_weights, connectivity_checksum);

#ifdef DUDELKA_CH_MMAP_ONLY
        {
            storage::tar::FileReader reader(config.GetPath(".osrm.ebg_nodes"),
                                            storage::tar::FileReader::VerifyFingerprint);
            if (!reader.HasEntry(storage::NODE_CONNECTIVITY_CHECKSUM))
                throw util::exception("Missing edge-based node connectivity checksum; re-extract "
                                      "or partition before contracting");
            std::uint32_t node_checksum;
            reader.ReadInto(storage::NODE_CONNECTIVITY_CHECKSUM, node_checksum);
            if (node_checksum != connectivity_checksum)
                throw util::exception(
                    "Connectivity checksum in .osrm.ebg_nodes does not match .osrm.ebg");
        }
        auto turns = guidance::makeQueryTurnData(updater_config, connectivity_checksum, true);
        const auto geometry_path = updater_config.segment_speed_lookup_paths.empty()
                                       ? updater_config.GetPath(".osrm.geometry")
                                       : updater_config.GetOutputPath(".osrm.geometry");
        if (checkSegmentMetrics(geometry_path).mismatches != 0)
            throw util::exception(
                "Duration-only CH requires identical segment weights and durations");
        for (const auto &edge : edge_based_edge_list)
            if (edge.data.weight != INVALID_EDGE_WEIGHT &&
                (edge.data.forward || edge.data.backward) &&
                alias_cast<EdgeDuration>(edge.data.weight) != EdgeDuration{edge.data.duration})
                throw util::exception(
                    "Duration-only CH requires identical edge weights and durations");
#else
        auto turns = guidance::makeQueryTurnData(updater_config, connectivity_checksum);
#endif
        // Contracting the edge-expanded graph

        TIMER_START(contraction);

        // filters on way classes like: 'toll', 'motorway', 'ferry', 'restricted', 'tunnel', ...
        // max. 7 classes can be defined
        std::vector<std::vector<bool>> node_filters;
        {
            extractor::EdgeBasedNodeDataContainer node_data;
            extractor::files::readNodeData(config.GetPath(".osrm.ebg_nodes"), node_data);

            node_filters =
                util::excludeFlagsToNodeFilter(number_of_edge_based_nodes, node_data, properties);
        }

        QueryGraph query_graph;
        std::vector<std::vector<bool>> edge_filters;
        std::tie(query_graph, edge_filters) = contractExcludableGraph(
            toContractorGraph(number_of_edge_based_nodes,
                              edge_based_edge_list,
                              [&](const EdgeID id)
                              {
                                  if (id >= turns.Mapping.size())
                                      throw util::exception(
                                          "Invalid original contraction turn identity");
                                  return turns.Mapping[id];
                              }),
            node_filters);
        TIMER_STOP(contraction);
        util::Log() << "Contracted graph has " << query_graph.GetNumberOfEdges() << " edges.";
        util::Log() << "Contraction took " << TIMER_SEC(contraction) << " sec";

#ifdef DUDELKA_CH_MMAP_ONLY
        if (config.rql_index &&
            (edge_filters.empty() ||
             !std::ranges::all_of(edge_filters.front(), [](bool enabled) { return enabled; })))
            throw util::exception("RQL requires an unfiltered base CH metric");
        writeDurationGraph(config.GetOutputPath(".osrm.hsgr"),
                           query_graph,
                           edge_filters,
                           connectivity_checksum,
                           turns,
                           config.rql_index ? &edge_based_edge_list : nullptr);
#else
        std::unordered_map<std::string, ContractedMetric> metrics;
        metrics.emplace(properties.GetWeightName(),
                        ContractedMetric{std::move(query_graph), std::move(edge_filters)});

        files::writeGraph(
            config.GetOutputPath(".osrm.hsgr"), metrics, connectivity_checksum, &turns);
#endif
    }

    TIMER_STOP(preparing);

    util::Log() << "Preprocessing : " << TIMER_SEC(preparing) << " seconds";

    util::Log() << "finished preprocessing";

    return 0;
}

} // namespace osrm::contractor
