#ifndef OSRM_CONTRACTOR_RQL_INDEX_HPP
#define OSRM_CONTRACTOR_RQL_INDEX_HPP

#include "extractor/edge_based_edge.hpp"
#include "storage/tar.hpp"
#include "util/exception.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <span>
#include <vector>

#include <zlib.h>

namespace osrm::contractor
{

inline constexpr auto RQL_CRC = "/preprocessing/rql/v1/ebg_crc";
inline constexpr auto RQL_OFFSETS = "/preprocessing/rql/v1/offsets";
inline constexpr auto RQL_ARCS = "/preprocessing/rql/v1/arcs";
inline constexpr auto RQL_INCOMING_OFFSETS = "/preprocessing/rql/v2/incoming_offsets";
inline constexpr auto RQL_INCOMING_ARCS = "/preprocessing/rql/v2/incoming_arcs";
inline constexpr double RQL_MAX_DISTANCE_M = std::numeric_limits<std::uint32_t>::max() / 1000.0;

inline std::uint32_t rqlEdgeChecksum(std::span<const extractor::EdgeBasedEdge> edges)
{
    const auto bytes = std::as_bytes(edges);
    return static_cast<std::uint32_t>(
        crc32_z(0, reinterpret_cast<const Bytef *>(bytes.data()), bytes.size()));
}

inline void writeRqlIndex(storage::tar::FileWriter &writer,
                          NodeID nodes,
                          std::span<const extractor::EdgeBasedEdge> edges)
{
    if (edges.size() >= std::numeric_limits<EdgeID>::max())
        throw util::exception("RQL edge archive exceeds the arc ID space");

    std::vector<EdgeID> offsets(std::size_t{nodes} + 1);
    const auto usable = [](const extractor::EdgeBasedEdge &edge)
    { return edge.data.weight != INVALID_EDGE_WEIGHT && edge.data.forward; };
    for (const auto &edge : edges)
    {
        if (edge.data.weight == INVALID_EDGE_WEIGHT || (!edge.data.forward && !edge.data.backward))
            continue;
        const auto length = from_alias<double>(edge.data.distance);
        if (edge.source >= nodes || edge.target >= nodes || edge.source == edge.target ||
            edge.data.backward || edge.data.duration <= 0 ||
            edge.data.weight != EdgeWeight{edge.data.duration} || !std::isfinite(length) ||
            length < 0 || length > RQL_MAX_DISTANCE_M)
            throw util::exception("Edge-expanded record is incompatible with RQL v1");
        ++offsets[std::size_t{edge.source} + 1];
    }

    writer.WriteElementCount64(RQL_CRC, 1);
    writer.WriteFrom(RQL_CRC, rqlEdgeChecksum(edges));
    const auto write = [&writer](const std::string &name, const std::vector<EdgeID> &index)
    {
        writer.WriteElementCount64(name, index.size());
        writer.WriteFrom(name, index.data(), index.size());
    };
    std::vector<EdgeID> arcs;
    const auto write_index = [&](bool incoming, const char *row_name, const char *arc_name)
    {
        std::partial_sum(offsets.begin(), offsets.end(), offsets.begin());
        arcs.resize(offsets.back());
        // Use the row offsets as write cursors, then restore them in place.
        for (EdgeID id = 0; id < edges.size(); ++id)
            if (usable(edges[id]))
                arcs[offsets[incoming ? edges[id].target : edges[id].source]++] = id;
        std::move_backward(offsets.begin(), offsets.end() - 1, offsets.end());
        offsets.front() = 0;
        write(row_name, offsets);
        write(arc_name, arcs);
    };
    write_index(false, RQL_OFFSETS, RQL_ARCS);
    std::ranges::fill(offsets, EdgeID{0});
    for (const auto &edge : edges)
        if (usable(edge))
            ++offsets[std::size_t{edge.target} + 1];
    write_index(true, RQL_INCOMING_OFFSETS, RQL_INCOMING_ARCS);
}

} // namespace osrm::contractor

#endif
