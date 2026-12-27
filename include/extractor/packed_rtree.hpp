#ifndef OSRM_EXTRACTOR_PACKED_RTREE_HPP
#define OSRM_EXTRACTOR_PACKED_RTREE_HPP

#include "extractor/edge_based_node_segment.hpp"
#include "util/exception.hpp"

#include <array>
#include <bit>
#include <cstdint>
#include <limits>
#include <span>
#include <utility>

namespace osrm::extractor
{

// The header and every 204-segment road leaf start on a 64-byte cache line.
class PackedRTreeView
{
  public:
    using Record = std::array<std::uint32_t, 4>;
    static_assert(sizeof(Record) == 16);
    static constexpr std::size_t HeaderRecords = 64 / sizeof(Record);
    using Header = std::array<Record, HeaderRecords>;
    static constexpr unsigned LeafSize = 204;
    static constexpr unsigned Mask = (1u << 26) - 1;
    static_assert(LeafSize * sizeof(Record) % 64 == 0);

    static Header makeHeader(std::size_t count, unsigned leaf_size)
    {
        if (std::endian::native != std::endian::little || count == 0 ||
            count > std::numeric_limits<std::uint32_t>::max() || leaf_size == 0)
            throw util::exception("Invalid packed R-tree extent or byte order");
        Header header{};
        // OSRMLF01 in little-endian order.
        header[0] = {0x4d52534f, 0x3130464c, static_cast<std::uint32_t>(count), leaf_size};
        return header;
    }

    static Record encode(const EdgeBasedNodeSegment &edge)
    {
        const auto forward = edge.forward_segment_id;
        const auto reverse = edge.reverse_segment_id;
        if (forward.id >= Mask || (reverse.id >= Mask && reverse.id != SPECIAL_SEGMENTID) ||
            edge.u > Mask || edge.v > Mask)
            throw util::exception("Packed R-tree IDs exceed 26 bits. Split the regional extract.");
        if (!forward.enabled || (reverse.enabled && reverse.id == SPECIAL_SEGMENTID))
            throw util::exception("Invalid packed R-tree segment direction");
        const unsigned position = edge.fwd_segment_position;
        return {forward.id | ((position & 63u) << 26),
                (reverse.id & Mask) | (((position >> 6) & 63u) << 26),
                edge.u | ((position >> 12) << 26) | (unsigned(edge.is_startpoint) << 29) |
                    (unsigned(reverse.enabled) << 30) | (1u << 31),
                edge.v};
    }

    PackedRTreeView() = default;
    PackedRTreeView(std::span<const Record> records,
                    unsigned leaf_size,
                    std::size_t coordinates,
                    std::size_t segments)
        : m_coordinates(coordinates), m_segments(segments)
    {
        if (records.size() <= HeaderRecords)
            throw util::exception("Invalid packed R-tree extent. Rebuild the graph.");
        const auto expected = makeHeader(records.size() - HeaderRecords, leaf_size);
        for (std::size_t i = 0; i < HeaderRecords; ++i)
            if (records[i] != expected[i])
                throw util::exception("Invalid packed R-tree header. Rebuild the graph.");
        m_records = records.subspan(HeaderRecords);
    }

    std::size_t size() const { return m_records.size(); }

    std::pair<NodeID, NodeID> endpoints(std::size_t index) const
    {
        BOOST_ASSERT(index < size());
        const auto u = m_records[index][2] & Mask;
        const auto v = m_records[index][3];
        if (u >= m_coordinates || v > Mask || v >= m_coordinates)
            throw util::exception("Invalid packed R-tree coordinates");
        return {u, v};
    }

    EdgeBasedNodeSegment operator[](std::size_t index) const
    {
        const auto [u, v] = endpoints(index);
        const auto first = m_records[index][0];
        const auto second = m_records[index][1];
        const auto third = m_records[index][2];
        const auto forward = first & Mask;
        const auto reverse = second & Mask;
        const bool forward_enabled = (third >> 31) != 0;
        const bool reverse_enabled = ((third >> 30) & 1) != 0;
        if (forward >= m_segments || forward == Mask ||
            (reverse == Mask ? reverse_enabled : reverse >= m_segments) || !forward_enabled)
            throw util::exception("Invalid packed R-tree segment");

        const auto position = (first >> 26) | ((second >> 26) << 6) | (((third >> 26) & 7) << 12);
        return EdgeBasedNodeSegment(
            {forward, forward_enabled},
            {reverse == Mask ? SPECIAL_SEGMENTID : reverse, reverse_enabled},
            u,
            v,
            static_cast<std::uint16_t>(position),
            (third & (1u << 29)) != 0);
    }

  private:
    std::span<const Record> m_records;
    std::size_t m_coordinates = 0;
    std::size_t m_segments = 0;
};
} // namespace osrm::extractor

#endif
