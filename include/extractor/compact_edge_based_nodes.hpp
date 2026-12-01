#ifndef OSRM_EXTRACTOR_COMPACT_EDGE_BASED_NODES_HPP
#define OSRM_EXTRACTOR_COMPACT_EDGE_BASED_NODES_HPP

#include "extractor/edge_based_node.hpp"

#include "util/exception.hpp"

#include <boost/assert.hpp>
#include <boost/endian/conversion.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>

namespace osrm::extractor
{

struct alignas(64) NodeBlock
{
    static constexpr unsigned RECORD_BYTES = 5;
    static constexpr unsigned RECORDS = 12;
    static constexpr unsigned GEOMETRY_MASK = (1u << 21) - 1;
    static constexpr unsigned COMPONENT_MASK = (1u << 15) - 1;
    static constexpr auto ENTRY = "/node_blocks5";

    std::array<std::uint8_t, 64> Bytes{};

    static bool canEncode(const EdgeBasedNode &node)
    {
        return node.geometry_id.id <= GEOMETRY_MASK && node.component_id.id <= COMPONENT_MASK &&
               node.annotation_id == 0 && !node.segregated;
    }

    void set(unsigned record, const EdgeBasedNode &node)
    {
        const auto word = std::uint64_t{node.geometry_id.id} |
                          (std::uint64_t{node.geometry_id.forward} << 21) |
                          (std::uint64_t{node.component_id.id} << 22) |
                          (std::uint64_t{node.component_id.is_tiny} << 37);
        for (unsigned byte = 0; byte < RECORD_BYTES; ++byte)
            Bytes[record * RECORD_BYTES + byte] = static_cast<std::uint8_t>(word >> (8 * byte));
    }

    static std::uint64_t load(const std::byte *record)
    {
        std::uint64_t word;
        std::memcpy(&word, record, sizeof(word));
        return boost::endian::little_to_native(word);
    }

    bool hasReservedBits() const
    {
        static constexpr auto masks = []
        {
            std::array<std::uint8_t, 64> result{};
            for (unsigned record = 0; record < RECORDS; ++record)
                result[record * RECORD_BYTES + RECORD_BYTES - 1] = 0xc0;
            for (unsigned byte = RECORDS * RECORD_BYTES; byte < result.size(); ++byte)
                result[byte] = 0xff;
            return result;
        }();
        std::uint64_t bits = 0;
        for (unsigned byte = 0; byte < masks.size(); byte += sizeof(bits))
        {
            std::uint64_t value, mask;
            std::memcpy(&value, Bytes.data() + byte, sizeof(value));
            std::memcpy(&mask, masks.data() + byte, sizeof(mask));
            bits |= value & mask;
        }
        return bits != 0;
    }
};

static_assert(sizeof(NodeBlock) == 64);
static_assert(alignof(NodeBlock) == 64);
static_assert((NodeBlock::RECORDS - 1) * NodeBlock::RECORD_BYTES + sizeof(std::uint64_t) <=
              sizeof(NodeBlock));
static_assert(4096 % sizeof(NodeBlock) == 0);

class CompactEdgeBasedNodesView
{
  public:
    CompactEdgeBasedNodesView() = default;

    CompactEdgeBasedNodesView(std::span<const NodeBlock> blocks, std::size_t count)
        : m_blocks(blocks), m_count(count)
    {
        if (count > std::numeric_limits<NodeID>::max() || blocks.size() != blockCount(count) ||
            reinterpret_cast<std::uintptr_t>(blocks.data()) % alignof(NodeBlock) != 0)
            throw util::exception("Invalid compact edge-based node block layout");
    }

    static std::size_t blockCount(std::size_t count)
    { return count / NodeBlock::RECORDS + (count % NodeBlock::RECORDS != 0); }

    bool isBound() const { return m_blocks.data() != nullptr; }
    NodeID size() const { return m_count; }
    std::span<const NodeBlock> blocks() const { return m_blocks; }

    static void validateBlocks(std::span<const NodeBlock> blocks)
    {
        for (const auto &block : blocks)
            if (block.hasReservedBits())
                throw util::exception(
                    "Invalid reserved bits or padding in compact edge-based nodes");
    }

    void validateUnusedRecords() const
    {
        if (const auto last = m_count % NodeBlock::RECORDS; last != 0)
            for (auto value :
                 std::span(m_blocks.back().Bytes).subspan(last * NodeBlock::RECORD_BYTES))
                if (value != 0)
                    throw util::exception("Invalid unused record in compact edge-based nodes");
    }

    void validate() const
    {
        validateBlocks(m_blocks);
        validateUnusedRecords();
    }

    GeometryID getGeometry(NodeID node) const { return decodeGeometry(load(node)); }

    ComponentID getComponent(NodeID node) const { return decodeComponent(load(node)); }

    EdgeBasedNode getNode(NodeID node) const
    {
        const auto word = load(node);
        return {decodeGeometry(word), decodeComponent(word), 0, false};
    }

  private:
    std::uint64_t load(NodeID node) const
    {
        BOOST_ASSERT(node < m_count);
        const auto block = node / NodeBlock::RECORDS;
        // Five bytes per preceding record and four padding bytes per completed block.
        const auto offset =
            std::size_t(node) * NodeBlock::RECORD_BYTES +
            std::size_t(block) * (sizeof(NodeBlock) - NodeBlock::RECORDS * NodeBlock::RECORD_BYTES);
        BOOST_ASSERT(offset + sizeof(std::uint64_t) <= m_blocks.size_bytes());
        return NodeBlock::load(std::as_bytes(m_blocks).data() + offset);
    }

    static GeometryID decodeGeometry(std::uint64_t word)
    { return {static_cast<unsigned>(word) & NodeBlock::GEOMETRY_MASK, ((word >> 21) & 1u) != 0}; }

    static ComponentID decodeComponent(std::uint64_t word)
    {
        return {static_cast<unsigned>(word >> 22) & NodeBlock::COMPONENT_MASK,
                unsigned((word >> 37) & 1u)};
    }

    std::span<const NodeBlock> m_blocks;
    NodeID m_count = 0;
};
} // namespace osrm::extractor

#endif
