#ifndef OSRM_EXTRACTOR_NODE_DATA_CONTAINER_HPP
#define OSRM_EXTRACTOR_NODE_DATA_CONTAINER_HPP

#include "extractor/class_data.hpp"
#include "extractor/compact_edge_based_nodes.hpp"
#include "extractor/edge_based_node.hpp"
#include "extractor/node_based_edge.hpp"
#include "extractor/travel_mode.hpp"

#include "storage/shared_memory_ownership.hpp"
#include "storage/tar_fwd.hpp"

#include "util/permutation.hpp"
#include "util/typedefs.hpp"
#include "util/vector_view.hpp"

#include <map>

namespace osrm::extractor
{

class Extractor;
class EdgeBasedGraphFactory;

struct RoutingEdgeAnnotation
{
    static constexpr auto ENTRY = "/routing_annotations";

    ClassData classes;
    std::uint8_t mode_and_driving_side;

    TravelMode getTravelMode() const { return mode_and_driving_side & 0x0f; }
    bool isLeftHandDriving() const { return (mode_and_driving_side & 0x10) != 0; }
};
static_assert(sizeof(RoutingEdgeAnnotation) == 2);

namespace detail
{
template <storage::Ownership Ownership> class EdgeBasedNodeDataContainerImpl;
} // namespace detail

namespace serialization
{
template <storage::Ownership Ownership>
void read(storage::tar::FileReader &reader,
          const std::string &name,
          detail::EdgeBasedNodeDataContainerImpl<Ownership> &ebn_data);

template <storage::Ownership Ownership>
void write(storage::tar::FileWriter &writer,
           const std::string &name,
           const detail::EdgeBasedNodeDataContainerImpl<Ownership> &ebn_data);
} // namespace serialization

namespace detail
{
template <storage::Ownership Ownership> class EdgeBasedNodeDataContainerImpl
{
    template <typename T> using Vector = util::ViewOrVector<T, Ownership>;
    using TravelMode = extractor::TravelMode;

    // to fill in data on edgeBasedNodes
    friend class osrm::extractor::Extractor;
    friend class osrm::extractor::EdgeBasedGraphFactory;

  public:
    EdgeBasedNodeDataContainerImpl() = default;

    EdgeBasedNodeDataContainerImpl(const NodeID number_of_edge_based_nodes,
                                   const AnnotationID number_of_annotations)
        : nodes(number_of_edge_based_nodes), annotation_data(number_of_annotations)
    {
    }

    EdgeBasedNodeDataContainerImpl(Vector<EdgeBasedNode> nodes,
                                   Vector<NodeBasedEdgeAnnotation> annotation_data,
                                   Vector<RoutingEdgeAnnotation> routing_annotations = {})
        : nodes(std::move(nodes)), annotation_data(std::move(annotation_data)),
          routing_annotations(std::move(routing_annotations))
    {
    }

    EdgeBasedNodeDataContainerImpl(Vector<std::uint64_t> packed,
                                   Vector<NodeBasedEdgeAnnotation> annotations,
                                   Vector<RoutingEdgeAnnotation> routing_annotations)
        requires(Ownership == storage::Ownership::View)
        : annotation_data(std::move(annotations)),
          routing_annotations(std::move(routing_annotations)), packed_nodes(std::move(packed))
    {
    }

    EdgeBasedNodeDataContainerImpl(CompactEdgeBasedNodesView compact,
                                   Vector<NodeBasedEdgeAnnotation> annotations,
                                   Vector<RoutingEdgeAnnotation> routing_annotations)
        requires(Ownership == storage::Ownership::View)
        : annotation_data(std::move(annotations)),
          routing_annotations(std::move(routing_annotations)), m_compact_nodes(compact)
    {
        if (NumberOfAnnotations() != 1)
            throw util::exception("Compact edge-based nodes require one shared annotation");
    }

    GeometryID GetGeometryID(const NodeID node_id) const
    {
        if constexpr (Ownership == storage::Ownership::View)
            if (m_compact_nodes.isBound())
                return m_compact_nodes.getGeometry(node_id);
        return GetNode(node_id).geometry_id;
    }

    ComponentID GetComponentID(const NodeID node_id) const
    {
        if constexpr (Ownership == storage::Ownership::View)
            if (m_compact_nodes.isBound())
                return m_compact_nodes.getComponent(node_id);
        return GetNode(node_id).component_id;
    }

    TravelMode GetTravelMode(const NodeID node_id) const
    {
        const auto id = getAnnotationID(node_id);
        if (!routing_annotations.empty())
            return routing_annotations[id].getTravelMode();
        return annotation_data[id].travel_mode;
    }

    bool IsLeftHandDriving(const NodeID node_id) const
    {
        const auto id = getAnnotationID(node_id);
        if (!routing_annotations.empty())
            return routing_annotations[id].isLeftHandDriving();
        return annotation_data[id].is_left_hand_driving;
    }

    bool IsSegregated(const NodeID node_id) const
    {
        if constexpr (Ownership == storage::Ownership::View)
            if (m_compact_nodes.isBound())
                return false;
        return GetNode(node_id).segregated;
    }

    StringViewID GetNameID(const NodeID node_id) const
    {
        if (!routing_annotations.empty())
            return EMPTY_STRINGVIEWID;
        return annotation_data[getAnnotationID(node_id)].string_view_id;
    }

    bool hasRoutingAnnotations() const { return !routing_annotations.empty(); }

    ClassData GetClassData(const NodeID node_id) const
    {
        const auto id = getAnnotationID(node_id);
        if (!routing_annotations.empty())
            return routing_annotations[id].classes;
        return annotation_data[id].classes;
    }

    friend void serialization::read<Ownership>(storage::tar::FileReader &reader,
                                               const std::string &name,
                                               EdgeBasedNodeDataContainerImpl &ebn_data_container);
    friend void
    serialization::write<Ownership>(storage::tar::FileWriter &writer,
                                    const std::string &name,
                                    const EdgeBasedNodeDataContainerImpl &ebn_data_container);

    void Renumber(const std::vector<std::uint32_t> &permutation)
        requires(Ownership == storage::Ownership::Container)
    { util::inplacePermutation(nodes.begin(), nodes.end(), permutation); }

    void discardPreprocessingAnnotations()
        requires(Ownership == storage::Ownership::Container)
    {
        BOOST_ASSERT(routing_annotations.empty());
        BOOST_ASSERT(packed_nodes.empty());
        std::map<std::pair<ClassData, std::uint8_t>, AnnotationID> annotation_ids;
        std::vector<AnnotationID> remap;
        remap.reserve(annotation_data.size());
        for (const auto &annotation : annotation_data)
        {
            const auto classes = annotation.classes;
            const auto flags = static_cast<std::uint8_t>(
                annotation.travel_mode | (unsigned(annotation.is_left_hand_driving) << 4));
            const auto [it, inserted] =
                annotation_ids.try_emplace({classes, flags}, routing_annotations.size());
            if (inserted)
                routing_annotations.push_back({classes, flags});
            remap.push_back(it->second);
        }
        for (auto &node : nodes)
            node.annotation_id = remap[node.annotation_id];
        Vector<NodeBasedEdgeAnnotation>().swap(annotation_data);
    }

    NodeID NumberOfNodes() const
    {
        if constexpr (Ownership == storage::Ownership::View)
            if (m_compact_nodes.isBound())
                return m_compact_nodes.size();
        return packed_nodes.empty() ? nodes.size() : packed_nodes.size();
    }

    // the number of annotations differs from the number of nodes, since annotations can be shared
    // between a large set of nodes
    AnnotationID NumberOfAnnotations() const
    { return annotation_data.size() + routing_annotations.size(); }

    EdgeBasedNode GetNode(const NodeID node_id) const
    {
        if constexpr (Ownership == storage::Ownership::View)
            if (m_compact_nodes.isBound())
                return m_compact_nodes.getNode(node_id);
        if (packed_nodes.empty())
            return nodes[node_id];
        const auto word = packed_nodes[node_id];
        EdgeBasedNode node;
        node.geometry_id = {unsigned(word & 0xffffff), bool((word >> 24) & 1)};
        node.component_id = {unsigned((word >> 25) & 0x1ffff), bool((word >> 42) & 1)};
        node.annotation_id = (word >> 43) & 0xfffff;
        node.segregated = word >> 63;
        return node;
    }

    NodeBasedEdgeAnnotation GetAnnotation(const AnnotationID annotation) const
    {
        BOOST_ASSERT(annotation < NumberOfAnnotations());
        if (!routing_annotations.empty())
        {
            const auto &routing_annotation = routing_annotations[annotation];
            return {.string_view_id = EMPTY_STRINGVIEWID,
                    .lane_description_id = INVALID_LANE_DESCRIPTIONID,
                    .classes = routing_annotation.classes,
                    .travel_mode = routing_annotation.getTravelMode(),
                    .is_left_hand_driving = routing_annotation.isLeftHandDriving()};
        }
        return annotation_data[annotation];
    }

  private:
    AnnotationID getAnnotationID(NodeID node_id) const
    {
        if constexpr (Ownership == storage::Ownership::View)
            if (m_compact_nodes.isBound())
                return 0;
        return GetNode(node_id).annotation_id;
    }

    Vector<EdgeBasedNode> nodes;
    Vector<NodeBasedEdgeAnnotation> annotation_data;
    Vector<RoutingEdgeAnnotation> routing_annotations;
    Vector<std::uint64_t> packed_nodes;
    CompactEdgeBasedNodesView m_compact_nodes;
};
} // namespace detail

using EdgeBasedNodeDataExternalContainer =
    detail::EdgeBasedNodeDataContainerImpl<storage::Ownership::External>;
using EdgeBasedNodeDataContainer =
    detail::EdgeBasedNodeDataContainerImpl<storage::Ownership::Container>;
using EdgeBasedNodeDataView = detail::EdgeBasedNodeDataContainerImpl<storage::Ownership::View>;
} // namespace osrm::extractor

#endif
