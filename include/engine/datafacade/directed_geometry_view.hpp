#ifndef OSRM_ENGINE_DATAFACADE_DIRECTED_GEOMETRY_VIEW_HPP
#define OSRM_ENGINE_DATAFACADE_DIRECTED_GEOMETRY_VIEW_HPP

#include "util/typedefs.hpp"

#include <ranges>
#include <span>

namespace osrm::engine::datafacade
{

struct DirectedGeometryView
{
    std::span<const NodeID> nodes;
    bool forward;

    NodeID entry() const { return forward ? nodes.front() : nodes.back(); }
    NodeID exit() const { return forward ? nodes.back() : nodes.front(); }

    template <class Visitor> bool visit(Visitor visitor) const
    {
        if (forward)
        {
            for (const auto node : nodes)
                if (!visitor(node))
                    return false;
        }
        else
        {
            for (const auto node : nodes | std::views::reverse)
                if (!visitor(node))
                    return false;
        }
        return true;
    }
};

} // namespace osrm::engine::datafacade

#endif
