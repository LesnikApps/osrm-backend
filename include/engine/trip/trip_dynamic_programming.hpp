#ifndef TRIP_DYNAMIC_PROGRAMMING_HPP
#define TRIP_DYNAMIC_PROGRAMMING_HPP

#include "util/dist_table_wrapper.hpp"
#include "util/typedefs.hpp"

#include <boost/assert.hpp>

#include <algorithm>
#include <bit>
#include <cstddef>
#include <limits>
#include <memory>
#include <numeric>
#include <utility>
#include <vector>

namespace osrm::engine::trip
{

inline std::vector<NodeID>
DynamicProgrammingTrip(const std::size_t number_of_locations,
                       const util::DistTableWrapper<EdgeDuration> &dist_table,
                       const bool fixed_endpoints = false)
{
    BOOST_ASSERT_MSG(number_of_locations * number_of_locations == dist_table.size(),
                     "number_of_locations and dist_table size do not match");
    if (number_of_locations <= 2)
    {
        std::vector<NodeID> route(number_of_locations);
        std::iota(route.begin(), route.end(), NodeID{0});
        return route;
    }

    // Bit i represents node i + 1. Neither the start nor a fixed destination needs a bit.
    const auto stops = number_of_locations - (fixed_endpoints ? 2 : 1);
    BOOST_ASSERT(stops < std::numeric_limits<std::size_t>::digits);
    const auto mask_count = std::size_t{1} << stops;
    const auto full_mask = mask_count - 1;

    // A path can only end at a visited stop. Complementary masks therefore use
    // disjoint columns of the same row. Each cell is written once before use.
    auto dp = std::make_unique_for_overwrite<EdgeDuration[]>((mask_count / 2) * stops);
    const auto row = [&](std::size_t mask)
    { return dp.get() + std::min(mask, full_mask ^ mask) * stops; };

    const auto bestPredecessor = [&](std::size_t mask, NodeID to)
    {
        const auto *costs = row(mask);
        auto best = INVALID_EDGE_DURATION;
        auto predecessor = SPECIAL_NODEID;
        // Ascending node order preserves the original tie break during reconstruction.
        for (auto bits = mask; bits != 0; bits &= bits - 1)
        {
            const auto i = std::countr_zero(bits);
            const auto from = static_cast<NodeID>(i + 1);
            const auto edge = dist_table(from, to);
            if (costs[i] == INVALID_EDGE_DURATION || edge == INVALID_EDGE_DURATION)
                continue;
            const auto candidate = costs[i] + edge;
            if (candidate < best)
            {
                best = candidate;
                predecessor = from;
            }
        }
        return std::pair{best, predecessor};
    };

    for (std::size_t mask = 0; mask < full_mask; ++mask)
    {
        for (auto bits = full_mask ^ mask; bits != 0; bits &= bits - 1)
        {
            const auto i = std::countr_zero(bits);
            const auto to = static_cast<NodeID>(i + 1);
            auto *costs = row(mask | (std::size_t{1} << i));
            costs[i] = mask == 0 ? dist_table(0, to) : bestPredecessor(mask, to).first;
        }
    }

    std::vector<NodeID> route(number_of_locations);
    route.front() = 0;
    auto next = fixed_endpoints ? static_cast<NodeID>(number_of_locations - 1) : NodeID{0};
    if (fixed_endpoints)
        route.back() = next;
    auto mask = full_mask;
    for (auto pos = stops; pos > 0; --pos)
    {
        const auto from = bestPredecessor(mask, next).second;
        if (from == SPECIAL_NODEID)
        {
            // No valid tour. Keep the input order.
            std::iota(route.begin(), route.end(), NodeID{0});
            return route;
        }
        route[pos] = from;
        mask ^= std::size_t{1} << (from - 1);
        next = from;
    }
    return route;
}

} // namespace osrm::engine::trip

#endif // TRIP_DYNAMIC_PROGRAMMING_HPP
