#ifndef ENGINE_API_TABLE_HPP
#define ENGINE_API_TABLE_HPP

#include "engine/api/base_api.hpp"
#include "engine/api/base_result.hpp"
#include "engine/api/json_factory.hpp"
#include "engine/api/table_parameters.hpp"

#include "engine/datafacade/datafacade_base.hpp"

#include "engine/guidance/assemble_geometry.hpp"
#include "engine/guidance/assemble_leg.hpp"
#include "engine/guidance/assemble_overview.hpp"
#include "engine/guidance/assemble_route.hpp"
#include "engine/guidance/assemble_steps.hpp"

#include "engine/internal_route_result.hpp"

#include "util/integer_range.hpp"

#include <algorithm>

#include <iterator>

namespace osrm::engine::api
{

class TableAPI final : public BaseAPI
{
  public:
    ~TableAPI() = default;

    struct TableCellRef
    {
        TableCellRef(const std::size_t &row, const std::size_t &column) : row{row}, column{column}
        {
        }
        std::size_t row;
        std::size_t column;
    };

    TableAPI(const datafacade::BaseDataFacade &facade_, const TableParameters &parameters_)
        : BaseAPI(facade_, parameters_), parameters(parameters_)
    {
    }

    void MakeResponse(const std::pair<std::vector<EdgeDuration>, std::vector<EdgeDistance>> &tables,
                      const std::vector<PhantomNodeCandidates> &candidates,
                      const std::vector<TableCellRef> &fallback_speed_cells,
                      osrm::engine::api::ResultT &response) const
    {
        auto &json_result = std::get<util::json::Object>(response);
        MakeResponse(tables, candidates, fallback_speed_cells, json_result);

    }

    void MakeResponse(const std::pair<std::vector<EdgeDuration>, std::vector<EdgeDistance>> &tables,
                      const std::vector<PhantomNodeCandidates> &candidates,
                      const std::vector<TableCellRef> &fallback_speed_cells,
                      util::json::Object &response) const
    {
        auto number_of_sources = parameters.sources.size();
        auto number_of_destinations = parameters.destinations.size();

        // symmetric case
        if (parameters.sources.empty())
        {
            if (!parameters.skip_waypoints)
            {
                response.values.emplace("sources", MakeWaypoints(candidates));
            }
            number_of_sources = candidates.size();
        }
        else
        {
            if (!parameters.skip_waypoints)
            {
                response.values.emplace("sources", MakeWaypoints(candidates, parameters.sources));
            }
        }

        if (parameters.destinations.empty())
        {
            if (!parameters.skip_waypoints)
            {
                response.values.emplace("destinations", MakeWaypoints(candidates));
            }
            number_of_destinations = candidates.size();
        }
        else
        {
            if (!parameters.skip_waypoints)
            {
                response.values.emplace("destinations",
                                        MakeWaypoints(candidates, parameters.destinations));
            }
        }

        if (parameters.annotations & TableParameters::AnnotationsType::Duration)
        {
            response.values.emplace(
                "durations",
                MakeDurationTable(tables.first, number_of_sources, number_of_destinations));
        }

        if (parameters.annotations & TableParameters::AnnotationsType::Distance)
        {
            response.values.emplace(
                "distances",
                MakeDistanceTable(tables.second, number_of_sources, number_of_destinations));
        }

        if (parameters.fallback_speed != from_alias<double>(INVALID_FALLBACK_SPEED) &&
            parameters.fallback_speed > 0)
        {
            response.values.emplace("fallback_speed_cells",
                                    MakeEstimatesTable(fallback_speed_cells));
        }

        response.values.emplace("code", "Ok");
        auto data_timestamp = facade.GetTimestamp();
        if (!data_timestamp.empty())
        {
            response.values.emplace("data_version", data_timestamp);
        }
    }

  protected:
    util::json::Array MakeWaypoints(const std::vector<PhantomNodeCandidates> &candidates) const
    {
        util::json::Array json_waypoints;
        json_waypoints.values.reserve(candidates.size());
        BOOST_ASSERT(candidates.size() == parameters.coordinates.size());

        std::ranges::transform(candidates,
                               std::back_inserter(json_waypoints.values),
                               [this](const PhantomNodeCandidates &candidates)
                               { return BaseAPI::MakeWaypoint(candidates); });
        return json_waypoints;
    }

    util::json::Array MakeWaypoints(const std::vector<PhantomNodeCandidates> &candidates,
                                    const std::vector<std::size_t> &indices) const
    {
        util::json::Array json_waypoints;
        json_waypoints.values.reserve(indices.size());
        std::ranges::transform(indices,
                               std::back_inserter(json_waypoints.values),
                               [this, &candidates](const std::size_t idx)
                               {
                                   BOOST_ASSERT(idx < candidates.size());
                                   return BaseAPI::MakeWaypoint(candidates[idx]);
                               });
        return json_waypoints;
    }

    util::json::Array MakeDurationTable(const std::vector<EdgeDuration> &values,
                                        std::size_t number_of_rows,
                                        std::size_t number_of_columns) const
    {
        util::json::Array json_table;
        for (const auto row : util::irange<std::size_t>(0UL, number_of_rows))
        {
            util::json::Array json_row;
            auto row_begin_iterator = values.begin() + (row * number_of_columns);
            auto row_end_iterator = values.begin() + ((row + 1) * number_of_columns);
            json_row.values.resize(number_of_columns);
            std::transform(row_begin_iterator,
                           row_end_iterator,
                           json_row.values.begin(),
                           [](const EdgeDuration duration)
                           {
                               if (duration == MAXIMAL_EDGE_DURATION)
                               {
                                   return util::json::Value(util::json::Null());
                               }
                               // division by 10 because the duration is in deciseconds (10s)
                               return util::json::Value(
                                   util::json::Number(from_alias<double>(duration) / 10.));
                           });

            json_table.values.push_back(util::json::Value{json_row});
        }
        return json_table;
    }

    util::json::Array MakeDistanceTable(const std::vector<EdgeDistance> &values,
                                        std::size_t number_of_rows,
                                        std::size_t number_of_columns) const
    {
        util::json::Array json_table;
        for (const auto row : util::irange<std::size_t>(0UL, number_of_rows))
        {
            util::json::Array json_row;
            auto row_begin_iterator = values.begin() + (row * number_of_columns);
            auto row_end_iterator = values.begin() + ((row + 1) * number_of_columns);
            json_row.values.resize(number_of_columns);
            std::transform(row_begin_iterator,
                           row_end_iterator,
                           json_row.values.begin(),
                           [](const EdgeDistance distance)
                           {
                               if (distance == INVALID_EDGE_DISTANCE)
                               {
                                   return util::json::Value(util::json::Null());
                               }
                               // round to single decimal place
                               return util::json::Value(util::json::Number(
                                   std::round(from_alias<double>(distance) * 10) / 10.));
                           });
            json_table.values.push_back(util::json::Value{json_row});
        }
        return json_table;
    }

    util::json::Array
    MakeEstimatesTable(const std::vector<TableCellRef> &fallback_speed_cells) const
    {
        util::json::Array json_table;
        std::for_each(
            fallback_speed_cells.begin(),
            fallback_speed_cells.end(),
            [&](const auto &cell)
            {
                util::json::Array row;
                util::json::Value jCellRow{util::json::Number(static_cast<double>(cell.row))};
                util::json::Value jCellColumn{util::json::Number(static_cast<double>(cell.column))};
                row.values.push_back(jCellRow);
                row.values.push_back(jCellColumn);
                json_table.values.push_back(util::json::Value{row});
            });
        return json_table;
    }

    const TableParameters &parameters;
};

} // namespace osrm::engine::api

#endif
