#include "osrm/coordinate.hpp"
#include "osrm/engine_config.hpp"
#include "osrm/json_container.hpp"
#include "osrm/osrm.hpp"
#include "osrm/route_parameters.hpp"
#include "osrm/status.hpp"

#include <cstdlib>
#include <iostream>
#include <variant>

int main(int argc, const char *argv[])
{
    if (argc < 2)
    {
        std::cerr << "Usage: " << argv[0] << " data.osrm\n";
        return EXIT_FAILURE;
    }

    osrm::EngineConfig config;
    config.storage_config = {argv[1]};
    config.use_shared_memory = false;

    const osrm::OSRM router{config};
    osrm::RouteParameters params;
    params.coordinates.push_back({osrm::FloatLongitude{7.419758}, osrm::FloatLatitude{43.731142}});
    params.coordinates.push_back({osrm::FloatLongitude{7.419505}, osrm::FloatLatitude{43.736825}});

    osrm::json::Object json_result;
    const auto status = router.Route(params, json_result);
    if (status == osrm::Status::Ok)
    {
        auto &routes = std::get<osrm::json::Array>(json_result.values["routes"]);

        // Let's just use the first route
        auto &route = std::get<osrm::json::Object>(routes.values.at(0));
        const auto distance = std::get<osrm::json::Number>(route.values["distance"]).value;
        const auto duration = std::get<osrm::json::Number>(route.values["duration"]).value;

        // Warn users if extract does not contain the default coordinates from above
        if (distance == 0 || duration == 0)
        {
            std::cout << "Note: distance or duration is zero. ";
            std::cout << "You are probably doing a query outside of the OSM extract.\n\n";
        }

        std::cout << "Distance: " << distance << " meter\n";
        std::cout << "Duration: " << duration << " seconds\n";
        return EXIT_SUCCESS;
    }
    else if (status == osrm::Status::Error)
    {
        const auto code = std::get<osrm::json::String>(json_result.values["code"]).value;
        const auto message = std::get<osrm::json::String>(json_result.values["message"]).value;

        std::cout << "Code: " << code << "\n";
        std::cout << "Message: " << message << "\n";
        return EXIT_FAILURE;
    }
    else
    {
        std::cout << "Unexpected status returned from OSRM::Route.\n";
        return EXIT_FAILURE;
    }
}
