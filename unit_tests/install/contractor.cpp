#include <osrm/contractor.hpp>
#include <osrm/contractor_config.hpp>

void checkInstalledContractorConfig()
{
    osrm::ContractorConfig config;
    config.UseDefaultOutputNames("data.osrm");
    config.updater_config.segment_speed_lookup_paths = {"traffic.csv"};
    config.requested_num_threads = 1;
    osrm::contract(config);
}
