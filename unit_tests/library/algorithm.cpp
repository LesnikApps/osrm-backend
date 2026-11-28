#include <boost/test/unit_test.hpp>

#include "fixture.hpp"

#include "osrm/exception.hpp"

BOOST_AUTO_TEST_SUITE(table)

BOOST_AUTO_TEST_CASE(test_incompatible_with_mld)
{
    // Can't use the MLD algorithm with CH data
    BOOST_CHECK_THROW(
        getOSRM(OSRM_TEST_DATA_DIR "/ch/monaco.osrm", osrm::EngineConfig::Algorithm::MLD),
        osrm::exception);
}

BOOST_AUTO_TEST_CASE(test_rejects_non_mmap)
{
    osrm::EngineConfig config;
    config.storage_config = {OSRM_TEST_DATA_DIR "/ch/monaco.osrm"};
    config.use_mmap = false;
    BOOST_CHECK_THROW(osrm::OSRM{config}, osrm::exception);
}

BOOST_AUTO_TEST_CASE(test_rejects_shared_memory)
{
    osrm::EngineConfig config;
    config.use_shared_memory = true;
    BOOST_CHECK_THROW(osrm::OSRM{config}, osrm::exception);
}

BOOST_AUTO_TEST_SUITE_END()
