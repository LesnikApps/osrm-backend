#include <boost/test/unit_test.hpp>

#include "fixture.hpp"

#include "osrm/exception.hpp"

BOOST_AUTO_TEST_SUITE(algorithm)

BOOST_AUTO_TEST_CASE(rejects_unknown_algorithm)
{
    constexpr auto unknown = static_cast<osrm::EngineConfig::Algorithm>(-1);
    BOOST_CHECK_THROW(getOSRM(OSRM_TEST_DATA_DIR "/ch/monaco.osrm", unknown), osrm::exception);
}

BOOST_AUTO_TEST_CASE(rejects_dataset_without_ch_graph)
{ BOOST_CHECK_THROW(getOSRM(OSRM_TEST_DATA_DIR "/mld/monaco.osrm"), osrm::exception); }

BOOST_AUTO_TEST_SUITE_END()
