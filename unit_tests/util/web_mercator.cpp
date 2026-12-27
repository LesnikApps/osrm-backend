#include <boost/test/unit_test.hpp>

#include "util/web_mercator.hpp"

#include <osrm/coordinate.hpp>

#include <cmath>

using namespace osrm;
using namespace osrm::util;

BOOST_AUTO_TEST_SUITE(web_mercator_tests)

BOOST_AUTO_TEST_CASE(lon_to_pixel)
{
    BOOST_CHECK_CLOSE(7.416042 * web_mercator::DEGREE_TO_PX, 825550.019142, 0.1);
    BOOST_CHECK_CLOSE(7.415892 * web_mercator::DEGREE_TO_PX, 825533.321218, 0.1);
    BOOST_CHECK_CLOSE(7.416016 * web_mercator::DEGREE_TO_PX, 825547.124835, 0.1);
    BOOST_CHECK_CLOSE(7.41577 * web_mercator::DEGREE_TO_PX, 825519.74024, 0.1);
    BOOST_CHECK_CLOSE(7.415808 * web_mercator::DEGREE_TO_PX, 825523.970381, 0.1);
}

BOOST_AUTO_TEST_CASE(lat_to_pixel)
{
    BOOST_CHECK_CLOSE(web_mercator::latToY(util::FloatLatitude{43.733947}) *
                          web_mercator::DEGREE_TO_PX,
                      5424361.75863,
                      0.1);
    BOOST_CHECK_CLOSE(web_mercator::latToY(util::FloatLatitude{43.733799}) *
                          web_mercator::DEGREE_TO_PX,
                      5424338.95731,
                      0.1);
    BOOST_CHECK_CLOSE(web_mercator::latToY(util::FloatLatitude{43.733922}) *
                          web_mercator::DEGREE_TO_PX,
                      5424357.90705,
                      0.1);
    BOOST_CHECK_CLOSE(web_mercator::latToY(util::FloatLatitude{43.733697}) *
                          web_mercator::DEGREE_TO_PX,
                      5424323.24293,
                      0.1);
    BOOST_CHECK_CLOSE(web_mercator::latToY(util::FloatLatitude{43.733729}) *
                          web_mercator::DEGREE_TO_PX,
                      5424328.17293,
                      0.1);
}

BOOST_AUTO_TEST_SUITE_END()
