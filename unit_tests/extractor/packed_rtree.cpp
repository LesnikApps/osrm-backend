#include "extractor/packed_rtree.hpp"

#include <boost/test/unit_test.hpp>

#include <array>
#include <bit>

BOOST_AUTO_TEST_SUITE(packed_rtree)

using View = osrm::extractor::PackedRTreeView;

BOOST_AUTO_TEST_CASE(read_directions_positions_and_missing_reverse)
{
    if constexpr (std::endian::native != std::endian::little)
        return;
    const std::array records{View::Record{0x4d52534f, 0x3130464c, 2, 204},
                             View::Record{},
                             View::Record{},
                             View::Record{},
                             View::Record{0xfc000001, 0xffffffff, 0xbc000002, 3},
                             View::Record{4, 5, 0xc0000001, 0}};
    const View view(records, 204, 4, 6);
    BOOST_REQUIRE_EQUAL(view.size(), 2u);
    const auto one_way = view[0];
    BOOST_CHECK(one_way.forward_segment_id.enabled);
    BOOST_CHECK(one_way.forward_segment_id.id == 1);
    BOOST_CHECK(!one_way.reverse_segment_id.enabled);
    BOOST_CHECK(one_way.reverse_segment_id.id == SPECIAL_SEGMENTID);
    BOOST_CHECK(one_way.fwd_segment_position == 32767);
    BOOST_CHECK(one_way.is_startpoint);
    BOOST_CHECK_EQUAL(one_way.u, 2u);
    BOOST_CHECK_EQUAL(one_way.v, 3u);
    const auto both = view[1];
    BOOST_CHECK(both.forward_segment_id.enabled && both.reverse_segment_id.enabled);
    BOOST_CHECK(both.reverse_segment_id.id == 5);
    BOOST_CHECK(both.fwd_segment_position == 0);
    BOOST_CHECK(!both.is_startpoint);
    BOOST_CHECK(View::encode(one_way) == records[4]);
    BOOST_CHECK(View::encode(both) == records[5]);
    BOOST_CHECK(View::makeHeader(2, 204).front() == records.front());
    auto large = both;
    large.u = View::Mask + 1;
    BOOST_CHECK_THROW(View::encode(large), osrm::util::exception);
    large = both;
    large.forward_segment_id.id = View::Mask;
    BOOST_CHECK_THROW(View::encode(large), osrm::util::exception);
}

BOOST_AUTO_TEST_CASE(reject_incompatible_layout_and_out_of_bounds_ids)
{
    if constexpr (std::endian::native != std::endian::little)
        return;
    std::array records{View::Record{0x4d52534f, 0x3130464c, 1, 204},
                       View::Record{},
                       View::Record{},
                       View::Record{},
                       View::Record{1, 2, 0xc0000000, 3}};

    BOOST_CHECK_THROW(View(records, 256, 4, 3), osrm::util::exception);
    BOOST_CHECK_THROW(View(records, 204, 3, 3)[0], osrm::util::exception);
    BOOST_CHECK_THROW(View(records, 204, 4, 2)[0], osrm::util::exception);
    records[1][0] = 1;
    BOOST_CHECK_THROW(View(records, 204, 4, 3), osrm::util::exception);
    records[1][0] = 0;
    records[0][2] = 2;
    BOOST_CHECK_THROW(View(records, 204, 4, 3), osrm::util::exception);
}

BOOST_AUTO_TEST_SUITE_END()
