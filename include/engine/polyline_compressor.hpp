#ifndef POLYLINECOMPRESSOR_H_
#define POLYLINECOMPRESSOR_H_

#include "util/coordinate.hpp"

#include <string>
#include <utility>
#include <vector>

namespace osrm::engine
{
namespace detail
{
void encode(int number_to_encode, std::string &output);
std::int32_t decode_polyline_integer(std::string::const_iterator &first,
                                     std::string::const_iterator last);
} // namespace detail
using CoordVectorForwardIter = std::vector<util::Coordinate>::const_iterator;

template <unsigned Precision> class PolylineEncoder
{
  public:
    explicit PolylineEncoder(std::size_t size) { output.reserve(size * 4); }

    void append(util::Coordinate coordinate)
    {
        constexpr double scale = Precision / COORDINATE_PRECISION;
        const auto quantize = [](int value)
        {
            if constexpr (scale == 1.)
                return value;
            else
                return static_cast<int>(std::round(value * scale));
        };
        const auto lat = quantize(static_cast<int>(coordinate.lat));
        const auto lon = quantize(static_cast<int>(coordinate.lon));
        detail::encode(lat - current_lat, output);
        detail::encode(lon - current_lon, output);
        current_lat = lat;
        current_lon = lon;
    }

    std::string finish() && { return std::move(output); }

  private:
    std::string output;
    int current_lat = 0;
    int current_lon = 0;
};

// Encodes geometry into polyline format.
// See: https://developers.google.com/maps/documentation/utilities/polylinealgorithm

template <unsigned POLYLINE_PRECISION = 100000>
std::string encodePolyline(CoordVectorForwardIter begin, CoordVectorForwardIter end)
{
    PolylineEncoder<POLYLINE_PRECISION> encoder(std::distance(begin, end));
    for (auto it = begin; it != end; ++it)
    {
        encoder.append(*it);
    }
    return std::move(encoder).finish();
}

// Decodes geometry from polyline format
// See: https://developers.google.com/maps/documentation/utilities/polylinealgorithm

template <unsigned POLYLINE_PRECISION = 100000>
std::vector<util::Coordinate> decodePolyline(const std::string &polyline)
{
    double polyline_to_coordinate = COORDINATE_PRECISION / POLYLINE_PRECISION;
    std::vector<util::Coordinate> coordinates;
    std::int32_t latitude = 0, longitude = 0;

    std::string::const_iterator first = polyline.begin();
    const std::string::const_iterator last = polyline.end();
    while (first != last)
    {
        const auto dlat = detail::decode_polyline_integer(first, last);
        const auto dlon = detail::decode_polyline_integer(first, last);

        latitude += dlat;
        longitude += dlon;

        coordinates.emplace_back(util::Coordinate{
            util::FixedLongitude{static_cast<std::int32_t>(longitude * polyline_to_coordinate)},
            util::FixedLatitude{static_cast<std::int32_t>(latitude * polyline_to_coordinate)}});
    }
    return coordinates;
}
} // namespace osrm::engine

#endif /* POLYLINECOMPRESSOR_H_ */
