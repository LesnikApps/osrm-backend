#ifndef OSRM_CONTRACTOR_METRIC_VALIDATION_HPP
#define OSRM_CONTRACTOR_METRIC_VALIDATION_HPP

#include <cstddef>
#include <filesystem>

namespace osrm::contractor
{
struct MetricCounts
{
    std::size_t total = 0;
    std::size_t mismatches = 0;
    std::size_t invalid_weights = 0;
    std::size_t invalid_durations = 0;
};

MetricCounts checkSegmentMetrics(const std::filesystem::path &path);
} // namespace osrm::contractor

#endif
