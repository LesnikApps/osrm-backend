#include "contractor/metric_validation.hpp"

#include "storage/storage.hpp"
#include "storage/view_factory.hpp"

#include "util/mmap_file.hpp"

namespace osrm::contractor
{
MetricCounts checkSegmentMetrics(const std::filesystem::path &path)
{
    auto layout = std::make_unique<storage::TarDataLayout>();
    storage::populateLayoutFromFile(path, *layout);
    boost::iostreams::mapped_file_source mapping;
    const auto mapped = util::mmapFile<char>(path, mapping);
    std::vector<storage::SharedDataIndex::AllocatedRegion> regions;
    regions.push_back({const_cast<char *>(mapped.data()), std::move(layout)});
    const storage::SharedDataIndex index{std::move(regions)};
    const auto data = storage::make_segment_data_view(index, "/common/segment_data");
    MetricCounts counts;
    const auto compare = [&](const auto &weights, const auto &durations)
    {
        counts.total += weights.size();
        for (std::size_t i = 0; i < weights.size(); ++i)
        {
            const auto weight = weights[i];
            const auto duration = durations[i];
            counts.invalid_weights += weight == INVALID_SEGMENT_WEIGHT;
            counts.invalid_durations += duration == INVALID_SEGMENT_DURATION;
            counts.mismatches += alias_cast<SegmentDuration>(weight) != duration;
        }
    };
    for (std::size_t geometry = 0; geometry < data.GetNumberOfGeometries(); ++geometry)
    {
        compare(data.GetForwardWeights(geometry), data.GetForwardDurations(geometry));
        compare(data.GetReverseWeights(geometry), data.GetReverseDurations(geometry));
    }
    return counts;
}
} // namespace osrm::contractor
