#include "engine/datafacade/mmap_memory_allocator.hpp"

#include "storage/block.hpp"
#include "storage/compact_dataset.hpp"
#include "storage/io.hpp"
#include "storage/serialization.hpp"
#include "storage/storage.hpp"
#include "storage/view_factory.hpp"

#include "util/log.hpp"
#include "util/mmap_file.hpp"

#include <algorithm>
#include <cstdint>

#ifdef __linux__
#include <sys/mman.h>
#endif

namespace osrm::engine::datafacade
{

MMapMemoryAllocator::MMapMemoryAllocator(const storage::StorageConfig &config)
{
    (void)storage::isCompactDataset(config.base_path);
    storage::Storage storage(config);
    std::vector<storage::SharedDataIndex::AllocatedRegion> allocated_regions;

    {
        std::unique_ptr<storage::BaseDataLayout> fake_layout =
            std::make_unique<storage::TarDataLayout>();

        // Convert the boost::filesystem::path object into a plain string
        // that's stored as a member of this allocator object
        rtree_filename = storage.PopulateLayoutWithRTree(*fake_layout);

        // Now, we add one more AllocatedRegion, with it's start address as the start
        // of the rtree_filename string we've saved.  In the fake_layout, we've
        // stated that the data is at offset 0, which is where the string starts
        // at it's own memory address.
        // The syntax &(rtree_filename[0]) gets the memory address of the first char.
        allocated_regions.push_back({rtree_filename.data(), std::move(fake_layout)});
    }

    {
        // and the same trick again for the open areas' own r-tree.  It has to be a region
        // of its own: each of these layouts puts its single block at offset zero, so two
        // blocks in one layout would send the second one off the end of the first string.
        std::unique_ptr<storage::BaseDataLayout> fake_layout =
            std::make_unique<storage::TarDataLayout>();

        open_area_rtree_filename = storage.PopulateLayoutWithOpenAreaRTree(*fake_layout);
        if (!open_area_rtree_filename.empty())
        {
            allocated_regions.push_back({open_area_rtree_filename.data(), std::move(fake_layout)});
        }
    }

    auto files = storage.GetStaticFiles();
    auto updatable_files = storage.GetUpdatableFiles();
    files.insert(files.end(), updatable_files.begin(), updatable_files.end());
    mapped_memory_files.reserve(files.size());
    allocated_regions.reserve(allocated_regions.size() + files.size());
    const std::string compact_node_key =
        std::string("/common/ebg_node_data") + extractor::NodeBlock::ENTRY;

    for (const auto &file : files)
    {
        if (std::filesystem::exists(file.second))
        {
            std::unique_ptr<storage::BaseDataLayout> layout =
                std::make_unique<storage::TarDataLayout>();
            boost::iostreams::mapped_file_source mapped_memory_file;
            const auto mapped = util::mmapFile<char>(file.second, mapped_memory_file);
            auto *data = const_cast<char *>(mapped.data());
            mapped_memory_files.push_back(std::move(mapped_memory_file));
            storage.PopulateLayout(*layout, {file});
            if (layout->HasBlock(compact_node_key))
            {
                const auto offset =
                    reinterpret_cast<std::uintptr_t>(layout->GetBlockPtr(data, compact_node_key)) -
                    reinterpret_cast<std::uintptr_t>(data);
                if (offset > mapped.size() ||
                    layout->GetBlockSize(compact_node_key) > mapped.size() - offset)
                    throw util::exception(
                        "Compact edge-based node payload exceeds the mapped file");
            }
            allocated_regions.push_back({data, std::move(layout)});
        }
    }
    index = storage::SharedDataIndex{std::move(allocated_regions)};
    storage.ValidateConnectivity(index);
    const auto compact = storage::make_compact_ebn_view(index, "/common/ebg_node_data");
    const auto blocks = compact.blocks();
    const auto page_blocks =
        boost::iostreams::mapped_file_source::alignment() / sizeof(extractor::NodeBlock);
    constexpr std::size_t blocks_per_batch = 4096;
    for (std::size_t first = 0; first < blocks.size(); first += blocks_per_batch)
    {
        const auto batch = blocks.subspan(first, std::min(blocks.size() - first, blocks_per_batch));
        compact.validateBlocks(batch);
        // Include the end of the previous batch once its last partial page is fully validated.
        const auto overlap = std::min(first, page_blocks);
        const auto validated = blocks.subspan(first - overlap, overlap + batch.size());
        releaseReadOnlyPages(validated.data(), validated.size_bytes());
    }
    compact.validateUnusedRecords();
}

MMapMemoryAllocator::~MMapMemoryAllocator() {}

const storage::SharedDataIndex &MMapMemoryAllocator::GetIndex() { return index; }

void MMapMemoryAllocator::releaseReadOnlyPages(const void *data, std::size_t size)
{
#ifdef __linux__
    // Leave any neighboring graph data on the first and last partial pages mapped.
    const auto address = reinterpret_cast<std::uintptr_t>(data);
    const auto page_size =
        static_cast<std::uintptr_t>(boost::iostreams::mapped_file_source::alignment());
    const auto begin = address + (page_size - address % page_size) % page_size;
    const auto limit = address + size;
    const auto end = limit - limit % page_size;
    if (begin < end)
        ::madvise(reinterpret_cast<void *>(begin), end - begin, MADV_DONTNEED);
#else
    (void)data;
    (void)size;
#endif
}

} // namespace osrm::engine::datafacade
