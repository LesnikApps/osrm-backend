#include "storage/storage.hpp"

#include "storage/compact_dataset.hpp"
#include "storage/io.hpp"
#include "storage/serialization.hpp"
#include "storage/shared_datatype.hpp"
#include "storage/tar.hpp"

#include "util/exception.hpp"
#include "util/log.hpp"

#include <algorithm>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <string>
#include <utility>
#include <vector>

namespace osrm::storage
{

void populateLayoutFromFile(const std::filesystem::path &path,
                            storage::BaseDataLayout &layout,
                            const std::function<bool(const std::string &)> &include)
{
    tar::FileReader reader(path, tar::FileReader::VerifyFingerprint);

    std::vector<tar::FileReader::FileEntry> entries;
    reader.List(std::back_inserter(entries));

    for (const auto &entry : entries)
    {
        if (entry.name == COMPACT_VERSION_ENTRY || entry.name.starts_with("/preprocessing/"))
            continue;
        if (include && !include(entry.name))
            continue;
        const auto name_end = entry.name.rfind(".meta");
        if (name_end == std::string::npos)
        {
            auto number_of_elements = reader.ReadElementCount64(entry.name);
            layout.SetBlock(entry.name, Block{number_of_elements, entry.size, entry.offset});
        }
    }
}

Storage::Storage(StorageConfig config_) : config(std::move(config_)), m_native_turn_data(false)
{
    const auto path = config.GetPath(".osrm.hsgr");
    tar::FileReader reader(path, tar::FileReader::VerifyFingerprint);
    m_native_turn_data = reader.HasEntry("/ch/turn_penalty/weight");
    std::uint32_t checksum = 0;
    if (reader.ReadElementCount64("/ch/connectivity_checksum") != 1)
        throw util::exception("Invalid connectivity checksum in " + path.string());
    reader.ReadInto("/ch/connectivity_checksum", checksum);
    if (config.IsRequiredConfiguredInput(".osrm.edges"))
    {
        const auto guidance_path = config.GetPath(".osrm.edges");
        tar::FileReader guidance(guidance_path, tar::FileReader::VerifyFingerprint);
        std::uint32_t guidance_checksum = 0;
        try
        {
            if (guidance.ReadElementCount64("/common/connectivity_checksum") != 1)
                throw util::exception("Invalid connectivity checksum element count");
            guidance.ReadInto("/common/connectivity_checksum", guidance_checksum);
        }
        catch (const std::exception &)
        {
            throw util::exception("Invalid connectivity checksum in " + guidance_path.string());
        }
        if (checksum != guidance_checksum)
            throw util::exception("Connectivity checksum " + std::to_string(checksum) + " in " +
                                  path.string() + " does not equal to checksum " +
                                  std::to_string(guidance_checksum) + " in " +
                                  guidance_path.string());
    }
}

std::vector<std::pair<bool, std::filesystem::path>> Storage::GetStaticFiles()
{
    constexpr bool IS_REQUIRED = true;
    constexpr bool IS_OPTIONAL = false;

    std::vector<std::pair<bool, std::filesystem::path>> files = {
        // only present when the profile meshed pedestrian areas
        {IS_OPTIONAL, config.GetPath(".osrm.openareas")},
        {std::filesystem::exists(config.GetPath(".osrm.openareas")),
         config.GetPath(".osrm.openareas.ramIndex")},
        {IS_REQUIRED, config.GetPath(".osrm.ebg_nodes")},
        {IS_REQUIRED, config.GetPath(".osrm.maneuver_overrides")},
        {IS_REQUIRED, config.GetPath(".osrm.nbg_nodes")},
        {IS_REQUIRED, config.GetPath(".osrm.ramIndex")},
        {IS_REQUIRED, config.GetPath(".osrm.properties")},
        {IS_REQUIRED, config.GetPath(".osrm.timestamp")}};

    for (const auto &file : {".osrm.edges", ".osrm.names", ".osrm.icd", ".osrm.tls", ".osrm.tld"})
    {
        if (config.IsRequiredConfiguredInput(file))
        {
            files.push_back({IS_REQUIRED, config.GetPath(file)});
        }
    }

    for (const auto &file : files)
    {
        if (file.first == IS_REQUIRED && !std::filesystem::exists(file.second))
        {
            throw util::exception("Could not find required file(s): " + std::get<1>(file).string());
        }
    }

    return files;
}

std::vector<std::pair<bool, std::filesystem::path>> Storage::GetUpdatableFiles()
{
    constexpr bool IS_REQUIRED = true;

    std::vector<std::pair<bool, std::filesystem::path>> files = {
        {IS_REQUIRED, config.GetPath(".osrm.hsgr")},
        {IS_REQUIRED, config.GetPath(".osrm.datasource_names")},
        {IS_REQUIRED, config.GetPath(".osrm.geometry")},
        {IS_REQUIRED, config.GetPath(".osrm.turn_weight_penalties")},
        {IS_REQUIRED, config.GetPath(".osrm.turn_duration_penalties")}};

    for (const auto &file : files)
    {
        if (file.first == IS_REQUIRED && !std::filesystem::exists(file.second))
        {
            throw util::exception("Could not find required file(s): " + std::get<1>(file).string());
        }
    }

    if (m_native_turn_data)
        std::erase_if(files,
                      [&](const auto &file)
                      {
                          return file.second == config.GetPath(".osrm.turn_weight_penalties") ||
                                 file.second == config.GetPath(".osrm.turn_duration_penalties");
                      });

    return files;
}

std::string Storage::PopulateLayoutWithRTree(storage::BaseDataLayout &layout)
{
    // Figure out the path to the rtree file (it's not a tar file)
    auto absolute_file_index_path = std::filesystem::absolute(config.GetPath(".osrm.fileIndex"));

    // Convert the std::filesystem::path object into a plain string
    // that can then be stored as a member of an allocator object
    auto rtree_filename = absolute_file_index_path.string();

    // Here, we hardcode the special file_index_path block name.
    // The important bit here is that the "offset" is set to zero
    layout.SetBlock("/common/rtree/file_index_path", make_block<char>(rtree_filename.length() + 1));

    return rtree_filename;
}

/**
 * The same again for the r-tree over the meshed open areas, which has a leaf file of its
 * own.  Deliberately a separate function rather than another block in the one above:
 * MMapMemoryAllocator registers the returned string as an entire memory region with the
 * block at offset zero, so a layout holding two of these needs two regions and two
 * strings to point them at.
 *
 * @return the leaf file's path, or an empty string when the dataset has no meshed areas.
 */
std::string Storage::PopulateLayoutWithOpenAreaRTree(storage::BaseDataLayout &layout)
{
    if (!std::filesystem::exists(config.GetPath(".osrm.openareas.fileIndex")))
    {
        return {};
    }

    auto filename = std::filesystem::absolute(config.GetPath(".osrm.openareas.fileIndex")).string();
    layout.SetBlock("/common/open_areas/rtree/file_index_path",
                    make_block<char>(filename.length() + 1));
    return filename;
}

/**
 * This function examines all our data files and figures out how much
 * memory needs to be allocated, and the position of each data structure
 * in that big block.  It updates the fields in the layout parameter.
 */
void Storage::PopulateLayout(storage::BaseDataLayout &layout,
                             const std::vector<std::pair<bool, std::filesystem::path>> &files)
{
    for (const auto &file : files)
    {
        if (std::filesystem::exists(file.second))
        {
            populateLayoutFromFile(
                file.second,
                layout,
                [&](const auto &name)
                {
                    if (m_native_turn_data &&
                        file.second ==
                            std::filesystem::path(config.base_path.string() + ".osrm.edges") &&
                        name.starts_with("/common/turn_data/"))
                        return false;
                    if ((name.starts_with("/common/turn_data/") ||
                         name.starts_with("/ch/turn_data/")) &&
                        !config.IsRequiredConfiguredInput(".osrm.edges"))
                        return false;
                    return true;
                });
        }
    }
}

} // namespace osrm::storage
