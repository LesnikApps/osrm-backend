#include "contractor/metric_validation.hpp"
#include "contractor/query_graph.hpp"
#include "extractor/files.hpp"
#include "storage/io.hpp"
#include "storage/storage.hpp"
#include "storage/storage_config.hpp"
#include "osrm/contractor.hpp"
#include "osrm/contractor_config.hpp"
#include "osrm/exception.hpp"
#include "util/log.hpp"
#include "util/mmap_file.hpp"
#include "util/timezones.hpp"
#include "util/version.hpp"

#include "util/program_options_path.hpp"
#include <boost/program_options.hpp>
#include <boost/program_options/errors.hpp>

#include <algorithm>
#include <array>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <new>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "util/meminfo.hpp"

namespace contractor = osrm::contractor;
namespace storage = osrm::storage;
namespace util = osrm::util;

enum class return_code : unsigned
{
    ok,
    fail,
    exit
};

namespace
{
void reportWeightDurationMismatches(const std::filesystem::path &path)
{
    storage::TarDataLayout layout;
    constexpr std::string_view edge_array_suffix = "/contracted_graph/edge_array";
    constexpr std::string_view duration_edge_array_suffix = contractor::DURATION_EDGE_ARRAY;
    storage::populateLayoutFromFile(path,
                                    layout,
                                    [&](const std::string &name)
                                    {
                                        return (name.starts_with("/ch/metrics/") &&
                                                (name.ends_with(edge_array_suffix) ||
                                                 name.ends_with(duration_edge_array_suffix))) ||
                                               name.starts_with("/ch/turn_penalty/");
                                    });
    std::vector<std::string> metrics;
    layout.List("/ch/metrics/", std::back_inserter(metrics));
    if (metrics.empty())
        throw util::exception("No CH metrics in " + path.string());

    boost::iostreams::mapped_file_source mapping;
    const auto mapped = util::mmapFile<char>(path, mapping);
    const auto get_array = [&]<typename T>(const std::string &name)
    {
        const auto size = layout.GetBlockSize(name);
        const auto count = layout.GetBlockEntries(name);
        if (size % sizeof(T) != 0 || size / sizeof(T) != count)
            throw util::exception("Invalid array in " + path.string() + " " + name);
        return std::span{
            static_cast<const T *>(layout.GetBlockPtr(const_cast<char *>(mapped.data()), name)),
            count};
    };

    for (const auto &metric : metrics)
    {
        const auto duration_edges = metric + std::string(duration_edge_array_suffix);
        std::array<contractor::MetricCounts, 2> counts{};
        const auto tally = [&](const auto &edges)
        {
            for (const auto &edge : edges)
            {
                const auto &data = edge.data;
                auto &category = counts[data.shortcut];
                ++category.total;
                category.invalid_weights += data.weight == INVALID_EDGE_WEIGHT;
                category.invalid_durations += data.GetDuration() == INVALID_EDGE_DURATION;
                category.mismatches +=
                    osrm::alias_cast<EdgeDuration>(data.weight) != data.GetDuration();
            }
        };
        if (layout.HasBlock(duration_edges))
            tally(get_array.template operator()<contractor::DurationGraphView::EdgeArrayEntry>(
                duration_edges));
        else
            tally(get_array.template operator()<contractor::QueryGraphView::EdgeArrayEntry>(
                metric + std::string(edge_array_suffix)));

        std::cout << metric.substr(std::string_view("/ch/metrics/").size()) << '\n'
                  << "  Original edges with unequal weight and duration: " << counts[0].mismatches
                  << " / " << counts[0].total
                  << " (invalid weight/duration: " << counts[0].invalid_weights << '/'
                  << counts[0].invalid_durations << ")\n"
                  << "  Shortcuts with unequal weight and duration: " << counts[1].mismatches
                  << " / " << counts[1].total
                  << " (invalid weight/duration: " << counts[1].invalid_weights << '/'
                  << counts[1].invalid_durations << ")\n";
    }

    const auto report_penalties =
        [](std::string_view kind, const auto &weights, const auto &durations)
    {
        if (weights.size() != durations.size())
            throw util::exception("Different turn penalty array lengths");
        std::size_t mismatches = 0;
        for (std::size_t i = 0; i < weights.size(); ++i)
            mismatches += weights[i] != durations[i];
        std::cout << "  " << kind << " turns with unequal weight and duration: " << mismatches
                  << " / " << weights.size() << " (invalid weight/duration: "
                  << std::ranges::count(weights, INVALID_TURN_PENALTY) << '/'
                  << std::ranges::count(durations, INVALID_TURN_PENALTY) << ")\n";
    };
    if (layout.HasBlock("/ch/turn_penalty/weight"))
    {
        const auto weights = get_array.template operator()<TurnPenalty>("/ch/turn_penalty/weight");
        const auto durations =
            layout.HasBlock("/ch/turn_penalty/duration")
                ? get_array.template operator()<TurnPenalty>("/ch/turn_penalty/duration")
                : weights;
        report_penalties("Query", weights, durations);
    }

    auto turn_weights = path;
    turn_weights.replace_extension(".turn_weight_penalties");
    auto turn_durations = path;
    turn_durations.replace_extension(".turn_duration_penalties");
    if (std::filesystem::exists(turn_weights) && std::filesystem::exists(turn_durations))
    {
        std::vector<TurnPenalty> weights, durations;
        osrm::extractor::files::readTurnWeightPenalty(turn_weights, weights);
        osrm::extractor::files::readTurnDurationPenalty(turn_durations, durations);
        report_penalties("Preprocessing", weights, durations);
    }

    auto geometry = path;
    geometry.replace_extension(".geometry");
    if (std::filesystem::exists(geometry))
    {
        const auto counts = contractor::checkSegmentMetrics(geometry);
        std::cout << "  Directed segments with unequal weight and duration: " << counts.mismatches
                  << " / " << counts.total
                  << " (invalid weight/duration: " << counts.invalid_weights << '/'
                  << counts.invalid_durations << ")\n";
    }
}
} // namespace

return_code parseArguments(int argc,
                           char *argv[],
                           std::string &verbosity,
                           contractor::ContractorConfig &contractor_config,
                           bool &check_weight_duration)
{
    // declare a group of options that will be allowed only on command line
    boost::program_options::options_description generic_options("Options");
    generic_options.add_options()("version,v", "Show version")("help,h", "Show this help message")(
        "list-inputs", "List required and optional input file extensions")(
        "verbosity,l",
        boost::program_options::value<std::string>(&verbosity)->default_value("INFO"),
        std::string("Log verbosity level: " + util::LogPolicy::GetLevels()).c_str());

    // declare a group of options that will be allowed on command line
    boost::program_options::options_description config_options("Configuration");
    config_options.add_options()(
        "check-weight-duration",
        boost::program_options::bool_switch(&check_weight_duration),
        "Report unequal stored weights and durations in the existing CH graph and exit")(
        "rql-index",
        boost::program_options::bool_switch(&contractor_config.rql_index),
        "Index immutable edge-expanded records for the standalone RQL engine")(
        "threads,t",
        boost::program_options::value<unsigned int>(&contractor_config.requested_num_threads)
            ->default_value(std::thread::hardware_concurrency()),
        "Number of threads to use")(
        "segment-speed-file",
        boost::program_options::value<std::vector<std::string>>(
            &contractor_config.updater_config.segment_speed_lookup_paths)
            ->composing(),
        "Lookup files containing nodeA, nodeB, speed data to adjust edge weights")(
        "turn-penalty-file",
        boost::program_options::value<std::vector<std::string>>(
            &contractor_config.updater_config.turn_penalty_lookup_paths)
            ->composing(),
        "Lookup files containing from_, to_, via_nodes, and turn penalties to adjust turn weights")(
        "edge-weight-updates-over-factor",
        boost::program_options::value<double>(
            &contractor_config.updater_config.log_edge_updates_factor)
            ->default_value(0.0),
        "Use with `--segment-speed-file`. Provide an `x` factor, by which Extractor will log edge "
        "weights updated by more than this factor")(
        "parse-conditionals-from-now",
        boost::program_options::value<std::time_t>(&contractor_config.updater_config.valid_now)
            ->default_value(0),
        "Optional for conditional turn restriction parsing, provide a UTC time stamp from "
        "which "
        "to evaluate the validity of conditional turn restrictions")(
        "time-zone-file",
        boost::program_options::value<std::string>(&contractor_config.updater_config.tz_file_path),
        "Required for conditional turn restriction parsing, provide a geojson file containing "
        "time zone boundaries")(
        "output,o",
        boost::program_options::value<std::filesystem::path>(&contractor_config.output_path),
        "Output base path for generated files (default: same as input)");

    // hidden options, will be allowed on command line, but will not be shown to the user
    boost::program_options::options_description hidden_options("Hidden options");
    hidden_options.add_options()(
        "input,i",
        boost::program_options::value<std::filesystem::path>(&contractor_config.base_path),
        "Input file in .osm, .osm.bz2 or .osm.pbf format");

    // positional option
    boost::program_options::positional_options_description positional_options;
    positional_options.add("input", 1);

    // combine above options for parsing
    boost::program_options::options_description cmdline_options;
    cmdline_options.add(generic_options).add(config_options).add(hidden_options);

    const auto *executable = argv[0];
    boost::program_options::options_description visible_options(
        "Usage: " + std::filesystem::path(executable).filename().string() +
        " <input.osrm> [options]");
    visible_options.add(generic_options).add(config_options);

    // parse command line options
    boost::program_options::variables_map option_variables;
    try
    {
        boost::program_options::store(boost::program_options::command_line_parser(argc, argv)
                                          .options(cmdline_options)
                                          .positional(positional_options)
                                          .run(),
                                      option_variables);
    }
    catch (const boost::program_options::error &e)
    {
        util::Log(logERROR) << e.what();
        return return_code::fail;
    }

    if (option_variables.contains("version"))
    {
        std::cout << OSRM_VERSION << std::endl;
        return return_code::exit;
    }

    if (option_variables.contains("help"))
    {
        std::cout << visible_options;
        return return_code::exit;
    }

    if (option_variables.contains("list-inputs"))
    {
        contractor::ContractorConfig config;
        std::set<std::string> seen;
        config.ListInputFiles(std::cout, seen);
        config.updater_config.ListInputFiles(std::cout, seen);
        return return_code::exit;
    }

    boost::program_options::notify(option_variables);

    if (!option_variables.contains("input"))
    {
        std::cout << visible_options;
        return return_code::fail;
    }

    return return_code::ok;
}

int main(int argc, char *argv[])
try
{
    util::LogPolicy::GetInstance().Unmute();
    std::string verbosity;
    contractor::ContractorConfig contractor_config;
    bool check_weight_duration = false;

    const return_code result =
        parseArguments(argc, argv, verbosity, contractor_config, check_weight_duration);

    if (return_code::fail == result)
    {
        return EXIT_FAILURE;
    }

    if (return_code::exit == result)
    {
        return EXIT_SUCCESS;
    }

    util::LogPolicy::GetInstance().SetLevel(verbosity);

    contractor_config.UseDefaultOutputNames(contractor_config.base_path);

    if (check_weight_duration)
    {
        reportWeightDurationMismatches(contractor_config.GetPath(".osrm.hsgr"));
        return EXIT_SUCCESS;
    }

    if (!contractor_config.output_path.empty())
    {
        // Strip known extensions from the user-provided output path
        std::string path = contractor_config.output_path.string();
        const std::array<std::string, 6> known_extensions{
            {".osm.bz2", ".osm.pbf", ".osm.xml", ".pbf", ".osm", ".osrm"}};
        for (const auto &ext : known_extensions)
        {
            const auto pos = path.find(ext);
            if (pos != std::string::npos)
            {
                path.replace(pos, ext.size(), "");
                break;
            }
        }
        contractor_config.output_path = path;
    }

    if (1 > contractor_config.requested_num_threads)
    {
        util::Log(logERROR) << "Number of threads must be 1 or larger";
        return EXIT_FAILURE;
    }

    const unsigned recommended_num_threads = std::thread::hardware_concurrency();

    if (recommended_num_threads != contractor_config.requested_num_threads)
    {
        util::Log(logWARNING) << "The recommended number of threads is " << recommended_num_threads
                              << "! This setting may have performance side-effects.";
    }

    if (!contractor_config.IsValid())
    {
        return EXIT_FAILURE;
    }

    util::Log() << "Input file: " << contractor_config.base_path.string() << ".osrm";
    util::Log() << "Threads: " << contractor_config.requested_num_threads;

    osrm::contract(contractor_config);

    util::DumpMemoryStats();

    return EXIT_SUCCESS;
}
catch (const osrm::RuntimeError &e)
{
    util::DumpMemoryStats();
    util::Log(logERROR) << e.what();
    return e.GetCode();
}
catch (const util::exception &e)
{
    util::DumpMemoryStats();
    util::Log(logERROR) << e.what();
    return EXIT_FAILURE;
}
catch (const std::bad_alloc &e)
{
    util::DumpMemoryStats();
    util::Log(logERROR) << e.what();
    util::Log(logERROR) << "Please provide more memory or consider using a larger swapfile";
    return EXIT_FAILURE;
}
#ifdef _WIN32
catch (const std::exception &e)
{
    util::Log(logERROR) << "[exception] " << e.what();
    return EXIT_FAILURE;
}
#endif
