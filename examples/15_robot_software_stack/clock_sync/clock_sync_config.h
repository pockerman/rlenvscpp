#ifndef BITSIM_EXAMPLES_CLOCK_SYNC_CONFIG_H
#define BITSIM_EXAMPLES_CLOCK_SYNC_CONFIG_H

// The configuration of clock_sync, as clock_sync.json gives it: the seed, how long each run lasts,
// how often the table of the clocks samples them, and the runs, each with its stack file. Every
// value is checked as it is read.

#include "bitsim/bitsim_types.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <filesystem>
#include <string>
#include <vector>

namespace clock_sync
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::utils::io::JSONFileReader;
using json = nlohmann::json;

// A run: a title and the stack file, found next to the configuration file
struct RunConfig
{
    RunConfig(const json &run, const std::filesystem::path &directory);

    std::string title;
    std::filesystem::path stack;
};

inline RunConfig::RunConfig(const json &run, const std::filesystem::path &directory)
    : title(run.at("title").get<std::string>()),
      stack(directory / run.at("stack").get<std::string>())
{
}

// Everything in the configuration file
struct ExampleConfig
{
    ExampleConfig(const JSONFileReader &file, const std::filesystem::path &directory);

    // The configuration in the file at path
    static ExampleConfig read_from_file(const std::filesystem::path &path);

    uint_t seed;
    real_t duration;    // [s] of each run
    real_t sample_step; // [s] between two rows of the table of the clocks
    std::vector<RunConfig> runs;
};

inline ExampleConfig::ExampleConfig(const JSONFileReader &file,
                                    const std::filesystem::path &directory)
    : seed(file.get_not_negative<uint_t>("seed")), duration(file.get_positive<real_t>("duration")),
      sample_step(file.get_positive<real_t>("sample_step"))
{
    for (const auto &run : file.get("runs"))
    {
        runs.emplace_back(run, directory);
    }
}

inline ExampleConfig ExampleConfig::read_from_file(const std::filesystem::path &path)
{
    JSONFileReader file(path);
    file.open();
    return ExampleConfig(file, path.parent_path());
}

} // namespace clock_sync
#endif // BITSIM_EXAMPLES_CLOCK_SYNC_CONFIG_H
