#ifndef BITSIM_EXAMPLES_END_TO_END_LATENCY_CONFIG_H
#define BITSIM_EXAMPLES_END_TO_END_LATENCY_CONFIG_H

// The configuration of end_to_end_latency, as end_to_end_latency.json gives it: the seed, how
// long each run lasts, the interval of the chart, and the runs, each with its stack file and the
// file its trace goes to. Every value is checked as it is read.

#include "bitsim/bitsim_types.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <filesystem>
#include <string>
#include <vector>

namespace end_to_end_latency
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::utils::io::get_not_negative;
using bitsim::utils::io::get_positive;
using bitsim::utils::io::JSONFileReader;
using json = nlohmann::json;

// A run: a title, the stack file, and where the trace goes. The stack file is found next to the
// configuration file
struct RunConfig
{
    RunConfig(const json &run, const std::filesystem::path &directory);

    std::string title;
    std::filesystem::path stack;
    std::filesystem::path trace;
};

inline RunConfig::RunConfig(const json &run, const std::filesystem::path &directory)
    : title(run.at("title").get<std::string>()),
      stack(directory / run.at("stack").get<std::string>()),
      trace(run.at("trace").get<std::string>())
{
}

// Everything in the configuration file
struct ExampleConfig
{
    ExampleConfig(const JSONFileReader &file, const std::filesystem::path &directory);

    // The configuration in the file at path
    static ExampleConfig read_from_file(const std::filesystem::path &path);

    uint_t seed;
    real_t duration;   // [s] of each run
    real_t chart_from; // [s]
    real_t chart_to;   // [s]
    real_t chart_step; // [s] a column of the chart
    std::vector<RunConfig> runs;
};

inline ExampleConfig::ExampleConfig(const JSONFileReader &file,
                                    const std::filesystem::path &directory)
    : seed(file.get_not_negative<uint_t>("seed")), duration(file.get_positive<real_t>("duration")),
      chart_from(get_not_negative<real_t>(file.get("chart"), "from")),
      chart_to(get_positive<real_t>(file.get("chart"), "to")),
      chart_step(get_positive<real_t>(file.get("chart"), "step"))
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

} // namespace end_to_end_latency
#endif // BITSIM_EXAMPLES_END_TO_END_LATENCY_CONFIG_H
