// What two clocks that disagree do to a robot's data, and how synchronising them over topics, as
// NTP does, puts it right.
//
// The robot's computer runs an IMU driver every 5 ms and a fusion task; a camera on a computer of
// its own takes an image every 33 ms and sends it over. The fusion pairs each image with the IMU
// reading whose stamp is nearest the image's, as a visual-inertial estimator does. The camera's
// clock is 12 ms behind the robot's and runs 150 ppm slow, so its stamps are wrong, and the pairs
// are too. Four runs, each from its own stack file:
//
// 1. No synchronisation.
// 2. NTP every second: the camera asks the robot for the time, and steps its clock by the offset
//    it measures.
// 3. NTP every second, which corrects the clock's rate as well.
// 4. As 3, with a request that takes 3 ms and an answer 0.5 ms.
//
// Each run prints its summary, with the clocks at the end; then a table of how far the camera's
// clock was from the robot's, and one of how far apart the pairs were.
//
// Every parameter is in clock_sync.json and the four stack files it names: change them and run
// again.
//
// Usage: clock_sync [--config <file>]
#include "clock_sync_config.h"
#include "clock_sync_tasks.h"

#include "bitsim/bitsim_types.h"
#include "bitsim/maths/math_utils.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::StackContext;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::StackSimulationOptions;
using clock_sync::ExampleConfig;
using clock_sync::FusionTask;
using clock_sync::PairingStats;
using clock_sync::RunConfig;

const auto CONFIG_FILE = std::string("clock_sync.json");
const auto ROBOT = std::string("robot");
const auto CAMERA = std::string("camera");
const auto FUSION = std::string("fusion");

// What a run gives
struct RunResult
{
    std::string title;
    StackReport report;
    PairingStats pairing_stats;
};

RunResult show(const ExampleConfig &config, uint_t number, const RunConfig &run)
{
    auto sim = StackSimulation::from_file(run.stack, StackContext{},
                                          StackSimulationOptions{config.seed, false});
    const auto report = sim.run(config.duration);
    std::cout << number << ". " << run.title << "\n\n" << report.summary() << '\n';
    return {run.title, report, sim.task<FusionTask>(FUSION)->pairing_stats()};
}

// How far the camera's clock is ahead of the robot's at the true time t [s]
real_t offset_at(const StackReport &report, real_t t)
{
    return report.process(CAMERA).clock.at(t) - report.process(ROBOT).clock.at(t);
}

std::string clock_table(const ExampleConfig &config, const std::vector<RunResult> &results)
{
    std::ostringstream text;
    text << "The camera's clock less the robot's [ms]:\n\n  time [s]";
    for (uint_t i = 0; i < results.size(); ++i)
    {
        text << std::setw(10) << "run " + std::to_string(i + 1);
    }
    text << '\n' << std::fixed;
    const auto n_rows = static_cast<uint_t>(std::floor(config.duration / config.sample_step));
    for (uint_t k = 0; k <= n_rows; ++k)
    {
        const auto t = config.sample_step * static_cast<real_t>(k);
        text << std::setprecision(1) << std::setw(10) << t << std::setprecision(3);
        for (const auto &result : results)
        {
            text << std::setw(10) << 1000.0 * offset_at(result.report, t);
        }
        text << '\n';
    }
    return text.str();
}

std::string pairing_table(const std::vector<RunResult> &results)
{
    std::ostringstream text;
    text << "Each image and the IMU reading the fusion paired it with, apart in true time [ms]:\n\n"
            "run                                          images   mean |error|   max |error|"
            "   right [%]\n"
         << std::fixed;
    for (const auto &result : results)
    {
        const auto &errors = result.pairing_stats.errors;
        std::vector<real_t> sizes(errors.size());
        std::transform(errors.begin(), errors.end(), sizes.begin(),
                       [](real_t error) { return std::abs(error); });
        const auto n_images = static_cast<real_t>(std::max<uint_t>(sizes.size(), 1));
        text << std::left << std::setw(44) << result.title << std::right << std::setw(7)
             << sizes.size() << std::setprecision(3) << std::setw(15)
             << (sizes.empty() ? 0.0 : 1000.0 * bitsim::maths::mean(sizes)) << std::setw(14)
             << (sizes.empty() ? 0.0 : 1000.0 * *std::max_element(sizes.begin(), sizes.end()))
             << std::setprecision(1) << std::setw(12)
             << 100.0 * static_cast<real_t>(result.pairing_stats.n_right) / n_images << '\n';
    }
    return text.str();
}

// The file given with --config, or the example's own; none for other arguments
std::optional<std::filesystem::path> config_file(int argc, char **argv)
{
    if (argc == 1)
    {
        return std::filesystem::path(CONFIG_FILE);
    }
    if (argc == 3 && std::string(argv[1]) == "--config")
    {
        return std::filesystem::path(argv[2]);
    }
    return std::nullopt;
}

} // namespace

int main(int argc, char **argv)
{
    const auto file = config_file(argc, argv);
    if (!file)
    {
        std::cerr << "Usage: clock_sync [--config <file>]" << std::endl;
        return 1;
    }
    clock_sync::register_task_types();
    const auto config = ExampleConfig::read_from_file(*file);

    std::vector<RunResult> results;
    for (uint_t i = 0; i < config.runs.size(); ++i)
    {
        results.push_back(show(config, i + 1, config.runs[i]));
    }
    std::cout << clock_table(config, results) << '\n' << pairing_table(results);
    return 0;
}
