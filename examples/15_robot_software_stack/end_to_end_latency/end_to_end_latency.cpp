// How long a robot's software takes from a sensor reading to the motors, and how old the data the
// motors act on is.
//
// An IMU driver reads every 5 ms; an estimator, woken by each reading, publishes a pose; a
// controller reads the latest pose and publishes a command; a motor driver, woken by each
// command, applies it. The data goes /imu, /pose, /cmd_vel: a chain, which the stack file declares
// and the report follows. Three runs, each from its own stack file:
//
// 1. The controller every 20 ms.
// 2. The same controller, its releases 2.5 ms after the IMU's, when a fresh pose is there.
// 3. The controller woken by every pose.
//
// Each run prints a chart of 16 ms, the summary with the chain's end-to-end latency and
// data age, and writes its trace to a CSV file, which python -m bitsim.stack_trace draws as a
// Gantt chart.
//
// Every parameter is in end_to_end_latency.json and the three stack files it names: change them
// and run again.
//
// Usage: end_to_end_latency [--config <file>]
#include "end_to_end_latency_config.h"
#include "end_to_end_latency_tasks.h"

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"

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
using bitsim::runtime::ChainStats;
using bitsim::runtime::StackContext;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::StackSimulationOptions;
using end_to_end_latency::ExampleConfig;
using end_to_end_latency::RunConfig;

const auto CONFIG_FILE = std::string("end_to_end_latency.json");
const auto CHAIN = std::string("imu_to_motors");
const auto TASKS =
    std::vector<std::string>{"imu_driver", "estimator", "controller", "motor_driver"};

// The percentiles the comparison shows
const auto MEDIAN = 0.5;
const auto P95 = 0.95;

// A run's chain, and the share of its core the controller took
struct RunResult
{
    std::string title;
    ChainStats chain;
    real_t controller_cpu; // [%]
};

RunResult show(const ExampleConfig &config, uint_t number, const RunConfig &run)
{
    auto sim = StackSimulation::from_file(run.stack, StackContext{},
                                          StackSimulationOptions{config.seed, true});
    const auto report = sim.run(config.duration);
    report.write_trace(run.trace);

    std::cout << number << ". " << run.title << "\n\n"
              << report.chart(TASKS, config.chart_from, config.chart_to, config.chart_step) << '\n'
              << report.summary() << "\nThe trace is in " << run.trace.string() << "\n\n";
    return {run.title, report.chain(CHAIN),
            100.0 * report.task("controller").cpu_time / report.duration};
}

std::string comparison(const std::vector<RunResult> &results)
{
    std::ostringstream text;
    text << "The chain " << CHAIN
         << ", in the three runs [ms]:\n\n"
            "run                                          latency: median    p95    max"
            "   age: median    p95    max   controller cpu [%]\n"
         << std::fixed << std::setprecision(2);
    for (const auto &result : results)
    {
        const auto &chain = result.chain;
        text << std::left << std::setw(44) << result.title << std::right << std::setw(17)
             << 1000.0 * chain.latency_percentile(MEDIAN) << std::setw(7)
             << 1000.0 * chain.latency_percentile(P95) << std::setw(7)
             << 1000.0 * chain.max_latency() << std::setw(13)
             << 1000.0 * chain.age_percentile(MEDIAN) << std::setw(7)
             << 1000.0 * chain.age_percentile(P95) << std::setw(7) << 1000.0 * chain.max_age()
             << std::setw(21) << result.controller_cpu << '\n';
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
        std::cerr << "Usage: end_to_end_latency [--config <file>]" << std::endl;
        return 1;
    }
    end_to_end_latency::register_stage_type();
    const auto config = ExampleConfig::read_from_file(*file);

    std::vector<RunResult> results;
    for (uint_t i = 0; i < config.runs.size(); ++i)
    {
        results.push_back(show(config, i + 1, config.runs[i]));
    }
    std::cout << comparison(results);
    return 0;
}
