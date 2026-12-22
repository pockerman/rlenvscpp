#ifndef BITSIM_EXAMPLES_CPU_OVERLOAD_CONFIG_H
#define BITSIM_EXAMPLES_CPU_OVERLOAD_CONFIG_H

// The configuration of cpu_overload, as cpu_overload.json gives it: the simulation, the topics,
// the tasks of the stack, the square, and the runs, each with its mapper, if it has one. Every
// value is checked as it is read.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/execution_time_base.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace cpu_overload
{

using bitsim::int_t;
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::ExecutionTimeBase;
using bitsim::runtime::SchedulingPolicy;
using bitsim::utils::io::get_not_negative;
using bitsim::utils::io::get_positive;
using bitsim::utils::io::JSONFileReader;
using json = nlohmann::json;

// The square, and how the controller drives it
struct SquareConfig
{
    explicit SquareConfig(const json &square);

    real_t side;              // [m]
    real_t speed;             // [m/s] along a side
    real_t heading_gain;      // [1/s] holding the heading of a side
    real_t turn_gain;         // [1/s] turning on the spot
    real_t max_turn_rate;     // [rad/s]
    real_t heading_tolerance; // [rad] when a turn is done
    real_t stop_distance;     // [m] the sonar stops the robot closer than this
};

inline SquareConfig::SquareConfig(const json &square)
    : side(get_positive<real_t>(square, "side")), speed(get_positive<real_t>(square, "speed")),
      heading_gain(get_positive<real_t>(square, "heading_gain")),
      turn_gain(get_positive<real_t>(square, "turn_gain")),
      max_turn_rate(get_positive<real_t>(square, "max_turn_rate")),
      heading_tolerance(get_positive<real_t>(square, "heading_tolerance")),
      stop_distance(get_not_negative<real_t>(square, "stop_distance"))
{
}

// The time a message takes on every topic: a copy within a process, a context switch to another
// process on the same core, an inter-process transfer to another core [s]; how many messages a
// subscriber keeps, and the probability that one is lost
struct TopicTiming
{
    explicit TopicTiming(const json &topics);

    uint_t depth;
    real_t same_process;
    real_t same_core;
    real_t other_core;
    real_t loss;
};

inline TopicTiming::TopicTiming(const json &topics)
    : depth(get_positive<uint_t>(topics, "depth")),
      same_process(get_not_negative<real_t>(topics, "same_process_latency")),
      same_core(get_not_negative<real_t>(topics, "same_core_latency")),
      other_core(get_not_negative<real_t>(topics, "other_core_latency")),
      loss(get_not_negative<real_t>(topics, "loss"))
{
}

// The rate, the execution time and the priority of a task. A period of 0 releases the task by its
// triggers only; the execution time is any model ExecutionTimeBase builds from JSON
struct TaskTiming
{
    explicit TaskTiming(const json &task);

    real_t period; // [s]
    std::shared_ptr<ExecutionTimeBase> execution;
    int_t priority;
};

inline TaskTiming::TaskTiming(const json &task)
    : period(get_not_negative<real_t>(task, "period")),
      execution(ExecutionTimeBase::create(task.at("execution"))),
      priority(task.at("priority").get<int_t>())
{
}

// The scheduling policies by the names a configuration gives them
const auto POLICIES =
    std::map<std::string, SchedulingPolicy>{{"FIFO", SchedulingPolicy::FIFO},
                                            {"ROUND_ROBIN", SchedulingPolicy::ROUND_ROBIN},
                                            {"NORMAL", SchedulingPolicy::NORMAL}};

inline void check_policy(const std::string &name)
{
    if (POLICIES.count(name) == 0)
    {
        throw std::invalid_argument("cpu_overload: no scheduling policy " + name +
                                    "; FIFO, ROUND_ROBIN or NORMAL");
    }
}

inline SchedulingPolicy read_policy(const json &object, const std::string &key)
{
    const auto name = object.at(key).get<std::string>();
    check_policy(name);
    return POLICIES.at(name);
}

// The load a run adds: a periodic task, "mapper", in a process of its own, "mapping", on the core
// of the stack. Its priority counts only under FIFO and ROUND_ROBIN
struct LoadConfig
{
    explicit LoadConfig(const json &load);

    SchedulingPolicy policy;
    TaskTiming timing;
};

inline LoadConfig::LoadConfig(const json &load) : policy(read_policy(load, "policy")), timing(load)
{
}

// A run: the policy of the stack's process, and the mapper, if there is one
struct RunConfig
{
    explicit RunConfig(const json &run);

    std::string title;
    SchedulingPolicy stack_policy;
    std::optional<LoadConfig> mapper;
};

inline RunConfig::RunConfig(const json &run)
    : title(run.at("title").get<std::string>()), stack_policy(read_policy(run, "stack_policy"))
{
    if (run.contains("mapper"))
    {
        mapper.emplace(run.at("mapper"));
    }
}

// Where a task finds a value in a sensor's SensorReading: the positions, in its values, of the
// gyroscope's vertical axis in the IMU's and of the range in the sonar's
struct ReadingsConfig
{
    explicit ReadingsConfig(const json &readings);

    uint_t gyro_z;
    uint_t range;
};

inline ReadingsConfig::ReadingsConfig(const json &readings)
    : gyro_z(get_not_negative<uint_t>(readings, "imu_gyro_z")),
      range(get_not_negative<uint_t>(readings, "sonar_range"))
{
}

// Everything in the configuration file
struct ExampleConfig
{
    explicit ExampleConfig(const JSONFileReader &file);

    // The configuration in the file at path
    static ExampleConfig read_from_file(const std::filesystem::path &path);

    std::string robot;   // a file in bitsim's robots directory
    real_t plant_step;   // [s] of Chrono
    real_t run_step;     // [s] between two checks of whether the square is done
    real_t max_run_time; // [s]
    real_t chart_from;   // [s]
    real_t chart_to;     // [s]
    real_t chart_step;   // [s] a column of the chart
    TopicTiming topics;
    ReadingsConfig readings;
    int_t process_priority;
    std::map<std::string, TaskTiming> tasks;
    SquareConfig square;
    std::vector<RunConfig> runs;
};

inline ExampleConfig::ExampleConfig(const JSONFileReader &file)
    : robot(file.get("robot").get<std::string>()),
      plant_step(get_positive<real_t>(file.get("simulation"), "plant_step")),
      run_step(get_positive<real_t>(file.get("simulation"), "run_step")),
      max_run_time(get_positive<real_t>(file.get("simulation"), "max_run_time")),
      chart_from(get_not_negative<real_t>(file.get("chart"), "from")),
      chart_to(get_positive<real_t>(file.get("chart"), "to")),
      chart_step(get_positive<real_t>(file.get("chart"), "step")), topics(file.get("topics")),
      readings(file.get("readings")), process_priority(file.get("process_priority").get<int_t>()),
      square(file.get("square"))
{
    for (const auto &[name, task] : file.get("tasks").items())
    {
        tasks.emplace(name, TaskTiming(task));
    }
    for (const auto &run : file.get("runs"))
    {
        runs.emplace_back(run);
    }
}

inline ExampleConfig ExampleConfig::read_from_file(const std::filesystem::path &path)
{
    JSONFileReader file(path);
    file.open();
    return ExampleConfig(file);
}

} // namespace cpu_overload
#endif // BITSIM_EXAMPLES_CPU_OVERLOAD_CONFIG_H
