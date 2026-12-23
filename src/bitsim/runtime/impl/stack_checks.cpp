#include "bitsim/runtime/impl/stack_checks.h"

#include <set>
#include <stdexcept>

namespace bitsim
{
namespace runtime
{
namespace impl
{

void check_core(const CoreConfig &config, const std::vector<Core> &cores)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackSimulation: core " + config.name + " " + what); };

    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a core needs a name");
    }
    if (find_named(cores, config.name))
    {
        fail("is there twice");
    }
    if (to_time(config.round_robin_slice) <= 0)
    {
        fail("needs a positive round-robin slice");
    }
    if (to_time(config.normal_latency) <= 0 || to_time(config.normal_min_granularity) <= 0)
    {
        fail("needs a positive latency and minimum granularity");
    }
    if (to_time(config.normal_wakeup_granularity) < 0)
    {
        fail("has a negative wakeup granularity");
    }
}

// Checks cores to be added together: each, and that no name is given twice
void check_cores(const std::vector<std::string> &names, const std::vector<Core> &cores)
{
    std::set<std::string> seen;
    for (const auto &name : names)
    {
        check_core(CoreConfig{name}, cores);
        if (!seen.insert(name).second)
        {
            throw std::invalid_argument("StackSimulation: core " + name + " is there twice");
        }
    }
}

// Checks a process, and returns the index of its core
uint_t check_process(const ProcessConfig &config, const std::vector<Core> &cores,
                     const std::vector<Process> &processes)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackSimulation: process " + config.name + " " + what); };

    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a process needs a name");
    }
    if (find_named(processes, config.name))
    {
        fail("is there twice");
    }
    if (is_real_time(config.policy) &&
        (config.priority < MIN_PRIORITY || config.priority > MAX_PRIORITY))
    {
        fail("has a priority that is not from 1 to 99");
    }
    if (config.nice < MIN_NICE || config.nice > MAX_NICE)
    {
        fail("has a nice value that is not from -20 to 19");
    }
    if (!(config.clock.drift_ppm > -1.0e6) || !(config.clock.jitter >= 0.0))
    {
        fail("has a clock that does not move forward, or a negative jitter");
    }
    const auto core = find_named(cores, config.core);
    if (!core)
    {
        fail("is on core " + config.core + ", which the simulation does not have");
    }
    return *core;
}

// Checks a task, and returns the index of its process
uint_t check_task(const TaskConfig &config, const std::vector<Process> &processes,
                  const std::vector<Task> &tasks)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackSimulation: task " + config.name + " " + what); };

    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a task needs a name");
    }
    if (find_named(tasks, config.name))
    {
        fail("is there twice");
    }
    const bool periodic = to_time(config.period) > 0;
    if (periodic == !config.triggers.empty())
    {
        fail("needs either a positive period or triggers");
    }
    if (to_time(config.period) < 0)
    {
        fail("has a negative period");
    }
    for (const auto &trigger : config.triggers)
    {
        if (trigger.empty())
        {
            fail("has a trigger with no name");
        }
    }
    if (to_time(config.offset) < 0 || to_time(config.deadline) < 0)
    {
        fail("has a negative offset or deadline");
    }
    if (!config.execution)
    {
        fail("has no execution time model");
    }
    const auto process = find_named(processes, config.process);
    if (!process)
    {
        fail("is in process " + config.process + ", which the simulation does not have");
    }
    if (config.priority != 0)
    {
        const auto &process_config = processes.at(*process).config;
        if (process_config.executor != Executor::THREAD_PER_TASK ||
            !is_real_time(process_config.policy))
        {
            fail("has a priority of its own, which only a THREAD_PER_TASK process of a real-time "
                 "policy gives");
        }
        if (config.priority < MIN_PRIORITY || config.priority > MAX_PRIORITY)
        {
            fail("has a priority that is not from 1 to 99");
        }
    }
    return *process;
}

void check_topic(const TopicConfig &config)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackSimulation: topic " + config.name + " " + what); };

    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a topic needs a name");
    }
    if (config.depth == 0)
    {
        fail("needs a depth of at least 1");
    }
    if (!(config.same_process_latency >= 0.0) || !(config.same_core_latency >= 0.0) ||
        !(config.other_core_latency >= 0.0))
    {
        fail("has a negative latency");
    }
    if (!(config.loss >= 0.0) || !(config.loss < 1.0))
    {
        fail("has a loss outside [0, 1)");
    }
}

void check_chain(const ChainConfig &config, const std::vector<Chain> &chains)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackSimulation: chain " + config.name + " " + what); };

    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a chain needs a name");
    }
    if (find_named(chains, config.name))
    {
        fail("is there twice");
    }
    if (config.topics.size() < 2)
    {
        fail("needs at least two topics");
    }
    const std::set<std::string> distinct(config.topics.begin(), config.topics.end());
    if (distinct.size() != config.topics.size())
    {
        fail("has a topic twice");
    }
    if (distinct.count(""))
    {
        fail("has a topic with no name");
    }
}

void check_plant(const std::shared_ptr<PlantBase> &plant, real_t step)
{
    if (!plant)
    {
        throw std::invalid_argument("StackSimulation: set_plant() needs a plant");
    }
    if (to_time(step) <= 0)
    {
        throw std::invalid_argument("StackSimulation: the plant needs a positive step");
    }
}

void check_no_plant(bool has_plant)
{
    if (has_plant)
    {
        throw std::invalid_argument("StackSimulation: the simulation has a plant already");
    }
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
