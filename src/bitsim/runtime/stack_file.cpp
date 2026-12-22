#include "bitsim/runtime/stack_file.h"
#include "bitsim/runtime/execution_time_base.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_registry.h"

#include <algorithm>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <stdexcept>

namespace bitsim
{
namespace runtime
{

namespace
{

using json = nlohmann::json;

// The keys of the stack, of each kind of entry, and of their objects
const auto STACK_KEYS =
    std::vector<std::string>{"cores", "processes", "topics", "tasks", "plant_step", "ideal"};
const auto CORE_KEYS =
    std::vector<std::string>{"name", "round_robin_slice", "normal_latency",
                             "normal_min_granularity", "normal_wakeup_granularity"};
const auto CLOCK_KEYS = std::vector<std::string>{"offset", "drift_ppm", "jitter"};
const auto PROCESS_KEYS =
    std::vector<std::string>{"name", "core", "executor", "policy", "priority", "nice", "clock"};
const auto TOPIC_KEYS = std::vector<std::string>{"name", "depth", "latency", "loss"};
const auto LATENCY_KEYS = std::vector<std::string>{"same_process", "same_core", "other_core"};
const auto TASK_KEYS = std::vector<std::string>{
    "name", "process", "type", "period", "offset", "triggers", "deadline", "priority", "execution"};

// The policies and executors by the names a stack file gives them
const auto POLICIES =
    std::map<std::string, SchedulingPolicy>{{"FIFO", SchedulingPolicy::FIFO},
                                            {"ROUND_ROBIN", SchedulingPolicy::ROUND_ROBIN},
                                            {"NORMAL", SchedulingPolicy::NORMAL}};
const auto EXECUTORS = std::map<std::string, Executor>{
    {"SINGLE_THREADED", Executor::SINGLE_THREADED}, {"THREAD_PER_TASK", Executor::THREAD_PER_TASK}};

// The name of an entry, for its errors: "process control"
std::string entry_name(const std::string &kind, const json &entry)
{
    if (entry.is_object() && entry.contains("name") && entry.at("name").is_string())
    {
        return kind + " " + entry.at("name").get<std::string>();
    }
    return kind + " " + entry.dump();
}

void check_object(const json &entry, const std::string &what)
{
    if (!entry.is_object())
    {
        throw std::invalid_argument("stack file: " + what + " is not an object: " + entry.dump());
    }
}

std::string joined(const std::vector<std::string> &keys)
{
    std::string text;
    for (const auto &key : keys)
    {
        text += (text.empty() ? "" : ", ") + key;
    }
    return text;
}

void check_keys(const json &entry, const std::vector<std::string> &keys, const std::string &what)
{
    for (const auto &item : entry.items())
    {
        if (std::find(keys.begin(), keys.end(), item.key()) == keys.end())
        {
            throw std::invalid_argument("stack file: " + what + " takes no key \"" + item.key() +
                                        "\"; it takes " + joined(keys));
        }
    }
}

// Read an entry, with what went wrong in JSON said in terms of the entry
template <typename T> T read_entry(const std::string &what, const std::function<T()> &read)
{
    try
    {
        return read();
    }
    catch (const json::exception &error)
    {
        throw std::invalid_argument("stack file: " + what + ": " + error.what());
    }
}

// The value of key in an object, or otherwise if it has none
template <typename T> T value_or(const json &entry, const std::string &key, const T &otherwise)
{
    return entry.contains(key) ? entry.at(key).get<T>() : otherwise;
}

template <typename T>
T find_name(const std::map<std::string, T> &names, const std::string &name, const std::string &kind)
{
    const auto found = names.find(name);
    if (found == names.end())
    {
        std::vector<std::string> known;
        for (const auto &[known_name, value] : names)
        {
            known.push_back(known_name);
        }
        throw std::invalid_argument("stack file: no " + kind + " " + name + "; " + joined(known));
    }
    return found->second;
}

// A list of the stack, required, or optional
const json &list(const json &stack, const std::string &key)
{
    if (!stack.contains(key) || !stack.at(key).is_array())
    {
        throw std::invalid_argument("stack file: the stack needs \"" + key + "\", a list");
    }
    return stack.at(key);
}

const json &optional_list(const json &stack, const std::string &key)
{
    static const auto none = json::array();
    return stack.contains(key) ? list(stack, key) : none;
}

// The plant and its step: both or neither
void check_plant_step(const json &stack, const StackFileContext &context)
{
    if (context.plant && !stack.contains("plant_step"))
    {
        throw std::invalid_argument("stack file: a stack with a plant needs a \"plant_step\"");
    }
    if (!context.plant && stack.contains("plant_step"))
    {
        throw std::invalid_argument("stack file: a \"plant_step\" needs a plant in the context");
    }
}

void set_plant_from_json(StackSimulation &sim, const json &stack, const StackFileContext &context)
{
    check_plant_step(stack, context);
    if (context.plant)
    {
        const auto step =
            read_entry<real_t>("plant_step", [&] { return stack.at("plant_step").get<real_t>(); });
        sim.set_plant(context.plant, step);
    }
}

// The configurations of the ideal computer: no time to compute, to deliver or to lose
TopicConfig ideal_topic(TopicConfig config)
{
    config.same_process_latency = 0.0;
    config.same_core_latency = 0.0;
    config.other_core_latency = 0.0;
    config.loss = 0.0;
    return config;
}

ProcessConfig ideal_process(ProcessConfig config)
{
    config.clock = ClockConfig{};
    return config;
}

TaskConfig ideal_task(TaskConfig config)
{
    config.execution = std::make_shared<ConstantExecutionTime>(0.0);
    return config;
}

// A task's execution time model, with what was wrong with it said of the task
std::shared_ptr<ExecutionTimeBase> execution_model(const json &model, const std::string &what)
{
    try
    {
        return ExecutionTimeBase::create(model);
    }
    catch (const std::invalid_argument &error)
    {
        throw std::invalid_argument("stack file: " + what + ": " + error.what());
    }
}

std::optional<std::string> task_type(const json &task, const std::string &what)
{
    if (!task.contains("type"))
    {
        return std::nullopt;
    }
    return read_entry<std::string>(what, [&] { return task.at("type").get<std::string>(); });
}

// The keys a task may have: every task's, and its type's
std::vector<std::string> keys_of(const std::optional<std::string> &type)
{
    auto keys = task_keys();
    if (type)
    {
        const auto &own = TaskRegistry::keys(*type);
        keys.insert(keys.end(), own.begin(), own.end());
    }
    return keys;
}

void add_task_from_json(StackSimulation &sim, const json &task, const StackFileContext &context,
                        bool ideal)
{
    const auto what = entry_name("task", task);
    check_object(task, what);
    const auto type = task_type(task, what);
    check_keys(task, keys_of(type), what);
    const auto config = read_task_config(task);
    auto code = type ? TaskRegistry::create(*type, task, context) : nullptr;
    sim.add_task(ideal ? ideal_task(config) : config, std::move(code));
}

} // namespace

SchedulingPolicy read_scheduling_policy(const std::string &name)
{
    return find_name(POLICIES, name, "scheduling policy");
}

Executor read_executor(const std::string &name) { return find_name(EXECUTORS, name, "executor"); }

CoreConfig read_core_config(const json &core)
{
    if (core.is_string())
    {
        return CoreConfig{core.get<std::string>()};
    }
    const auto what = entry_name("core", core);
    check_object(core, what);
    check_keys(core, CORE_KEYS, what);
    return read_entry<CoreConfig>(
        what,
        [&]
        {
            CoreConfig config;
            config.name = core.at("name").get<std::string>();
            config.round_robin_slice =
                value_or(core, "round_robin_slice", config.round_robin_slice);
            config.normal_latency = value_or(core, "normal_latency", config.normal_latency);
            config.normal_min_granularity =
                value_or(core, "normal_min_granularity", config.normal_min_granularity);
            config.normal_wakeup_granularity =
                value_or(core, "normal_wakeup_granularity", config.normal_wakeup_granularity);
            return config;
        });
}

ClockConfig read_clock_config(const json &clock)
{
    check_object(clock, "a clock");
    check_keys(clock, CLOCK_KEYS, "a clock");
    return read_entry<ClockConfig>("a clock",
                                   [&]
                                   {
                                       ClockConfig config;
                                       config.offset = value_or(clock, "offset", config.offset);
                                       config.drift_ppm =
                                           value_or(clock, "drift_ppm", config.drift_ppm);
                                       config.jitter = value_or(clock, "jitter", config.jitter);
                                       return config;
                                   });
}

ProcessConfig read_process_config(const json &process)
{
    const auto what = entry_name("process", process);
    check_object(process, what);
    check_keys(process, PROCESS_KEYS, what);
    auto config = read_entry<ProcessConfig>(what,
                                            [&]
                                            {
                                                ProcessConfig read;
                                                read.name = process.at("name").get<std::string>();
                                                read.core = process.at("core").get<std::string>();
                                                read.priority =
                                                    value_or(process, "priority", read.priority);
                                                read.nice = value_or(process, "nice", read.nice);
                                                return read;
                                            });
    if (process.contains("executor"))
    {
        config.executor = read_executor(read_entry<std::string>(
            what, [&] { return process.at("executor").get<std::string>(); }));
    }
    if (process.contains("policy"))
    {
        config.policy = read_scheduling_policy(
            read_entry<std::string>(what, [&] { return process.at("policy").get<std::string>(); }));
    }
    if (process.contains("clock"))
    {
        config.clock = read_clock_config(process.at("clock"));
    }
    return config;
}

TopicConfig read_topic_config(const json &topic)
{
    const auto what = entry_name("topic", topic);
    check_object(topic, what);
    check_keys(topic, TOPIC_KEYS, what);
    const auto latency = topic.contains("latency") ? topic.at("latency") : json::object();
    check_object(latency, "the latency of " + what);
    check_keys(latency, LATENCY_KEYS, "the latency of " + what);
    return read_entry<TopicConfig>(
        what,
        [&]
        {
            TopicConfig config;
            config.name = topic.at("name").get<std::string>();
            config.depth = value_or(topic, "depth", config.depth);
            config.same_process_latency =
                value_or(latency, "same_process", config.same_process_latency);
            config.same_core_latency = value_or(latency, "same_core", config.same_core_latency);
            config.other_core_latency = value_or(latency, "other_core", config.other_core_latency);
            config.loss = value_or(topic, "loss", config.loss);
            return config;
        });
}

TaskConfig read_task_config(const json &task)
{
    const auto what = entry_name("task", task);
    check_object(task, what);
    auto config =
        read_entry<TaskConfig>(what,
                               [&]
                               {
                                   TaskConfig read;
                                   read.name = task.at("name").get<std::string>();
                                   read.process = task.at("process").get<std::string>();
                                   read.period = value_or(task, "period", read.period);
                                   read.offset = value_or(task, "offset", read.offset);
                                   read.triggers = value_or(task, "triggers", read.triggers);
                                   read.deadline = value_or(task, "deadline", read.deadline);
                                   read.priority = value_or(task, "priority", read.priority);
                                   return read;
                               });
    if (task.contains("execution"))
    {
        config.execution = execution_model(task.at("execution"), what);
    }
    return config;
}

const std::vector<std::string> &task_keys() { return TASK_KEYS; }

StackSimulation StackSimulation::from_json(const json &stack, const StackFileContext &context,
                                           const StackSimulationOptions &options)
{
    check_object(stack, "the stack");
    check_keys(stack, STACK_KEYS, "the stack");
    const auto ideal = read_entry<bool>("ideal", [&] { return value_or(stack, "ideal", false); });

    StackSimulation sim(options);
    for (const auto &core : list(stack, "cores"))
    {
        sim.add_core(read_core_config(core));
    }
    set_plant_from_json(sim, stack, context);
    for (const auto &process : list(stack, "processes"))
    {
        const auto config = read_process_config(process);
        sim.add_process(ideal ? ideal_process(config) : config);
    }
    for (const auto &topic : optional_list(stack, "topics"))
    {
        const auto config = read_topic_config(topic);
        sim.add_topic(ideal ? ideal_topic(config) : config);
    }
    for (const auto &task : list(stack, "tasks"))
    {
        add_task_from_json(sim, task, context, ideal);
    }
    return sim;
}

StackSimulation StackSimulation::from_file(const std::filesystem::path &file,
                                           const StackFileContext &context,
                                           const StackSimulationOptions &options)
{
    std::ifstream stream(file);
    if (!stream)
    {
        throw std::runtime_error("stack file: cannot read " + file.string());
    }
    json stack;
    try
    {
        stack = json::parse(stream);
    }
    catch (const json::parse_error &error)
    {
        throw std::invalid_argument("stack file: " + file.string() +
                                    " is not JSON: " + error.what());
    }
    return from_json(stack, context, options);
}

} // namespace runtime
} // namespace bitsim
