#ifndef BITSIM_RUNTIME_STACK_FILE_H
#define BITSIM_RUNTIME_STACK_FILE_H

// The rows of the table must stay one line each
// clang-format off
/// @file
/// @brief Reading a stack file: the configurations of StackSimulation from JSON
///
/// @details A stack file is a JSON object; StackSimulation::from_file() reads it. Its keys:
///
/// | Key | Holds | Read by |
/// | --- | ----- | ------- |
/// | "cores" | a list of cores: a name, or an object | read_core_config() |
/// | "processes" | a list of processes | read_process_config() |
/// | "topics" | a list of topics, optional: a topic not listed has the defaults of TopicConfig | read_topic_config() |
/// | "tasks" | a list of tasks | read_task_config(), and the TaskRegistry for one with a "type" |
/// | "chains" | a list of chains, optional | read_chain_config() |
/// | "plant_step" | the plant's step [s], when the StackContext has a plant | |
/// | "ideal" | true for no execution times, latencies, losses or clock errors; false by default | |
///
/// For example:
///
/// ```json
/// {
///   "cores": ["core0", "core1"],
///   "plant_step": 0.005,
///   "processes": [
///     {"name": "drivers", "core": "core0", "executor": "THREAD_PER_TASK", "policy": "FIFO",
///      "priority": 90},
///     {"name": "control", "core": "core1", "executor": "SINGLE_THREADED", "policy": "NORMAL",
///      "nice": -5, "clock": {"offset": 0.002, "drift_ppm": 40.0}}
///   ],
///   "topics": [
///     {"name": "/imu", "depth": 20,
///      "latency": {"same_process": 0.00002, "same_core": 0.0001, "other_core": 0.0005}}
///   ],
///   "tasks": [
///     {"name": "imu_driver", "process": "drivers", "type": "sensor", "sensor": "IMU",
///      "publishes": "/imu", "period": 0.005, "priority": 90,
///      "execution": {"constant": 0.0002}},
///     {"name": "estimator", "process": "control", "type": "estimator", "triggers": ["/imu"],
///      "execution": {"uniform": [0.0005, 0.0015]}}
///   ],
///   "chains": [
///     {"name": "imu_to_pose", "topics": ["/imu", "/pose"]}
///   ]
/// }
/// ```
///
/// Every key of an entry is optional unless it says otherwise, with the default of its
/// configuration's field. A key an entry does not take is an error.
// clang-format on

#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/chain_config.h"
#include "bitsim/runtime/clock/process_clock.h"
#include "bitsim/runtime/core_config.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/runtime/task_config.h"
#include "bitsim/runtime/topic_config.h"

#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A policy by its name: "FIFO", "ROUND_ROBIN" or "NORMAL"
/// @throws std::invalid_argument for another name
///
SchedulingPolicy read_scheduling_policy(const std::string &name);

///
/// @ingroup bitsim_runtime
/// @brief An executor by its name: "SINGLE_THREADED" or "THREAD_PER_TASK"
/// @throws std::invalid_argument for another name
///
Executor read_executor(const std::string &name);

///
/// @ingroup bitsim_runtime
/// @brief A core: its name alone, "core0", or an object with the "name", required, and any of
/// "round_robin_slice", "normal_latency", "normal_min_granularity" and
/// "normal_wakeup_granularity" [s]
/// @throws std::invalid_argument for a key it does not take, or one missing or of the wrong kind
///
CoreConfig read_core_config(const nlohmann::json &core);

///
/// @ingroup bitsim_runtime
/// @brief A clock: "offset" [s], "drift_ppm" and "jitter" [s]
/// @throws as read_core_config()
///
ClockConfig read_clock_config(const nlohmann::json &clock);

///
/// @ingroup bitsim_runtime
/// @brief A process: "name" and "core", required; "executor" and "policy", by name; "priority",
/// "nice", and a "clock", as read_clock_config() reads it
/// @throws as read_core_config(), and for an executor or policy of an unknown name
///
ProcessConfig read_process_config(const nlohmann::json &process);

///
/// @ingroup bitsim_runtime
/// @brief A topic: "name", required; "depth"; "latency", an object of "same_process",
/// "same_core" and "other_core" [s]; "loss"
/// @throws as read_core_config()
///
TopicConfig read_topic_config(const nlohmann::json &topic);

///
/// @ingroup bitsim_runtime
/// @brief A task's configuration: "name" and "process", required; "period", "offset" and
/// "deadline" [s]; "triggers", a list of topics; "priority"; and "execution", a model that
/// ExecutionTimeBase::create() builds
///
/// @details The keys of the task's code, its "type" and the keys of its type, are read by
/// StackSimulation::from_json() and the TaskRegistry, not here; this checks no keys.
/// @throws std::invalid_argument for a key missing or of the wrong kind, or as
/// ExecutionTimeBase::create()
///
TaskConfig read_task_config(const nlohmann::json &task);

///
/// @ingroup bitsim_runtime
/// @brief A chain: "name" and "topics", a list of topics, both required
/// @throws as read_core_config()
///
ChainConfig read_chain_config(const nlohmann::json &chain);

///
/// @ingroup bitsim_runtime
/// @brief The keys every task of a stack file may have, whatever its type
///
const std::vector<std::string> &task_keys();

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_STACK_FILE_H
