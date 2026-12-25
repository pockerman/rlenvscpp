#ifndef BITSIM_RUNTIME_TASK_REGISTRY_H
#define BITSIM_RUNTIME_TASK_REGISTRY_H

#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/task_base.h"

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{

// The rows of the table must stay one line each
// clang-format off
///
/// @ingroup bitsim_runtime
/// @brief The task types a stack file can name, by their "type", and how each is built
///
/// @details A task of a stack file with a "type" gets its code from the type's builder, which is
/// given the task's JSON object and the StackContext; a task without one only takes time. A
/// type lists the keys of its own that a task may have, next to those of every task, so that a
/// key misspelt in a file is an error rather than ignored.
///
/// The library's types:
///
/// | "type" | Its keys | The task |
/// | ------ | -------- | -------- |
/// | "sensor" | "sensor", the name of one of the robot's sensors; "publishes", a topic | SensorTask |
/// | "diff_drive_odometry" | "publishes", a topic | DiffDriveOdometryTask |
/// | "diff_drive_command" | "subscribes", a topic | DiffDriveCommandTask |
/// | "clock_sync_request" | "request", a topic; "client", the name of the client the answers go to | ClockSyncRequestTask |
/// | "clock_sync_client" | "response", a topic; "client", its name; "correct_rate", true or false, false if left out | ClockSyncClientTask |
/// | "clock_sync_server" | "request" and "response", topics | ClockSyncServerTask |
/// | "diff_drive_app_sensors" | "app", the name of an application of the context, StackContext::apps; "subscribes", the topics of SensorTask readings, each naming its sensor | DiffDriveAppTasks::sensor_task() |
/// | "diff_drive_app_step" | "app", as above; "odometry" and "command", topics; the task's "period" must be the application's control period | DiffDriveAppTasks::step_task() |
///
/// The differential drive types need the context's robot to be a DiffDriveInterfaceBase, and the
/// application types an application in the context; the clock synchronisation types need no
/// robot.
/// register_type() adds an application's own types, or replaces one.
///
// clang-format on
class TaskRegistry
{
  public:
    using json = nlohmann::json;

    /// @brief Builds a task's code from its JSON object
    using Builder =
        std::function<std::shared_ptr<TaskBase>(const json &task, const StackContext &context)>;

    /// @brief A task type: its builder, and the keys of its own a task of it may have
    struct TaskType
    {
        Builder build;
        std::vector<std::string> keys;
    };

    ///
    /// @brief The code of a task of the given type
    /// @throws std::invalid_argument for a type not registered, or from the builder, for a task it
    /// cannot build; a missing key or a value of the wrong kind is an std::invalid_argument too
    ///
    static std::shared_ptr<TaskBase> create(const std::string &type, const json &task,
                                            const StackContext &context);

    ///
    /// @brief Add a type, or replace the one of that name
    /// @throws std::invalid_argument for an empty name or no builder
    ///
    static void register_type(const std::string &type, TaskType task_type);

    ///
    /// @brief Whether a type of that name is registered: the library's, or one register_type()
    /// added
    ///
    static bool is_registered(const std::string &type);

    ///
    /// @brief The keys of its own a task of the type may have, from what register_type() was given
    /// for it, or the library's table. A copy: register_type() can replace the type later
    /// @throws std::invalid_argument for a type not registered
    ///
    static std::vector<std::string> keys(const std::string &type);
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_TASK_REGISTRY_H
