#include "bitsim/runtime/task_registry.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/diff_drive_tasks.h"
#include "bitsim/runtime/sensor_task.h"

#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace bitsim
{
namespace runtime
{

namespace
{

using json = TaskRegistry::json;

void check_robot(const StackFileContext &context, const std::string &type)
{
    if (!context.robot)
    {
        throw std::invalid_argument("TaskRegistry: a task of type " + type + " needs a robot");
    }
}

std::shared_ptr<DiffDriveInterfaceBase> diff_drive_robot(const StackFileContext &context,
                                                         const std::string &type)
{
    check_robot(context, type);
    auto robot = std::dynamic_pointer_cast<DiffDriveInterfaceBase>(context.robot);
    if (!robot)
    {
        throw std::invalid_argument("TaskRegistry: a task of type " + type +
                                    " needs a differential drive robot");
    }
    return robot;
}

void check_sensor(const std::shared_ptr<sensors::SensorBase> &sensor, const std::string &name)
{
    if (!sensor)
    {
        throw std::invalid_argument("TaskRegistry: the robot has no sensor " + name);
    }
}

std::shared_ptr<TaskBase> build_sensor(const json &task, const StackFileContext &context)
{
    check_robot(context, "sensor");
    const auto name = task.at("sensor").get<std::string>();
    const auto sensor = context.robot->sensors().get(name);
    check_sensor(sensor, name);
    return std::make_shared<SensorTask>(sensor, task.at("publishes").get<std::string>());
}

std::shared_ptr<TaskBase> build_odometry(const json &task, const StackFileContext &context)
{
    return std::make_shared<DiffDriveOdometryTask>(diff_drive_robot(context, "diff_drive_odometry"),
                                                   task.at("publishes").get<std::string>());
}

std::shared_ptr<TaskBase> build_command(const json &task, const StackFileContext &context)
{
    return std::make_shared<DiffDriveCommandTask>(diff_drive_robot(context, "diff_drive_command"),
                                                  task.at("subscribes").get<std::string>());
}

// The types by name, the library's first
std::unordered_map<std::string, TaskRegistry::TaskType> &types()
{
    static std::unordered_map<std::string, TaskRegistry::TaskType> registered{
        {"sensor", {build_sensor, {"sensor", "publishes"}}},
        {"diff_drive_odometry", {build_odometry, {"publishes"}}},
        {"diff_drive_command", {build_command, {"subscribes"}}}};
    return registered;
}

const TaskRegistry::TaskType &find_type(const std::string &type)
{
    const auto entry = types().find(type);
    if (entry == types().end())
    {
        throw std::invalid_argument("TaskRegistry: no task type " + type);
    }
    return entry->second;
}

} // namespace

std::shared_ptr<TaskBase> TaskRegistry::create(const std::string &type, const json &task,
                                               const StackFileContext &context)
{
    const auto &task_type = find_type(type);
    try
    {
        return task_type.build(task, context);
    }
    catch (const json::exception &error)
    {
        throw std::invalid_argument("TaskRegistry: a task of type " + type + ", " + task.dump() +
                                    ", is not what the type takes: " + error.what());
    }
}

void TaskRegistry::register_type(const std::string &type, TaskType task_type)
{
    if (type.empty() || !task_type.build)
    {
        throw std::invalid_argument("TaskRegistry: a task type needs a name and a builder");
    }
    types()[type] = std::move(task_type);
}

bool TaskRegistry::is_registered(const std::string &type) { return types().count(type) > 0; }

const std::vector<std::string> &TaskRegistry::keys(const std::string &type)
{
    return find_type(type).keys;
}

} // namespace runtime
} // namespace bitsim
