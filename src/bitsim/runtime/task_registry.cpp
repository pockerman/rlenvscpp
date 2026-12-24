#include "bitsim/runtime/task_registry.h"
#include "bitsim/runtime/clock/tasks/clock_sync_client_task.h"
#include "bitsim/runtime/clock/tasks/clock_sync_request_task.h"
#include "bitsim/runtime/clock/tasks/clock_sync_server_task.h"
#include "bitsim/runtime/diff_drive_app_tasks.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/diff_drive_tasks.h"
#include "bitsim/runtime/sensor_task.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <cmath>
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

void check_robot(const StackContext &context, const std::string &type)
{
    if (!context.robot)
    {
        throw std::invalid_argument("TaskRegistry: a task of type " + type + " needs a robot");
    }
}

std::shared_ptr<DiffDriveInterfaceBase> diff_drive_robot(const StackContext &context,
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

std::shared_ptr<TaskBase> build_sensor(const json &task, const StackContext &context)
{
    check_robot(context, "sensor");
    const auto name = task.at("sensor").get<std::string>();
    const auto sensor = context.robot->sensors().get(name);
    check_sensor(sensor, name);
    return std::make_shared<SensorTask>(sensor, task.at("publishes").get<std::string>());
}

std::shared_ptr<TaskBase> build_odometry(const json &task, const StackContext &context)
{
    return std::make_shared<DiffDriveOdometryTask>(diff_drive_robot(context, "diff_drive_odometry"),
                                                   task.at("publishes").get<std::string>());
}

std::shared_ptr<TaskBase> build_command(const json &task, const StackContext &context)
{
    return std::make_shared<DiffDriveCommandTask>(diff_drive_robot(context, "diff_drive_command"),
                                                  task.at("subscribes").get<std::string>());
}

std::shared_ptr<TaskBase> build_clock_sync_request(const json &task, const StackContext &)
{
    ClockSyncRequestConfig config;
    config.request = task.at("request").get<std::string>();
    config.client = task.at("client").get<std::string>();
    return std::make_shared<ClockSyncRequestTask>(config);
}

std::shared_ptr<TaskBase> build_clock_sync_client(const json &task, const StackContext &)
{
    ClockSyncClientConfig config;
    config.response = task.at("response").get<std::string>();
    config.client = task.at("client").get<std::string>();
    config.correct_rate = utils::io::get_optional<bool>(task, "correct_rate").value_or(false);
    return std::make_shared<ClockSyncClientTask>(config);
}

std::shared_ptr<TaskBase> build_clock_sync_server(const json &task, const StackContext &)
{
    return std::make_shared<ClockSyncServerTask>(task.at("request").get<std::string>(),
                                                 task.at("response").get<std::string>());
}

// The tolerance on a step task's period, against the application's control period [s]
const auto PERIOD_TOLERANCE = 1.0e-9;

DiffDriveAppTasks &app_of(const json &task, const StackContext &context)
{
    const auto name = task.at("app").get<std::string>();
    const auto app = context.apps.find(name);
    if (app == context.apps.end() || !app->second)
    {
        throw std::invalid_argument("TaskRegistry: the context has no application " + name);
    }
    return *app->second;
}

void check_step_period(const json &task, const DiffDriveAppTasks &app)
{
    const auto period = utils::io::get_optional<real_t>(task, "period").value_or(0.0);
    if (std::abs(period - app.app().control_period()) > PERIOD_TOLERANCE)
    {
        throw std::invalid_argument("TaskRegistry: the step task of " + task.at("app").dump() +
                                    " needs the application's control period, " +
                                    std::to_string(app.app().control_period()) + " s");
    }
}

std::shared_ptr<TaskBase> build_app_sensors(const json &task, const StackContext &context)
{
    std::vector<AppSensorTopic> topics;
    for (const auto &[topic, sensor] : task.at("sensors").items())
    {
        topics.push_back({topic, sensor.get<std::string>()});
    }
    return app_of(task, context).sensor_task(topics);
}

std::shared_ptr<TaskBase> build_app_step(const json &task, const StackContext &context)
{
    auto &app = app_of(task, context);
    check_step_period(task, app);
    return app.step_task(
        {task.at("odometry").get<std::string>(), task.at("command").get<std::string>()});
}

// The types by name, the library's first
std::unordered_map<std::string, TaskRegistry::TaskType> &types()
{
    static std::unordered_map<std::string, TaskRegistry::TaskType> registered{
        {"sensor", {build_sensor, {"sensor", "publishes"}}},
        {"diff_drive_odometry", {build_odometry, {"publishes"}}},
        {"diff_drive_command", {build_command, {"subscribes"}}},
        {"clock_sync_request", {build_clock_sync_request, {"request", "client"}}},
        {"clock_sync_client", {build_clock_sync_client, {"response", "client", "correct_rate"}}},
        {"clock_sync_server", {build_clock_sync_server, {"request", "response"}}},
        {"diff_drive_app_sensors", {build_app_sensors, {"app", "sensors"}}},
        {"diff_drive_app_step", {build_app_step, {"app", "odometry", "command"}}}};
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
                                               const StackContext &context)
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

std::vector<std::string> TaskRegistry::keys(const std::string &type)
{
    return find_type(type).keys;
}

} // namespace runtime
} // namespace bitsim
