#include "bitsim/runtime/diff_drive_app_tasks.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/sensors/messages/sensor_reading.h"

#include <algorithm>
#include <set>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace runtime
{

namespace
{

using control::cmds::DiffDriveVelocityCmd;
using Pose = DiffDriveInterfaceBase::Pose;

// The robot as the application's step() sees it: the newest odometry that arrived, and commands
// published on a topic, in the job that is running
class TopicDiffDriveInterface final : public DiffDriveInterfaceBase
{
  public:
    explicit TopicDiffDriveInterface(std::shared_ptr<DiffDriveInterfaceBase> robot)
        : robot_(std::move(robot))
    {
    }

    sensors::SensorManager &sensors() override { return robot_->sensors(); }
    Pose odometry() const override { return pose_; }
    void set_velocity(real_t v, real_t omega) override;

    void set_endpoints(Subscription<Pose> odometry, Publisher<DiffDriveVelocityCmd> command);

    // Take the newest odometry that arrived, if any did
    void take_odometry(TaskContextBase &context);

    // The job that runs now, or null between jobs; the newest odometry is taken at its start
    void enter(TaskContextBase *context);

  private:
    std::shared_ptr<DiffDriveInterfaceBase> robot_;
    Subscription<Pose> odometry_;
    Publisher<DiffDriveVelocityCmd> command_;
    bool has_endpoints_{false};
    TaskContextBase *context_{nullptr};
    Pose pose_;
};

void TopicDiffDriveInterface::set_velocity(real_t v, real_t omega)
{
    if (!context_ || !has_endpoints_)
    {
        throw std::logic_error("DiffDriveAppTasks: the application commands the robot only in a "
                               "job of its step task or its sensor task");
    }
    context_->publish(command_, DiffDriveVelocityCmd{v, omega});
}

void TopicDiffDriveInterface::set_endpoints(Subscription<Pose> odometry,
                                            Publisher<DiffDriveVelocityCmd> command)
{
    odometry_ = odometry;
    command_ = command;
    has_endpoints_ = true;
}

void TopicDiffDriveInterface::take_odometry(TaskContextBase &context)
{
    if (const auto message = context.latest(odometry_))
    {
        pose_ = message->value();
    }
}

void TopicDiffDriveInterface::enter(TaskContextBase *context) { context_ = context; }

// Leaves the job when it goes out of scope, also if the application throws
class InJob
{
  public:
    InJob(TopicDiffDriveInterface &robot, TaskContextBase &context) : robot_(robot)
    {
        robot_.enter(&context);
    }
    ~InJob() { robot_.enter(nullptr); }
    InJob(const InJob &) = delete;
    InJob &operator=(const InJob &) = delete;

  private:
    TopicDiffDriveInterface &robot_;
};

// taken: the topics of the sensor tasks made already
void check_topics(const std::vector<std::string> &topics, const std::set<std::string> &taken)
{
    if (topics.empty())
    {
        throw std::invalid_argument("DiffDriveAppTasks: a sensor task needs topics");
    }
    auto seen = taken;
    for (const auto &topic : topics)
    {
        if (topic.empty() || !seen.insert(topic).second)
        {
            throw std::invalid_argument("DiffDriveAppTasks: a sensor topic is empty, or given "
                                        "twice: '" +
                                        topic + "'");
        }
    }
}

void check_topics(const AppStepTopics &topics)
{
    if (topics.odometry.empty() || topics.command.empty())
    {
        throw std::invalid_argument("DiffDriveAppTasks: the step task needs its odometry and "
                                    "command topics");
    }
}

} // namespace

namespace impl
{

// What the two tasks share: the application, and the robot it sees
struct DiffDriveAppState
{
    DiffDriveAppState(std::shared_ptr<DiffDriveApp> app,
                      std::shared_ptr<DiffDriveInterfaceBase> robot);

    std::shared_ptr<DiffDriveApp> app;
    TopicDiffDriveInterface robot;
    // The topics of its sensor tasks
    std::set<std::string> sensor_topics;
    bool has_step_task{false};
};

DiffDriveAppState::DiffDriveAppState(std::shared_ptr<DiffDriveApp> app_,
                                     std::shared_ptr<DiffDriveInterfaceBase> robot_)
    : app(std::move(app_)), robot(std::move(robot_))
{
}

} // namespace impl

namespace
{

using impl::DiffDriveAppState;

// A reading, with the sensor it is of
struct Arrival
{
    Message<sensors::SensorReading> message;
    std::shared_ptr<sensors::SensorBase> sensor;
};

class AppSensorTask final : public TaskBase
{
  public:
    AppSensorTask(std::shared_ptr<DiffDriveAppState> state, std::vector<std::string> topics);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    // The robot's sensor that a reading on a topic names
    std::shared_ptr<sensors::SensorBase> sensor_of(const sensors::SensorReading &reading,
                                                   const std::string &topic) const;

    std::shared_ptr<DiffDriveAppState> state_;
    std::vector<std::string> topics_;
    std::vector<Subscription<sensors::SensorReading>> readings_;
};

AppSensorTask::AppSensorTask(std::shared_ptr<DiffDriveAppState> state,
                             std::vector<std::string> topics)
    : state_(std::move(state)), topics_(std::move(topics))
{
}

std::shared_ptr<sensors::SensorBase> AppSensorTask::sensor_of(const sensors::SensorReading &reading,
                                                              const std::string &topic) const
{
    auto sensor = state_->robot.sensors().get(reading.sensor);
    if (!sensor)
    {
        throw std::logic_error("DiffDriveAppTasks: a reading on " + topic + " is of the sensor '" +
                               reading.sensor + "', which the robot does not have");
    }
    return sensor;
}

void AppSensorTask::setup(TaskContextBase &context)
{
    for (const auto &topic : topics_)
    {
        readings_.push_back(context.subscribe<sensors::SensorReading>(topic));
    }
}

void AppSensorTask::run(TaskContextBase &context)
{
    std::vector<Arrival> arrivals;
    for (uint_t i = 0; i < readings_.size(); ++i)
    {
        for (auto &message : context.take(readings_[i]))
        {
            auto sensor = sensor_of(message.value(), topics_[i]);
            arrivals.push_back({std::move(message), std::move(sensor)});
        }
    }
    std::stable_sort(arrivals.begin(), arrivals.end(),
                     [](const Arrival &a, const Arrival &b)
                     { return a.message.received < b.message.received; });

    InJob job(state_->robot, context);
    for (const auto &arrival : arrivals)
    {
        if (state_->app->done())
        {
            return;
        }
        arrival.sensor->set_values(arrival.message.value().values);
        state_->app->on_sensors({arrival.sensor}, arrival.message.stamp);
    }
}

class AppStepTask final : public TaskBase
{
  public:
    AppStepTask(std::shared_ptr<DiffDriveAppState> state, AppStepTopics topics);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    std::shared_ptr<DiffDriveAppState> state_;
    AppStepTopics topics_;
};

AppStepTask::AppStepTask(std::shared_ptr<DiffDriveAppState> state, AppStepTopics topics)
    : state_(std::move(state)), topics_(std::move(topics))
{
}

void AppStepTask::setup(TaskContextBase &context)
{
    state_->robot.set_endpoints(context.subscribe<Pose>(topics_.odometry),
                                context.advertise<DiffDriveVelocityCmd>(topics_.command));
    state_->app->setup(state_->robot);
}

void AppStepTask::run(TaskContextBase &context)
{
    if (state_->app->done())
    {
        return;
    }
    InJob job(state_->robot, context);
    state_->robot.take_odometry(context);
    state_->app->step(context.now(), state_->robot);
}

} // namespace

DiffDriveAppTasks::DiffDriveAppTasks(std::shared_ptr<DiffDriveApp> app,
                                     std::shared_ptr<DiffDriveInterfaceBase> robot)
{
    if (!app || !robot)
    {
        throw std::invalid_argument("DiffDriveAppTasks: needs an application and a robot");
    }
    state_ = std::make_shared<DiffDriveAppState>(std::move(app), std::move(robot));
}

std::shared_ptr<TaskBase> DiffDriveAppTasks::sensor_task(const std::vector<std::string> &topics)
{
    check_topics(topics, state_->sensor_topics);
    state_->sensor_topics.insert(topics.begin(), topics.end());
    return std::make_shared<AppSensorTask>(state_, topics);
}

std::shared_ptr<TaskBase> DiffDriveAppTasks::step_task(const AppStepTopics &topics)
{
    if (state_->has_step_task)
    {
        throw std::logic_error("DiffDriveAppTasks: the step task was made already");
    }
    check_topics(topics);
    state_->has_step_task = true;
    return std::make_shared<AppStepTask>(state_, topics);
}

const DiffDriveApp &DiffDriveAppTasks::app() const noexcept { return *state_->app; }

bool DiffDriveAppTasks::done() const { return state_->app->done(); }

} // namespace runtime
} // namespace bitsim
