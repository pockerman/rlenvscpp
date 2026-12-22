#include "bitsim/runtime/diff_drive_tasks.h"

#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace runtime
{

namespace
{
// The robot, once checked with the topic
std::shared_ptr<DiffDriveInterfaceBase> checked(const std::string &what,
                                                std::shared_ptr<DiffDriveInterfaceBase> robot,
                                                const std::string &topic)
{
    if (!robot)
    {
        throw std::invalid_argument(what + ": the task needs a robot");
    }
    if (topic.empty())
    {
        throw std::invalid_argument(what + ": the task needs a topic");
    }
    return robot;
}
} // namespace

DiffDriveCommandTask::DiffDriveCommandTask(std::shared_ptr<DiffDriveInterfaceBase> robot,
                                           std::string topic)
    : robot_(checked("DiffDriveCommandTask", std::move(robot), topic)), topic_(std::move(topic))
{
}

void DiffDriveCommandTask::setup(TaskContextBase &context)
{
    command_ = context.subscribe<control::cmds::DiffDriveVelocityCmd>(topic_);
}

void DiffDriveCommandTask::run(TaskContextBase &context)
{
    // Every command since the last job: the newest is the one that counts
    const auto commands = context.take(command_);
    if (commands.empty())
    {
        return;
    }
    robot_->set_velocity(commands.back().value().v, commands.back().value().omega);
    ++n_applied_;
}

DiffDriveOdometryTask::DiffDriveOdometryTask(std::shared_ptr<DiffDriveInterfaceBase> robot,
                                             std::string topic)
    : robot_(checked("DiffDriveOdometryTask", std::move(robot), topic)), topic_(std::move(topic))
{
}

void DiffDriveOdometryTask::setup(TaskContextBase &context)
{
    pose_ = context.advertise<DiffDriveInterfaceBase::Pose>(topic_);
}

void DiffDriveOdometryTask::run(TaskContextBase &context)
{
    robot_->sync(context.now());
    context.publish(pose_, robot_->odometry());
}

} // namespace runtime
} // namespace bitsim
