#ifndef BITSIM_RUNTIME_DIFF_DRIVE_TASKS_H
#define BITSIM_RUNTIME_DIFF_DRIVE_TASKS_H

/**
 * \file
 * \brief The tasks through which a differential drive robot's software reaches its wheels: the
 * motor driver, which applies velocity commands, and the odometry, which reads the encoders.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/topic_endpoints.h"

#include <memory>
#include <string>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief The motor driver: each job applies to the robot the newest
/// control::cmds::DiffDriveVelocityCmd that arrived on its topic since the last job
///
/// @details Release it by its topic, TaskConfig::triggers, to apply each command as it arrives, or
/// give it a period to apply the newest one at a fixed rate. The command reaches the wheels when
/// the job starts, so the time it took to arrive and to be scheduled is part of the model. A job
/// with no new command leaves the robot as it is.
///
class DiffDriveCommandTask final : public TaskBase
{
  public:
    ///
    /// @throws std::invalid_argument for no robot or an empty topic
    ///
    DiffDriveCommandTask(std::shared_ptr<DiffDriveInterfaceBase> robot, std::string topic);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    ///
    /// @brief How many commands the task has applied
    ///
    uint_t n_applied() const noexcept { return n_applied_; }

  private:
    std::shared_ptr<DiffDriveInterfaceBase> robot_;
    std::string topic_;
    Subscription<control::cmds::DiffDriveVelocityCmd> command_;
    uint_t n_applied_{0};
};

///
/// @ingroup bitsim_runtime
/// @brief The odometry: each job reads the wheel encoders, DiffDriveInterfaceBase::sync(), and
/// publishes where they say the robot is, a DiffDriveInterfaceBase::Pose
///
class DiffDriveOdometryTask final : public TaskBase
{
  public:
    ///
    /// @throws std::invalid_argument for no robot or an empty topic
    ///
    DiffDriveOdometryTask(std::shared_ptr<DiffDriveInterfaceBase> robot, std::string topic);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    std::shared_ptr<DiffDriveInterfaceBase> robot_;
    std::string topic_;
    Publisher<DiffDriveInterfaceBase::Pose> pose_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_DIFF_DRIVE_TASKS_H
