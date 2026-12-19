#ifndef BITSIM_RUNTIME_DIFF_DRIVE_INTERFACE_BASE_H
#define BITSIM_RUNTIME_DIFF_DRIVE_INTERFACE_BASE_H

#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/diff_drive_odometry.h"
#include "bitsim/runtime/robot_interface_base.h"

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief The interface through which a robot application sees a differential drive robot and
/// commands it
///
/// @details The application commands the robot's velocity and knows where the robot is only from
/// its odometry, the wheels' encoders, as a real robot does: never from where a simulation knows
/// it is. The odometry starts at the origin, heading along x, where the robot is when it starts.
///
/// The robots implement it: rb::bitsim_chrono::CHRONO_DiffDriveRobot in a simulation, and
/// BoardDiffDriveRobot on a board.
///
class DiffDriveInterfaceBase : public RobotInterfaceBase
{
  public:
    using Pose = estimation::DiffDriveOdometry::Pose;

    ///
    /// @brief Drive at v [m/s] and turn at omega [rad/s], counterclockwise positive
    ///
    virtual void set_velocity(real_t v, real_t omega) = 0;

    ///
    /// @brief Where the robot is, from its wheel encoders, as of the last sync()
    ///
    virtual Pose odometry() const = 0;

    void stop() override { set_velocity(0.0, 0.0); }
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_DIFF_DRIVE_INTERFACE_BASE_H
