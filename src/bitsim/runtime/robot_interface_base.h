#ifndef BITSIM_RUNTIME_ROBOT_INTERFACE_BASE_H
#define BITSIM_RUNTIME_ROBOT_INTERFACE_BASE_H

#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/sensor_manager.h"

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief The base of the interfaces through which a robot application sees a robot and acts on
/// it: its sensors, and whatever sync() needs to exchange with the robot
///
/// @details A Runner calls sync() at every tick, before it reads the sensors: a simulated robot
/// brings its odometry up to date; a robot on a board also sends its commands to the board and
/// receives what the board measured. Each kind of robot derives an interface of its own from it,
/// with how the robot is commanded, such as DiffDriveInterfaceBase.
///
class RobotInterfaceBase
{
  public:
    virtual ~RobotInterfaceBase() = default;

    ///
    /// @brief The sensors of the robot, each read at its own rate
    ///
    virtual sensors::SensorManager &sensors() = 0;

    ///
    /// @brief Exchange with the robot what has changed up to the time t [s]
    ///
    virtual void sync(real_t /*t*/) {}

    ///
    /// @brief Whether the robot is ready to run: on a board, whether the board and the sensors
    /// are reporting
    ///
    virtual bool is_ready() const { return true; }

    ///
    /// @brief Stop moving
    ///
    virtual void stop() = 0;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_ROBOT_INTERFACE_BASE_H
