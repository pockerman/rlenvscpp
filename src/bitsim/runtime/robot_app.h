#ifndef BITSIM_RUNTIME_ROBOT_APP_H
#define BITSIM_RUNTIME_ROBOT_APP_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/sensors/sensor_base.h"

#include <memory>
#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A robot application: what runs on the robot, the same in a simulation and on a board
///
/// @details A Runner runs it. It calls setup() once, then at every tick:
/// - on_sensors() with the sensors it has just read, if any were due: each sensor is read at its
///   own update rate, so a fast IMU can feed an estimator more often than the controller runs;
/// - step() every control_period() seconds: the application decides and commands the robot;
/// - done(), to know whether to stop.
///
/// When the run ends the runner calls teardown(), which stops the robot unless overridden.
///
/// A DiffDriveApp also runs on a StackSimulation, as tasks, through DiffDriveAppTasks.
///
/// The application sees the robot only through its interface, RobotInterface, which derives from
/// RobotInterfaceBase, such as DiffDriveInterfaceBase, and time only through the times it is given,
/// so it never knows whether it runs in a simulation.
///
template <typename RobotInterface> class RobotApp
{
  public:
    using interface_type = RobotInterface;
    using sensor_ptr = std::shared_ptr<sensors::SensorBase>;

    virtual ~RobotApp() = default;

    ///
    /// @brief How often step() is called [s]
    ///
    virtual real_t control_period() const = 0;

    ///
    /// @brief Called once before the first tick
    ///
    virtual void setup(RobotInterface & /*robot*/) {}

    ///
    /// @brief Called with the sensors read at the time t [s], when any were due
    ///
    virtual void on_sensors(const std::vector<sensor_ptr> & /*read*/, real_t /*t*/) {}

    ///
    /// @brief Decide and command the robot at the time t [s]
    ///
    virtual void step(real_t t, RobotInterface &robot) = 0;

    ///
    /// @brief Whether the application has finished
    ///
    virtual bool done() const { return false; }

    ///
    /// @brief Called once when the run ends; stops the robot
    ///
    virtual void teardown(RobotInterface &robot) { robot.stop(); }
};

///
/// @ingroup bitsim_runtime
/// @brief An application for a differential drive robot
///
using DiffDriveApp = RobotApp<DiffDriveInterfaceBase>;

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_ROBOT_APP_H
