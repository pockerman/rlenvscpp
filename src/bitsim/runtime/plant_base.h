#ifndef BITSIM_RUNTIME_PLANT_BASE_H
#define BITSIM_RUNTIME_PLANT_BASE_H

#include "bitsim/bitsim_types.h"

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief The robot's body and its world, as a StackSimulation advances them: in fixed steps
///
/// @details The plant is what the software controls. A StackSimulation steps it before it handles
/// the events of a time, up to the last step at or before that time, so a task that reads a sensor
/// when its job starts reads the state the plant had then, and a command a task gives the robot
/// acts from the step in which it is given.
///
/// The tasks reach the plant only through the robot: they read its sensors and command it, as
/// SensorTask and DiffDriveCommandTask do. The plant only moves time on. In bitsim the physics is
/// Chrono's: CHRONO_DiffDrivePlant steps a Chrono robot and its system.
///
class PlantBase
{
  public:
    virtual ~PlantBase() = default;

    // A plant is the robot and its world: it is shared, never copied
    PlantBase(const PlantBase &) = delete;
    PlantBase &operator=(const PlantBase &) = delete;

    ///
    /// @brief Advance the robot and its world by h seconds
    ///
    virtual void step(real_t h) = 0;

  protected:
    PlantBase() = default;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_PLANT_BASE_H
