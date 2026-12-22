#ifndef BITSIM_RUNTIME_STACK_FILE_CONTEXT_H
#define BITSIM_RUNTIME_STACK_FILE_CONTEXT_H

#include "bitsim/runtime/plant_base.h"
#include "bitsim/runtime/robot_interface_base.h"

#include <memory>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief What a stack file cannot hold and a stack read from one needs: the robot, whose sensors
/// and motors the tasks use, and the plant that simulates it
///
/// @details Both may be empty: a stack without a robot only schedules. A task type that needs the
/// robot, such as "sensor", throws without one; a file that gives a "plant_step" needs a plant,
/// and a plant needs a "plant_step".
///
struct StackFileContext
{
    /// @brief The robot the tasks drive; for the differential drive tasks, a DiffDriveInterfaceBase
    std::shared_ptr<RobotInterfaceBase> robot;

    /// @brief The plant StackSimulation::set_plant() is given
    std::shared_ptr<PlantBase> plant;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_STACK_FILE_CONTEXT_H
