#ifndef BITSIM_RUNTIME_STACK_CONTEXT_H
#define BITSIM_RUNTIME_STACK_CONTEXT_H

#include "bitsim/runtime/diff_drive_app_tasks.h"
#include "bitsim/runtime/plant_base.h"
#include "bitsim/runtime/robot_interface_base.h"

#include <map>
#include <memory>
#include <string>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief The objects a stack runs with, which JSON cannot describe: the robot, whose sensors and
/// motors the tasks use, the plant that simulates it, and the applications that run as tasks
///
/// @details StackSimulation::from_json() gives the plant to set_plant(), and the TaskRegistry gives
/// the robot and the applications to the builders of the task types. Both may be empty: a stack
/// without a robot only schedules. A task type that needs the robot, such as "sensor", throws
/// without one; a file that gives a "plant_step" needs a plant, and a plant needs a "plant_step".
///
struct StackContext
{
    /// @brief The robot the tasks drive; for the differential drive tasks, a DiffDriveInterfaceBase
    std::shared_ptr<RobotInterfaceBase> robot;

    /// @brief The plant StackSimulation::set_plant() is given
    std::shared_ptr<PlantBase> plant;

    /// @brief The applications, by the name the tasks of the types "diff_drive_app_sensors" and
    /// "diff_drive_app_step" give as "app"
    std::map<std::string, std::shared_ptr<DiffDriveAppTasks>> apps;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_STACK_CONTEXT_H
