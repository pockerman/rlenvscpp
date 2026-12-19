#ifndef BITSIM_RUNTIME_RUNTIME_MODULE_H
#define BITSIM_RUNTIME_RUNTIME_MODULE_H

/**
 * @defgroup bitsim_runtime bitsim::runtime
 * @brief Run the same robot application in a simulation and on a board.
 *
 * A RobotApp sees the robot only through an interface, such as DiffDriveInterfaceBase, and time
 * only through a Clock. A Runner runs it: it reads the sensors that are due, gives them to the
 * application, calls its step at its control rate, and waits for the next tick. In a simulation the
 * clock is a SimulationClock, whose waiting steps the simulation, and the robot a
 * CHRONO_DiffDriveRobot; on a board, a RealTimeClock, whose waiting sleeps, and a
 * BoardDiffDriveRobot. The application is the same code in both.
 */

namespace bitsim
{
///
/// @brief Running robot applications: clocks, the robot interfaces applications see, robot
/// applications and the runner that runs them, in a simulation or on a board
///
namespace runtime
{
}
} // namespace bitsim

#endif // BITSIM_RUNTIME_RUNTIME_MODULE_H
