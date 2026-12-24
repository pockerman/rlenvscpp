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
 *
 * The Runner models an ideal computer: the application takes no time. A StackSimulation models a
 * real one: tasks, each a TaskBase, whose jobs take time (ExecutionTimeBase), in processes on cores
 * that schedule them as Linux does, FIFO, round-robin or NORMAL; typed topics with latencies, queue
 * depths and losses; a clock per process; and a plant, the simulated robot (PlantBase). It reports
 * a trace of every job and message and the statistics of each task, topic and core (StackReport).
 * Chains, paths of topics from a sensor to the motors (ChainConfig), give the end-to-end latency
 * and the data age of what the robot acts on (ChainStats). The Python module bitsim.stack_trace
 * draws a trace as a Gantt chart.
 *
 * A task can correct its process's clock, TaskContextBase::correct_clock(), with a step and a
 * change of rate (ClockCorrection), and the process's periodic tasks follow the corrected clock.
 * ClockSyncRequestTask, ClockSyncServerTask and ClockSyncClientTask synchronise a process's clock
 * with another's over topics, as NTP does, from the stamps of the messages and the times they
 * arrived (Message::received). The report keeps every process's clock (ProcessStats).
 *
 * A stack can be built in C++, or read from a stack file, StackSimulation::from_file(): the
 * entries stack_file.h describes, and tasks built by their "type" from the TaskRegistry.
 *
 * A DiffDriveApp written for a Runner runs on a stack unchanged, as tasks, DiffDriveAppTasks:
 * sensor tasks hand it the readings that arrived on their topics, and a step task calls its step
 * with the robot over topics, the odometry that arrived and commands published, so that it can be
 * given execution times, threads and a process.
 */

namespace bitsim
{
///
/// @brief Running robot applications: clocks, the robot interfaces applications see, robot
/// applications and the runner that runs them, in a simulation or on a board; and the simulation
/// of a robot's software stack
///
namespace runtime
{
}
} // namespace bitsim

#endif // BITSIM_RUNTIME_RUNTIME_MODULE_H
