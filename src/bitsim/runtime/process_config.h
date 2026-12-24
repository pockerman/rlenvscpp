#ifndef BITSIM_RUNTIME_PROCESS_CONFIG_H
#define BITSIM_RUNTIME_PROCESS_CONFIG_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/clock/process_clock.h"

#include <string>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief How a core chooses among the ready threads, as Linux does. A ready thread of a real-time
/// policy, FIFO or ROUND_ROBIN, always runs before a NORMAL one
///
enum class SchedulingPolicy
{
    ///
    /// @brief SCHED_FIFO, real time: the highest priority runs until it finishes or a higher one is
    /// ready; among equals, the one ready first
    ///
    FIFO,
    ///
    /// @brief SCHED_RR, real time: as FIFO, but threads of equal priority take turns, a time slice
    /// each
    ///
    ROUND_ROBIN,
    ///
    /// @brief SCHED_OTHER, what a process gets by default: a fair share of the core, weighted by
    /// the nice value, after the real-time threads
    ///
    NORMAL
};

///
/// @ingroup bitsim_runtime
/// @brief How a process runs its tasks on its threads
///
enum class Executor
{
    ///
    /// @brief One thread, which runs one job at a time, in the order the jobs were released: the
    /// default executor of ROS 2. A long job delays every other task of the process
    ///
    SINGLE_THREADED,
    ///
    /// @brief A thread per task, each scheduled on its own, as a real-time controller is written
    ///
    THREAD_PER_TASK
};

///
/// @ingroup bitsim_runtime
/// @brief The lowest and the highest real-time priority, as in Linux
///
inline constexpr int_t MIN_PRIORITY = 1;
inline constexpr int_t MAX_PRIORITY = 99;

///
/// @ingroup bitsim_runtime
/// @brief The lowest and the highest nice value, as in Linux: the lower, the larger the share
///
inline constexpr int_t MIN_NICE = -20;
inline constexpr int_t MAX_NICE = 19;

///
/// @ingroup bitsim_runtime
/// @brief A process: its core, how it runs its tasks, and how its threads are scheduled
///
struct ProcessConfig
{
    std::string name;

    /// @brief The core the process is pinned to
    std::string core;

    Executor executor{Executor::THREAD_PER_TASK};

    /// @brief The policy of its threads; NORMAL is what a process gets by default
    SchedulingPolicy policy{SchedulingPolicy::NORMAL};

    /// @brief The priority of its threads, from MIN_PRIORITY to MAX_PRIORITY, for FIFO and
    /// ROUND_ROBIN
    int_t priority{MIN_PRIORITY};

    /// @brief The nice value of its threads, from MIN_NICE to MAX_NICE, for NORMAL
    int_t nice{0};

    /// @brief The process's clock
    ClockConfig clock{};
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_PROCESS_CONFIG_H
