#ifndef BITSIM_RUNTIME_STACK_SIMULATION_H
#define BITSIM_RUNTIME_STACK_SIMULATION_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/execution_time_base.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/task_base.h"

#include <memory>
#include <string>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief How a core chooses among the ready threads of real-time priority, as Linux does
///
enum class SchedulingPolicy
{
    ///
    /// @brief SCHED_FIFO: the highest priority runs until it finishes or a higher one is ready;
    /// among equals, the one ready first
    ///
    FIFO,
    ///
    /// @brief SCHED_RR: as FIFO, but threads of equal priority take turns, a time slice each
    ///
    ROUND_ROBIN
};

///
/// @ingroup bitsim_runtime
/// @brief The lowest and the highest real-time priority, as in Linux
///
inline constexpr int_t MIN_PRIORITY = 1;
inline constexpr int_t MAX_PRIORITY = 99;

///
/// @ingroup bitsim_runtime
/// @brief A core of the robot's computer
///
struct CoreConfig
{
    std::string name;

    /// @brief The time slice of ROUND_ROBIN threads [s]; Linux's default is 100 ms
    real_t round_robin_slice{0.1};
};

///
/// @ingroup bitsim_runtime
/// @brief A periodic task: when its jobs are released, how urgent they are and how long they take
///
/// @details Job k is released at offset + k period, and should finish by its release plus the
/// deadline. Each task runs on a thread of its own, on its core, with its policy and priority.
///
struct TaskConfig
{
    std::string name;

    /// @brief The core the task's thread runs on
    std::string core;

    /// @brief The time between two releases [s], positive
    real_t period{0.0};

    /// @brief When the first job is released [s]
    real_t offset{0.0};

    /// @brief The time a job has from its release to finish [s]; 0 for the period
    real_t deadline{0.0};

    SchedulingPolicy policy{SchedulingPolicy::FIFO};

    /// @brief From MIN_PRIORITY to MAX_PRIORITY; the higher, the more urgent
    int_t priority{MIN_PRIORITY};

    /// @brief How long a job computes; built in C++ or from JSON with ExecutionTimeBase::create()
    std::shared_ptr<ExecutionTimeBase> execution{std::make_shared<ConstantExecutionTime>(0.0)};
};

///
/// @ingroup bitsim_runtime
/// @brief How a StackSimulation runs
///
struct StackSimulationOptions
{
    /// @brief The seed of the execution times
    uint_t seed{42};

    /// @brief Keep a trace of every event; without it only the statistics are kept
    bool trace{true};
};

///
/// @ingroup bitsim_runtime
/// @brief A discrete-event simulation of a robot's software: tasks whose jobs take time, on cores
/// that schedule them
///
/// @details Nothing runs in parallel. The simulation keeps a queue of events in time order and
/// handles them one by one: at each time, jobs finishing, then time slices ending, then deadlines
/// passing, then jobs being released, and then each core chooses what runs next. A task's code runs
/// instantly when its job starts; the job then holds the core for its execution time, drawn from
/// its ExecutionTime model with the simulation's seed. So a run depends only on its configuration
/// and seed.
///
/// The cores schedule as Linux schedules real-time threads: the ready thread of the highest
/// priority runs; a thread that becomes ready goes behind the ready threads of its priority, and a
/// thread that is preempted goes back in front of them. ROUND_ROBIN threads of equal priority take
/// turns at the end of each slice; one preempted keeps what is left of its slice. A job released
/// while the task's previous job is still running waits for it.
///
/// Times are kept in whole nanoseconds, so releases do not drift and results worked out by hand
/// come out exactly.
///
/// The simulation can be advanced in steps, with run_until(), and reported on at any point.
///
class StackSimulation
{
  public:
    explicit StackSimulation(const StackSimulationOptions &options = {});
    ~StackSimulation();

    StackSimulation(const StackSimulation &) = delete;
    StackSimulation &operator=(const StackSimulation &) = delete;
    StackSimulation(StackSimulation &&) noexcept;
    StackSimulation &operator=(StackSimulation &&) noexcept;

    ///
    /// @throws std::invalid_argument for an empty or repeated name, or a slice that is not positive
    /// @throws std::logic_error once the simulation has started
    ///
    void add_core(const CoreConfig &config);

    ///
    /// @brief Add a task, with its code; with no code its jobs only take time
    /// @throws std::invalid_argument for an empty or repeated name, an unknown core, a period that
    /// is not positive, a negative offset or deadline, or a priority out of range
    /// @throws std::logic_error once the simulation has started
    ///
    void add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code = nullptr);

    ///
    /// @brief Handle every event up to the time t [s]; the first call sets up the tasks
    /// @throws std::invalid_argument for a time before now()
    ///
    void run_until(real_t t);

    ///
    /// @brief Run for duration seconds from now, and report
    ///
    StackReport run(real_t duration);

    ///
    /// @brief The simulated time [s]
    ///
    real_t now() const noexcept;

    ///
    /// @brief The trace and statistics from the start to now()
    ///
    StackReport report() const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_STACK_SIMULATION_H
