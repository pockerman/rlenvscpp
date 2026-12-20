#ifndef BITSIM_RUNTIME_STACK_SIMULATION_H
#define BITSIM_RUNTIME_STACK_SIMULATION_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/execution_time_base.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/task_base.h"

#include <memory>
#include <string>
#include <vector>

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
/// @brief A core of the robot's computer
///
/// @details NORMAL threads are scheduled as Linux's fair scheduler, CFS, schedules them: each
/// accumulates a virtual runtime, its time on the core weighted by its nice value, and the thread
/// with the least runs. It runs for its share of the latency, weighted, but at least the minimum
/// granularity. A thread that wakes from sleep is placed half a latency behind the others, and
/// preempts the running thread if its virtual runtime is behind by more than the wakeup
/// granularity. The defaults are those of Linux before 6.6.
///
struct CoreConfig
{
    std::string name;

    /// @brief The time slice of ROUND_ROBIN threads [s]; Linux's default is 100 ms
    real_t round_robin_slice{0.1};

    /// @brief The period in which every ready NORMAL thread runs once [s]
    real_t normal_latency{0.006};

    /// @brief The shortest slice of a NORMAL thread [s]
    real_t normal_min_granularity{0.00075};

    /// @brief How far behind in virtual runtime a waking NORMAL thread must be to preempt the
    /// running one [s]
    real_t normal_wakeup_granularity{0.001};
};

///
/// @ingroup bitsim_runtime
/// @brief The clock of a process: c(t) = offset + (1 + drift) t + jitter, at the true time t
///
/// @details Each process reads its own clock. Its periodic tasks are released by it, and the
/// messages it publishes are stamped with it, so two processes whose clocks differ disagree on
/// when things happened, as on a real robot. The defaults are a perfect clock.
///
struct ClockConfig
{
    /// @brief What the clock reads at the true time 0 [s]
    real_t offset{0.0};

    /// @brief How much faster than the true time the clock runs, in parts per million
    real_t drift_ppm{0.0};

    /// @brief The standard deviation of the noise on each reading [s]
    real_t jitter{0.0};
};

///
/// @ingroup bitsim_runtime
/// @brief A topic: how many messages a subscriber queues, how long they take to arrive, and how
/// many are lost
///
/// @details A message takes the time to its subscriber that the two tasks' places give: a copy
/// within a process, a context switch between processes on one core, an inter-process or network
/// transfer between cores. A subscriber queues at most depth messages; when the queue is full
/// the oldest is dropped. A topic that is not added has the defaults: a depth of 10, no latency,
/// no losses.
///
struct TopicConfig
{
    std::string name;

    /// @brief The messages a subscriber queues, at least 1
    uint_t depth{10};

    /// @brief The time a message takes to a subscriber in the same process [s]
    real_t same_process_latency{0.0};

    /// @brief ... in another process on the same core [s]
    real_t same_core_latency{0.0};

    /// @brief ... in a process on another core [s]
    real_t other_core_latency{0.0};

    /// @brief The probability that a message to a subscriber is lost, in [0, 1)
    real_t loss{0.0};
};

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

///
/// @ingroup bitsim_runtime
/// @brief A task: its process, when its jobs are released and how long they take
///
/// @details A task is periodic or triggered. A periodic task's job k is released when its
/// process's clock reads offset + k period. A triggered task's job is released each time a message
/// arrives on one of its triggers. A job should finish by its release plus the deadline.
///
struct TaskConfig
{
    std::string name;

    /// @brief The process the task runs in
    std::string process;

    /// @brief The time between two releases on the process's clock [s]; positive for a periodic
    /// task, 0 for a triggered one
    real_t period{0.0};

    /// @brief When the first job is released, on the process's clock [s]
    real_t offset{0.0};

    /// @brief The topics whose messages release a job; empty for a periodic task
    std::vector<std::string> triggers;

    /// @brief The time a job has from its release to finish [s]; 0 for the period, or for a
    /// triggered task, no deadline
    real_t deadline{0.0};

    /// @brief A priority of the task's own thread, in a THREAD_PER_TASK process of a real-time
    /// policy; 0 for the process's
    int_t priority{0};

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
/// @details Tasks run in processes, and processes are pinned to cores. A process runs its tasks on
/// threads, by its Executor: a thread per task, or one thread for all. Each core schedules the
/// threads pinned to it.
///
/// Nothing runs in parallel. The simulation keeps a queue of events in time order and handles them
/// one by one: at each time, jobs finishing, then time slices ending, then deadlines passing, then
/// jobs being released, and then each core chooses what runs next. A task's code runs instantly
/// when its job starts; the job then holds its thread for its execution time, drawn from its
/// ExecutionTimeBase model with the simulation's seed. So a run depends only on its configuration
/// and seed.
///
/// The cores schedule as Linux does. A ready real-time thread, FIFO or ROUND_ROBIN, runs before
/// any NORMAL one. Among real-time threads the highest priority runs; a thread that becomes ready
/// goes behind the ready threads of its priority, and a thread that is preempted goes back in front
/// of them. ROUND_ROBIN threads of equal priority take turns at the end of each slice; one
/// preempted keeps what is left of its slice. NORMAL threads share what is left fairly, as
/// CoreConfig describes. A job released while its thread is busy waits for it.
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
    /// @throws std::invalid_argument for an empty or repeated name, or a slice or granularity that
    /// is not positive
    /// @throws std::logic_error once the simulation has started
    ///
    void add_core(const CoreConfig &config);

    ///
    /// @throws std::invalid_argument for an empty or repeated name, an unknown core, a priority or
    /// nice value out of range
    /// @throws std::logic_error once the simulation has started
    ///
    void add_process(const ProcessConfig &config);

    ///
    /// @brief Set how a topic queues, delays and loses its messages; a topic not added has the
    /// defaults of TopicConfig
    /// @throws std::invalid_argument for an empty or repeated name, a depth of 0, a negative
    /// latency, or a loss outside [0, 1)
    /// @throws std::logic_error once the simulation has started
    ///
    void add_topic(const TopicConfig &config);

    ///
    /// @brief Add a task, with its code; with no code its jobs only take time
    /// @throws std::invalid_argument for an empty or repeated name, an unknown process, a period
    /// that is not positive, a negative offset or deadline, a priority out of range or where the
    /// process does not take one, or no execution time model
    /// @throws std::logic_error once the simulation has started
    ///
    void add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code = nullptr);

    ///
    /// @brief Handle every event up to the true time t [s]; the first call sets up the tasks
    /// @throws std::invalid_argument for a time before now(), or, from a task's setup(), for a
    /// topic used with two types
    /// @throws std::logic_error from a task that subscribes or advertises outside setup(), or
    /// reads or publishes outside run()
    ///
    void run_until(real_t t);

    ///
    /// @brief Run for duration seconds from now, and report
    ///
    StackReport run(real_t duration);

    ///
    /// @brief The simulated true time [s]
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
