#ifndef BITSIM_RUNTIME_STACK_REPORT_H
#define BITSIM_RUNTIME_STACK_REPORT_H

#include "bitsim/bitsim_types.h"

#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief What happened to a job, in a StackSimulation's trace
///
enum class TraceEventType
{
    /// @brief The job was released: it is ready to run
    RELEASE,
    /// @brief The job got the core for the first time: its code ran and read its inputs
    START,
    /// @brief The job lost the core before it finished
    PREEMPT,
    /// @brief The job got the core back
    RESUME,
    /// @brief The job's execution time has been served
    FINISH,
    /// @brief The job's deadline passed before it finished
    DEADLINE_MISS
};

///
/// @ingroup bitsim_runtime
/// @return The name of the event, as in the trace's CSV file: "release", "start", ...
///
std::string to_string(TraceEventType type);

///
/// @ingroup bitsim_runtime
/// @brief One line of the trace: at the time, something happened to a job of a task on a core
///
struct TraceEvent
{
    real_t time{0.0};
    TraceEventType type{TraceEventType::RELEASE};
    std::string task;
    uint_t job{0};
    std::string core;
};

///
/// @ingroup bitsim_runtime
/// @brief What a task's jobs did in a run
///
struct TaskStats
{
    std::string name;
    std::string core;

    /// @brief Jobs released, finished and late; jobs released but not finished when the run ended
    /// are in n_released only
    uint_t n_released{0};
    uint_t n_finished{0};
    uint_t n_deadline_misses{0};

    /// @brief The response time of every finished job, from release to finish [s], in order
    std::vector<real_t> response_times;

    /// @brief How long every started job waited for the core, from release to start [s], in order
    std::vector<real_t> start_delays;

    /// @brief Time the task spent on the core [s]
    real_t cpu_time{0.0};

    real_t min_response() const;
    real_t mean_response() const;
    real_t max_response() const;

    ///
    /// @brief The response time that a fraction p of the jobs did not exceed, p in [0, 1], by the
    /// nearest rank; 0 with no finished jobs
    ///
    real_t response_percentile(real_t p) const;

    real_t max_start_delay() const;
};

///
/// @ingroup bitsim_runtime
/// @brief How busy a core was in a run
///
struct CoreStats
{
    std::string name;

    /// @brief Time the core ran a job [s]
    real_t busy_time{0.0};

    /// @brief How many times the core gave itself to another thread than the one it ran last
    uint_t n_context_switches{0};
};

///
/// @ingroup bitsim_runtime
/// @brief What a StackSimulation reports: the trace and the statistics of each task and core
///
struct StackReport
{
    /// @brief The simulated time the report covers [s]
    real_t duration{0.0};

    /// @brief Every event, in the order it happened
    std::vector<TraceEvent> trace;

    std::vector<TaskStats> tasks;
    std::vector<CoreStats> cores;

    ///
    /// @brief The statistics of a task, by name
    /// @throws std::out_of_range for a task the simulation does not have
    ///
    const TaskStats &task(const std::string &name) const;

    ///
    /// @brief The statistics of a core, by name
    /// @throws std::out_of_range for a core the simulation does not have
    ///
    const CoreStats &core(const std::string &name) const;

    ///
    /// @brief The fraction of the duration the core was busy
    ///
    real_t load(const std::string &core) const;

    ///
    /// @brief Write the trace to a CSV file: time [s], event, task, job, core
    /// @throws std::runtime_error if the file cannot be written
    ///
    void write_trace(const std::string &filename) const;

    ///
    /// @brief A table of the tasks and cores, to print
    ///
    std::string summary() const;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_STACK_REPORT_H
