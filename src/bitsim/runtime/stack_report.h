#ifndef BITSIM_RUNTIME_STACK_REPORT_H
#define BITSIM_RUNTIME_STACK_REPORT_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/clock/process_clock.h"

#include <filesystem>
#include <map>
#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief What happened to a job or a message, in a StackSimulation's trace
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
    DEADLINE_MISS,
    /// @brief The job finished and its message left, on the event's topic
    PUBLISH,
    /// @brief A message reached the event's task, the subscriber, on the event's topic
    DELIVER,
    /// @brief A message reached a full queue of the event's task, which dropped its oldest
    DROP,
    /// @brief A message to the event's task was lost on the way
    LOSS
};

///
/// @ingroup bitsim_runtime
/// @return The name of the event, as in the trace's CSV file: "release", "start", ...
///
std::string to_string(TraceEventType type);

///
/// @ingroup bitsim_runtime
/// @brief What a task's thread is doing, as Linux sees a thread
///
enum class TaskState
{
    /// @brief No job to do: the thread waits for its next release (Linux: sleeping)
    SLEEPING,
    /// @brief A job released and waiting for the core (Linux: runnable)
    READY,
    /// @brief On the core
    RUNNING
};

///
/// @ingroup bitsim_runtime
/// @return The name of the state: "sleeping", "ready", "running"
///
std::string to_string(TaskState state);

///
/// @ingroup bitsim_runtime
/// @brief From the time on [s], a task's thread was in the state
///
struct StateChange
{
    real_t time{0.0};
    TaskState state{TaskState::SLEEPING};
};

///
/// @ingroup bitsim_runtime
/// @brief One line of the trace: at the true time, something happened to a job of a task, in its
/// process on its core; or to a message on a topic, published by a job of the task (PUBLISH) or
/// on its way to the task (DELIVER, DROP, LOSS), whose job is then the message's sequence number
///
struct TraceEvent
{
    real_t time{0.0};
    TraceEventType type{TraceEventType::RELEASE};
    std::string task;
    uint_t job{0};
    std::string process;
    std::string core;
    /// @brief The topic of a message event; empty for a job's
    std::string topic;
};

///
/// @ingroup bitsim_runtime
/// @brief What a task's jobs did in a run
///
struct TaskStats
{
    std::string name;
    std::string process;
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

    /// @brief By topic, the age of every message the task read, from the message's origin to the
    /// read [s]: how old the sensor data behind the task's inputs was when it used them
    std::map<std::string, std::vector<real_t>> input_ages;

    ///
    /// @brief The mean and the largest age of what the task read on a topic [s]; 0 if it read
    /// nothing there
    ///
    real_t mean_input_age(const std::string &topic) const;
    real_t max_input_age(const std::string &topic) const;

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
/// @brief What went through a topic in a run
///
struct TopicStats
{
    std::string name;

    /// @brief Messages published; deliveries to subscribers, deliveries lost on the way, and
    /// queued messages dropped from a full queue
    uint_t n_published{0};
    uint_t n_delivered{0};
    uint_t n_lost{0};
    uint_t n_dropped{0};

    /// @brief The time every delivered message took, from its publication to its subscriber [s]
    std::vector<real_t> latencies;

    /// @brief The age of every message a subscriber read, from the message's origin to the read
    /// [s]: how old the sensor data behind it was when it was used
    std::vector<real_t> ages;

    real_t max_latency() const;
    real_t max_age() const;
    real_t mean_age() const;
};

///
/// @ingroup bitsim_runtime
/// @brief What went through a chain in a run: how long the stack took from a sensor's readings to
/// acting on them
///
/// @details A reading enters the chain when it is published on the chain's first topic. A job that
/// reads chain messages on one topic passes the readings behind them, the oldest and the newest, to
/// what it publishes on the next; a job that reads several messages, from a queue, passes the
/// oldest and the newest of them all. Each read of the last topic is an end of the chain.
///
/// - The **end-to-end latency** of a reading is the time from its origin to the first end whose
///   newest reading is as new as it or newer: when the stack first acted on what the sensor saw. A
///   reading that a later one overtook, in a queue that dropped it or a task that read only the
///   latest, is acted on with the later one, so its latency includes the wait for it.
/// - The **data age** of an end is the time from the oldest reading behind it to the read: how old
///   the oldest data the stack acted on was.
///
/// Readings no end has acted on when the run stops have no latency.
///
struct ChainStats
{
    std::string name;
    std::vector<std::string> topics;

    /// @brief Readings published on the first topic, and reads of the last one with readings behind
    uint_t n_entered{0};
    uint_t n_ends{0};

    /// @brief The end-to-end latency of every reading acted on [s], in the order they were
    std::vector<real_t> latencies;

    /// @brief The data age of every end [s], in order
    std::vector<real_t> ages;

    real_t mean_latency() const;
    real_t max_latency() const;
    real_t mean_age() const;
    real_t max_age() const;

    ///
    /// @brief The latency, or age, that a fraction p of them did not exceed, p in [0, 1], by the
    /// nearest rank; 0 with none
    ///
    real_t latency_percentile(real_t p) const;
    real_t age_percentile(real_t p) const;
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
/// @brief A process in a run: its core, and its clock with the corrections made to it
///
/// @details The clock says what the process's clock showed at any time of the run, so
/// `clock.at(t) - t` is its error at the true time t, and the difference of two processes' clocks
/// at t is how far apart they were.
///
struct ProcessStats
{
    ProcessStats(std::string name, std::string core, ProcessClock clock);

    std::string name;
    std::string core;
    ProcessClock clock;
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
    std::vector<TopicStats> topics;
    std::vector<ChainStats> chains;
    std::vector<ProcessStats> processes;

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
    /// @brief The statistics of a topic, by name
    /// @throws std::out_of_range for a topic no task used
    ///
    const TopicStats &topic(const std::string &name) const;

    ///
    /// @brief The statistics of a chain, by name
    /// @throws std::out_of_range for a chain the simulation does not have
    ///
    const ChainStats &chain(const std::string &name) const;

    ///
    /// @brief A process, by name
    /// @throws std::out_of_range for a process the simulation does not have
    ///
    const ProcessStats &process(const std::string &name) const;

    ///
    /// @brief The fraction of the duration the core was busy
    ///
    real_t load(const std::string &core) const;

    ///
    /// @brief The states a task's thread went through, in order, from the trace: sleeping from 0,
    /// then a change at every release, start, preemption, resumption and finish that changed it.
    /// Deadline misses are in the trace, not here: they are not a state
    /// @throws std::out_of_range for a task the simulation does not have
    /// @throws std::logic_error if the simulation kept no trace
    ///
    std::vector<StateChange> timeline(const std::string &task) const;

    ///
    /// @brief The state of a task's thread at the time t [s]: after every change at t
    /// @throws as timeline()
    ///
    TaskState state_at(const std::string &task, real_t t) const;

    ///
    /// @brief Write the trace to a CSV file: time [s], event, task, job, process, core, topic
    /// @throws std::runtime_error if the file cannot be written
    ///
    void write_trace(const std::filesystem::path &filename) const;

    ///
    /// @brief A chart of the tasks' states from the time from to the time to [s], a column every
    /// step [s], a line per task, labelled with the task and its core: '#' running, '-' ready,
    /// '.' sleeping, '!' a missed deadline; with a time axis in milliseconds every ten columns
    /// @throws as timeline()
    ///
    std::string chart(const std::vector<std::string> &tasks, real_t from, real_t to,
                      real_t step) const;

    ///
    /// @brief A table of the tasks and cores, of the topics and chains if there are any, and of
    /// the processes' clocks if one was corrected, to print
    ///
    std::string summary() const;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_STACK_REPORT_H
