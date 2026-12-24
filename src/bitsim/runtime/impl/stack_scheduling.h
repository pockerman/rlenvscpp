#ifndef BITSIM_RUNTIME_IMPL_STACK_SCHEDULING_H
#define BITSIM_RUNTIME_IMPL_STACK_SCHEDULING_H

/**
 * \file
 * \brief What a StackSimulation schedules: its cores, processes, threads, tasks and their jobs.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/clock/process_clock.h"
#include "bitsim/runtime/core_config.h"
#include "bitsim/runtime/impl/stack_messages.h"
#include "bitsim/runtime/impl/stack_time.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_config.h"

#include <algorithm>
#include <cassert>
#include <deque>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace bitsim
{
namespace runtime
{
namespace impl
{

// The weight of a NORMAL thread of nice 0
inline constexpr Time NICE_0_WEIGHT = 1024;

// The weight of a NORMAL thread of a nice value, as Linux weighs it
Time weight_of(int_t nice);

inline bool is_real_time(SchedulingPolicy policy) { return policy != SchedulingPolicy::NORMAL; }

// A job of a task: released, perhaps started, not finished
struct Job
{
    uint_t task;
    uint_t number;
    Time release;
    Time remaining;
    bool started{false};
    // the oldest origin of the messages the job read
    std::optional<Time> read_origin;
    // the chains' readings behind the messages the job read, by chain and topic
    std::vector<ChainMark> chain_reads;
    // what it published, which leaves when it finishes
    std::vector<PendingMessage> held;
    // the corrections it made to its process's clock, which take effect when it finishes
    std::vector<ClockCorrection> corrections;
};

// A core, and the threads it schedules
struct Core
{
    explicit Core(const CoreConfig &config);

    CoreConfig config;
    Time round_robin_slice;
    Time latency;
    Time min_granularity;
    Time wakeup_granularity;
    // the ready real-time threads that do not run, by priority, the highest first
    std::map<int_t, std::deque<uint_t>, std::greater<int_t>> ready;
    // the ready NORMAL threads that do not run, by virtual runtime, the least first
    std::set<std::pair<Time, uint_t>> normal_ready;
    std::optional<uint_t> running;
    // when the running thread got the core, or when its time on it was last counted
    Time segment_start{0};
    // counts the core's dispatches; a FINISH or SLICE_END of an older one is out of date
    uint_t dispatch{0};
    std::optional<uint_t> last_ran;
    // the least virtual runtime of the core's NORMAL threads, which never goes back
    Time min_virtual_runtime{0};
    // a NORMAL thread woke far enough behind the running one to preempt it
    bool wakeup_preemption{false};
    CoreStats stats;
};

// A process, pinned to a core
struct Process
{
    Process(const ProcessConfig &config, uint_t core);

    ProcessConfig config;
    uint_t core;
    ProcessClock clock;
    // the thread of a SINGLE_THREADED process
    std::optional<uint_t> thread;
};

// A thread: of a task, or of a SINGLE_THREADED process for all its tasks
struct Thread
{
    Thread(const Process &process, uint_t process_index, int_t priority, Time slice);

    uint_t process;
    uint_t core;
    SchedulingPolicy policy;
    int_t priority;
    Time weight;
    // the jobs released and not finished, in release order; empty while the thread sleeps
    std::deque<Job> jobs;
    // what is left of the thread's slice, ROUND_ROBIN or NORMAL
    Time slice_left;
    // the time on the core of a NORMAL thread, weighted: 1024 / weight of the real time
    Time virtual_runtime{0};
};

// A task: its configuration, code, process, thread and statistics
struct Task
{
    Task(const TaskConfig &config, std::shared_ptr<TaskBase> code, uint_t process, uint_t thread,
         const std::string &core);

    TaskConfig config;
    std::shared_ptr<TaskBase> code;
    uint_t process;
    uint_t thread;
    bool periodic;
    // from a job's release; 0 for none
    Time deadline;
    // the period of a periodic task's next release, and its true time; a RELEASE event for
    // another is out of date, since a correction of the clock moved the release
    uint_t next_period{0};
    Time next_release{0};
    TaskStats stats;
};

// The element at index, of a vector of the simulation's own; checked in Debug builds only
template <typename Vector> auto &element(Vector &items, uint_t index)
{
    assert(index < items.size());
    return items[index];
}

// The index of the element of that name
template <typename T>
std::optional<uint_t> find_named(const std::vector<T> &items, const std::string &name)
{
    const auto found = std::find_if(items.begin(), items.end(),
                                    [&](const T &item) { return item.config.name == name; });
    if (found == items.end())
    {
        return std::nullopt;
    }
    return static_cast<uint_t>(std::distance(items.begin(), found));
}

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_STACK_SCHEDULING_H
