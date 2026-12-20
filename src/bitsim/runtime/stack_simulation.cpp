#include "bitsim/runtime/stack_simulation.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <iterator>
#include <map>
#include <optional>
#include <queue>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

namespace bitsim
{
namespace runtime
{

namespace
{

// The simulation's time, in nanoseconds
using Time = std::int64_t;

constexpr real_t NANOSECONDS = 1.0e9;

Time to_time(real_t seconds) { return static_cast<Time>(std::llround(seconds * NANOSECONDS)); }

real_t to_seconds(Time time) { return static_cast<real_t>(time) / NANOSECONDS; }

// What can happen at a time, in the order it is handled when several happen at once
enum class EventKind : uint_t
{
    FINISH,
    SLICE_END,
    DEADLINE,
    RELEASE
};

constexpr uint_t N_EVENT_KINDS = 4;

struct Event
{
    Time time;
    EventKind kind;
    // the order events were queued in, so that equal times are always handled in the same order
    uint_t sequence;
    // the core of a FINISH or SLICE_END, the task of a DEADLINE or RELEASE
    uint_t index;
    // the core's dispatch of a FINISH or SLICE_END, the job of a DEADLINE or RELEASE
    uint_t value;

    bool operator>(const Event &other) const
    {
        return std::tie(time, kind, sequence) > std::tie(other.time, other.kind, other.sequence);
    }
};

// The events to come, the earliest first
class EventQueue
{
  public:
    void push(Time time, EventKind kind, uint_t index, uint_t value)
    {
        events_.push({time, kind, n_pushed_++, index, value});
    }

    bool empty() const noexcept { return events_.empty(); }

    // The time of the next event; call only when not empty
    Time next_time() const { return events_.top().time; }

    // Take the next event out of the queue
    Event pop()
    {
        const Event event = events_.top();
        events_.pop();
        return event;
    }

  private:
    std::priority_queue<Event, std::vector<Event>, std::greater<Event>> events_;
    uint_t n_pushed_{0};
};

// The weight of a NORMAL thread by its nice value, from -20 to 19: Linux's sched_prio_to_weight,
// in kernel/sched/core.c. Nice 0 weighs 1024 and each step about 1.25 times, so that one step of
// nice moves about 10 % of the CPU between two competing threads. The values are copied, not
// computed, so that the shares are the kernel's
constexpr std::array<Time, 40> NICE_TO_WEIGHT{
    88761, 71755, 56483, 46273, 36291, 29154, 23254, 18705, 14949, 11916, 9548, 7620, 6100, 4904,
    3906,  3121,  2501,  1991,  1586,  1277,  1024,  820,   655,   526,   423,  335,  272,  215,
    172,   137,   110,   87,    70,    56,    45,    36,    29,    23,    18,   15};

constexpr Time NICE_0_WEIGHT = 1024;

Time weight_of(int_t nice) { return NICE_TO_WEIGHT.at(static_cast<uint_t>(nice - MIN_NICE)); }

bool is_real_time(SchedulingPolicy policy) { return policy != SchedulingPolicy::NORMAL; }

struct Job
{
    uint_t task;
    uint_t number;
    Time release;
    Time remaining;
    bool started{false};
};

struct Core
{
    explicit Core(const CoreConfig &config)
        : config(config), round_robin_slice(to_time(config.round_robin_slice)),
          latency(to_time(config.normal_latency)),
          min_granularity(to_time(config.normal_min_granularity)),
          wakeup_granularity(to_time(config.normal_wakeup_granularity))
    {
        stats.name = config.name;
    }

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

struct Process
{
    Process(const ProcessConfig &config, uint_t core) : config(config), core(core) {}

    ProcessConfig config;
    uint_t core;
    // the thread of a SINGLE_THREADED process
    std::optional<uint_t> thread;
};

// A thread: of a task, or of a SINGLE_THREADED process for all its tasks
struct Thread
{
    Thread(const Process &process, uint_t process_index, int_t priority, Time slice)
        : process(process_index), core(process.core), policy(process.config.policy),
          priority(priority), weight(weight_of(process.config.nice)), slice_left(slice)
    {
    }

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

struct Task
{
    Task(const TaskConfig &config, std::shared_ptr<TaskBase> code, uint_t process, uint_t thread,
         const std::string &core)
        : config(config), code(std::move(code)), process(process), thread(thread),
          period(to_time(config.period)), offset(to_time(config.offset)),
          deadline(config.deadline == 0.0 ? period : to_time(config.deadline))
    {
        stats.name = config.name;
        stats.process = config.process;
        stats.core = core;
    }

    TaskConfig config;
    std::shared_ptr<TaskBase> code;
    uint_t process;
    uint_t thread;
    Time period;
    Time offset;
    Time deadline;
    TaskStats stats;
};

class Context final : public TaskContextBase
{
  public:
    Context(Time now, uint_t job, Time release, const std::string &name)
        : now_(to_seconds(now)), job_(job), release_(to_seconds(release)), name_(name)
    {
    }

    real_t now() const override { return now_; }
    uint_t job() const override { return job_; }
    real_t release_time() const override { return release_; }
    const std::string &task_name() const override { return name_; }

  private:
    real_t now_;
    uint_t job_;
    real_t release_;
    const std::string &name_;
};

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

void check_core(const CoreConfig &config, const std::vector<Core> &cores)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackSimulation: core " + config.name + " " + what); };

    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a core needs a name");
    }
    if (find_named(cores, config.name))
    {
        fail("is there twice");
    }
    if (to_time(config.round_robin_slice) <= 0)
    {
        fail("needs a positive round-robin slice");
    }
    if (to_time(config.normal_latency) <= 0 || to_time(config.normal_min_granularity) <= 0)
    {
        fail("needs a positive latency and minimum granularity");
    }
    if (to_time(config.normal_wakeup_granularity) < 0)
    {
        fail("has a negative wakeup granularity");
    }
}

// Checks a process, and returns the index of its core
uint_t check_process(const ProcessConfig &config, const std::vector<Core> &cores,
                     const std::vector<Process> &processes)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackSimulation: process " + config.name + " " + what); };

    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a process needs a name");
    }
    if (find_named(processes, config.name))
    {
        fail("is there twice");
    }
    if (is_real_time(config.policy) &&
        (config.priority < MIN_PRIORITY || config.priority > MAX_PRIORITY))
    {
        fail("has a priority that is not from 1 to 99");
    }
    if (config.nice < MIN_NICE || config.nice > MAX_NICE)
    {
        fail("has a nice value that is not from -20 to 19");
    }
    const auto core = find_named(cores, config.core);
    if (!core)
    {
        fail("is on core " + config.core + ", which the simulation does not have");
    }
    return *core;
}

// Checks a task, and returns the index of its process
uint_t check_task(const TaskConfig &config, const std::vector<Process> &processes,
                  const std::vector<Task> &tasks)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackSimulation: task " + config.name + " " + what); };

    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a task needs a name");
    }
    if (find_named(tasks, config.name))
    {
        fail("is there twice");
    }
    if (to_time(config.period) <= 0)
    {
        fail("needs a positive period");
    }
    if (to_time(config.offset) < 0 || to_time(config.deadline) < 0)
    {
        fail("has a negative offset or deadline");
    }
    if (!config.execution)
    {
        fail("has no execution time model");
    }
    const auto process = find_named(processes, config.process);
    if (!process)
    {
        fail("is in process " + config.process + ", which the simulation does not have");
    }
    if (config.priority != 0)
    {
        const auto &process_config = processes.at(*process).config;
        if (process_config.executor != Executor::THREAD_PER_TASK ||
            !is_real_time(process_config.policy))
        {
            fail("has a priority of its own, which only a THREAD_PER_TASK process of a real-time "
                 "policy gives");
        }
        if (config.priority < MIN_PRIORITY || config.priority > MAX_PRIORITY)
        {
            fail("has a priority that is not from 1 to 99");
        }
    }
    return *process;
}

} // namespace

struct StackSimulation::Impl
{
    explicit Impl(const StackSimulationOptions &options) : options(options), generator(options.seed)
    {
    }

    void check_not_started() const;
    void start();
    void handle(const Event &event);
    void release(const Event &event);
    void check_deadline(const Event &event);
    void finish(const Event &event);
    void end_slice(const Event &event);
    void wake(uint_t thread);
    void make_ready(uint_t thread, bool preempted);
    bool should_preempt(Core &core) const;
    void dispatch(uint_t core);
    Time normal_slice(const Core &core, const Thread &thread) const;
    void run_on(uint_t core, uint_t thread);
    void count_time(Core &core);
    void record(TraceEventType type, const Task &task, uint_t job);

    // The elements by index. The indices are the simulation's own, valid by construction, and
    // these run for every event: they are checked in Debug builds only
    Core &core_at(uint_t index)
    {
        assert(index < cores.size());
        return cores[index];
    }
    Process &process_at(uint_t index)
    {
        assert(index < processes.size());
        return processes[index];
    }
    Thread &thread_at(uint_t index)
    {
        assert(index < threads.size());
        return threads[index];
    }
    const Thread &thread_at(uint_t index) const
    {
        assert(index < threads.size());
        return threads[index];
    }
    Task &task_at(uint_t index)
    {
        assert(index < tasks.size());
        return tasks[index];
    }

    // The handlers of the events, in the order of EventKind
    static constexpr std::array<void (Impl::*)(const Event &), N_EVENT_KINDS> HANDLERS{
        &Impl::finish, &Impl::end_slice, &Impl::check_deadline, &Impl::release};

    StackSimulationOptions options;
    ExecutionTimeBase::generator_type generator;
    std::vector<Core> cores;
    std::vector<Process> processes;
    std::vector<Thread> threads;
    std::vector<Task> tasks;
    EventQueue events;
    Time now{0};
    bool started{false};
    std::vector<TraceEvent> trace;
};

void StackSimulation::Impl::check_not_started() const
{
    if (started)
    {
        throw std::logic_error("StackSimulation: cores, processes and tasks are added before it "
                               "starts");
    }
}

void StackSimulation::Impl::record(TraceEventType type, const Task &task, uint_t job)
{
    if (options.trace)
    {
        trace.push_back({to_seconds(now), type, task.config.name, job, task.config.process,
                         core_at(thread_at(task.thread).core).config.name});
    }
}

void StackSimulation::Impl::start()
{
    started = true;
    for (uint_t i = 0; i < tasks.size(); ++i)
    {
        auto &task = task_at(i);
        if (task.code)
        {
            Context context(now, 0, task.offset, task.config.name);
            task.code->setup(context);
        }
        events.push(task.offset, EventKind::RELEASE, i, 0);
    }
}

void StackSimulation::Impl::handle(const Event &event)
{
    (this->*HANDLERS[static_cast<uint_t>(event.kind)])(event);
}

void StackSimulation::Impl::release(const Event &event)
{
    const uint_t index = event.index;
    const uint_t job = event.value;
    auto &task = task_at(index);
    auto &thread = thread_at(task.thread);
    const Time execution = to_time(task.config.execution->draw(generator));
    const bool asleep = thread.jobs.empty();
    thread.jobs.push_back({index, job, now, execution});
    ++task.stats.n_released;
    record(TraceEventType::RELEASE, task, job);

    events.push(now + task.deadline, EventKind::DEADLINE, index, job);
    events.push(task.offset + static_cast<Time>(job + 1) * task.period, EventKind::RELEASE, index,
                job + 1);

    if (asleep)
    {
        wake(task.thread);
    }
}

void StackSimulation::Impl::wake(uint_t index)
{
    auto &thread = thread_at(index);
    auto &core = core_at(thread.core);
    if (!is_real_time(thread.policy))
    {
        // A thread that slept is credited at most half a latency: it may run soon, but cannot
        // bank the time it slept
        thread.virtual_runtime =
            std::max(thread.virtual_runtime, core.min_virtual_runtime - core.latency / 2);
        if (core.running && !is_real_time(thread_at(*core.running).policy))
        {
            const Time granularity = core.wakeup_granularity * NICE_0_WEIGHT / thread.weight;
            core.wakeup_preemption =
                core.wakeup_preemption ||
                thread_at(*core.running).virtual_runtime - thread.virtual_runtime > granularity;
        }
    }
    make_ready(index, false);
}

void StackSimulation::Impl::make_ready(uint_t index, bool preempted)
{
    auto &thread = thread_at(index);
    auto &core = core_at(thread.core);
    if (!is_real_time(thread.policy))
    {
        core.normal_ready.insert({thread.virtual_runtime, index});
        return;
    }
    // A real-time thread preempted goes in front of the threads of its priority; one that wakes,
    // behind them
    auto &equals = core.ready[thread.priority];
    if (preempted)
    {
        equals.push_front(index);
    }
    else
    {
        equals.push_back(index);
    }
}

void StackSimulation::Impl::check_deadline(const Event &event)
{
    // A task's jobs finish in the order they were released
    auto &task = task_at(event.index);
    if (event.value >= task.stats.n_finished)
    {
        ++task.stats.n_deadline_misses;
        record(TraceEventType::DEADLINE_MISS, task, event.value);
    }
}

void StackSimulation::Impl::finish(const Event &event)
{
    auto &core = core_at(event.index);
    if (event.value != core.dispatch)
    {
        return; // the job was preempted before this time
    }
    const uint_t running = *core.running;
    auto &thread = thread_at(running);
    const auto job = thread.jobs.front();
    thread.jobs.pop_front();
    auto &task = task_at(job.task);
    ++task.stats.n_finished;
    task.stats.response_times.push_back(to_seconds(now - job.release));
    record(TraceEventType::FINISH, task, job.number);

    if (!thread.jobs.empty())
    {
        // The next job is already released: the thread goes on with it, in what is left of its
        // slice
        run_on(event.index, running);
        return;
    }
    // The thread sleeps until a job is released
    thread.slice_left = core.round_robin_slice;
    core.running.reset();
    ++core.dispatch;
}

void StackSimulation::Impl::end_slice(const Event &event)
{
    auto &core = core_at(event.index);
    if (event.value != core.dispatch)
    {
        return; // the thread was preempted before this time
    }
    const uint_t running = *core.running;
    auto &thread = thread_at(running);
    const auto &job = thread.jobs.front();

    bool gives_way = false;
    if (is_real_time(thread.policy))
    {
        // ROUND_ROBIN: behind the threads of its priority, if there are any
        thread.slice_left = core.round_robin_slice;
        gives_way = !core.ready[thread.priority].empty();
    }
    else
    {
        // NORMAL: to a thread that has had less of its share
        gives_way =
            !core.normal_ready.empty() && core.normal_ready.begin()->first < thread.virtual_runtime;
        thread.slice_left = normal_slice(core, thread);
    }
    if (!gives_way)
    {
        run_on(event.index, running);
        return;
    }
    record(TraceEventType::PREEMPT, task_at(job.task), job.number);
    core.running.reset();
    ++core.dispatch;
    make_ready(running, false);
}

Time StackSimulation::Impl::normal_slice(const Core &core, const Thread &thread) const
{
    // The latency shared among the ready NORMAL threads by weight; with more threads than fit in
    // it at the minimum granularity, a longer period
    Time total_weight = thread.weight;
    for (const auto &[virtual_runtime, index] : core.normal_ready)
    {
        total_weight += thread_at(index).weight;
    }
    const auto n_threads = static_cast<Time>(core.normal_ready.size() + 1);
    const Time period = std::max(core.latency, n_threads * core.min_granularity);
    return std::max(core.min_granularity, period * thread.weight / total_weight);
}

bool StackSimulation::Impl::should_preempt(Core &core) const
{
    const auto &running = thread_at(*core.running);
    const bool wakeup_preemption = core.wakeup_preemption;
    core.wakeup_preemption = false;
    if (!core.ready.empty())
    {
        // A real-time thread is ready: it preempts a NORMAL thread, or one of lower priority
        return !is_real_time(running.policy) || core.ready.begin()->first > running.priority;
    }
    return !is_real_time(running.policy) && wakeup_preemption && !core.normal_ready.empty() &&
           core.normal_ready.begin()->first < running.virtual_runtime;
}

void StackSimulation::Impl::dispatch(uint_t index)
{
    auto &core = core_at(index);
    while (!core.ready.empty() && core.ready.begin()->second.empty())
    {
        core.ready.erase(core.ready.begin());
    }
    if (core.running)
    {
        if (!should_preempt(core))
        {
            return;
        }
        const uint_t running = *core.running;
        const auto &job = thread_at(running).jobs.front();
        record(TraceEventType::PREEMPT, task_at(job.task), job.number);
        core.running.reset();
        make_ready(running, true);
    }

    // Real-time threads first, then the NORMAL thread that has had least of its share
    uint_t next = 0;
    if (!core.ready.empty())
    {
        auto &queue = core.ready.begin()->second;
        next = queue.front();
        queue.pop_front();
    }
    else if (!core.normal_ready.empty())
    {
        next = core.normal_ready.begin()->second;
        core.normal_ready.erase(core.normal_ready.begin());
        thread_at(next).slice_left = normal_slice(core, thread_at(next));
    }
    else
    {
        return;
    }
    run_on(index, next);
}

void StackSimulation::Impl::run_on(uint_t index, uint_t thread_index)
{
    auto &core = core_at(index);
    auto &thread = thread_at(thread_index);
    auto &job = thread.jobs.front();
    auto &task = task_at(job.task);

    core.running = thread_index;
    core.segment_start = now;
    ++core.dispatch;
    if (core.last_ran != thread_index)
    {
        ++core.stats.n_context_switches;
        core.last_ran = thread_index;
    }

    if (!job.started)
    {
        job.started = true;
        task.stats.start_delays.push_back(to_seconds(now - job.release));
        record(TraceEventType::START, task, job.number);
        if (task.code)
        {
            Context context(now, job.number, job.release, task.config.name);
            task.code->run(context);
        }
    }
    else
    {
        record(TraceEventType::RESUME, task, job.number);
    }

    events.push(now + job.remaining, EventKind::FINISH, index, core.dispatch);
    if (thread.policy != SchedulingPolicy::FIFO && thread.slice_left < job.remaining)
    {
        events.push(now + std::max<Time>(thread.slice_left, 0), EventKind::SLICE_END, index,
                    core.dispatch);
    }
}

void StackSimulation::Impl::count_time(Core &core)
{
    if (core.running)
    {
        auto &thread = thread_at(*core.running);
        const Time elapsed = now - core.segment_start;
        thread.jobs.front().remaining -= elapsed;
        thread.slice_left -= elapsed;
        if (!is_real_time(thread.policy))
        {
            thread.virtual_runtime += elapsed * NICE_0_WEIGHT / thread.weight;
        }
        task_at(thread.jobs.front().task).stats.cpu_time += to_seconds(elapsed);
        core.stats.busy_time += to_seconds(elapsed);
        core.segment_start = now;
    }

    // The least virtual runtime of the NORMAL threads, running or ready, which never goes back
    std::optional<Time> least;
    if (core.running && !is_real_time(thread_at(*core.running).policy))
    {
        least = thread_at(*core.running).virtual_runtime;
    }
    if (!core.normal_ready.empty())
    {
        const Time leftmost = core.normal_ready.begin()->first;
        least = least ? std::min(*least, leftmost) : leftmost;
    }
    if (least)
    {
        core.min_virtual_runtime = std::max(core.min_virtual_runtime, *least);
    }
}

StackSimulation::StackSimulation(const StackSimulationOptions &options)
    : impl_(std::make_unique<Impl>(options))
{
}

StackSimulation::~StackSimulation() = default;

StackSimulation::StackSimulation(StackSimulation &&) noexcept = default;

StackSimulation &StackSimulation::operator=(StackSimulation &&) noexcept = default;

void StackSimulation::add_core(const CoreConfig &config)
{
    impl_->check_not_started();
    check_core(config, impl_->cores);
    impl_->cores.emplace_back(config);
}

void StackSimulation::add_process(const ProcessConfig &config)
{
    impl_->check_not_started();
    const uint_t core = check_process(config, impl_->cores, impl_->processes);
    impl_->processes.emplace_back(config, core);
    if (config.executor == Executor::SINGLE_THREADED)
    {
        auto &process = impl_->processes.back();
        process.thread = impl_->threads.size();
        impl_->threads.emplace_back(process, impl_->processes.size() - 1, config.priority,
                                    impl_->core_at(core).round_robin_slice);
    }
}

void StackSimulation::add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code)
{
    impl_->check_not_started();
    const uint_t process_index = check_task(config, impl_->processes, impl_->tasks);
    const auto &process = impl_->process_at(process_index);
    uint_t thread = 0;
    if (process.thread)
    {
        thread = *process.thread;
    }
    else
    {
        thread = impl_->threads.size();
        impl_->threads.emplace_back(process, process_index,
                                    config.priority != 0 ? config.priority
                                                         : process.config.priority,
                                    impl_->core_at(process.core).round_robin_slice);
    }
    impl_->tasks.emplace_back(config, std::move(code), process_index, thread,
                              impl_->core_at(process.core).config.name);
}

void StackSimulation::run_until(real_t t)
{
    const Time end = to_time(t);
    if (end < impl_->now)
    {
        throw std::invalid_argument("StackSimulation: cannot run back in time");
    }
    if (!impl_->started)
    {
        impl_->start();
    }

    auto &events = impl_->events;
    while (!events.empty() && events.next_time() <= end)
    {
        impl_->now = events.next_time();
        for (auto &core : impl_->cores)
        {
            impl_->count_time(core);
        }
        while (!events.empty() && events.next_time() == impl_->now)
        {
            impl_->handle(events.pop());
        }
        for (uint_t i = 0; i < impl_->cores.size(); ++i)
        {
            impl_->dispatch(i);
        }
    }

    impl_->now = end;
    for (auto &core : impl_->cores)
    {
        impl_->count_time(core);
    }
}

StackReport StackSimulation::run(real_t duration)
{
    run_until(now() + duration);
    return report();
}

real_t StackSimulation::now() const noexcept { return to_seconds(impl_->now); }

StackReport StackSimulation::report() const
{
    StackReport report;
    report.duration = now();
    report.trace = impl_->trace;
    for (const auto &task : impl_->tasks)
    {
        report.tasks.push_back(task.stats);
    }
    for (const auto &core : impl_->cores)
    {
        report.cores.push_back(core.stats);
    }
    return report;
}

} // namespace runtime
} // namespace bitsim
