#include "bitsim/runtime/stack_simulation.h"

#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <optional>
#include <queue>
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
enum class EventKind
{
    FINISH,
    SLICE_END,
    DEADLINE,
    RELEASE
};

struct Event
{
    Time time;
    EventKind kind;
    // the order events were queued in, so that equal times are always handled in the same order
    uint_t sequence;
    // the core of a FINISH or SLICE_END, the task of a DEADLINE or RELEASE
    std::size_t index;
    // the core's dispatch of a FINISH or SLICE_END, the job of a DEADLINE or RELEASE
    uint_t value;

    bool operator>(const Event &other) const
    {
        return std::tie(time, kind, sequence) > std::tie(other.time, other.kind, other.sequence);
    }
};

struct Job
{
    uint_t number;
    Time release;
    Time remaining;
    bool started{false};
};

// A task, and the thread it runs on
struct Thread
{
    TaskConfig config;
    std::shared_ptr<TaskBase> code;
    std::size_t core;
    Time period;
    Time offset;
    Time deadline;
    // the jobs released and not finished, the oldest first; empty while the thread sleeps
    std::deque<Job> jobs;
    // what is left of a ROUND_ROBIN thread's slice
    Time slice_left;
    TaskStats stats;
};

struct Core
{
    CoreConfig config;
    Time slice;
    // the ready threads that do not run, by priority, the highest first
    std::map<int, std::deque<std::size_t>, std::greater<int>> ready;
    std::optional<std::size_t> running;
    // when the running thread got the core, or when its time on it was last counted
    Time segment_start{0};
    // counts the core's dispatches; a FINISH or SLICE_END of an older one is out of date
    uint_t dispatch{0};
    std::optional<std::size_t> last_ran;
    CoreStats stats;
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

} // namespace

struct StackSimulation::Impl
{
    explicit Impl(const Options &options) : options(options), generator(options.seed) {}

    void start();
    void handle(const Event &event);
    void release(std::size_t task, uint_t job);
    void check_deadline(std::size_t task, uint_t job);
    void finish(std::size_t core);
    void end_slice(std::size_t core);
    void dispatch(std::size_t core);
    void run_on(std::size_t core, std::size_t thread);
    void count_time(Core &core);
    void push(Time time, EventKind kind, std::size_t index, uint_t value);
    void record(TraceEventType type, const Thread &thread, uint_t job);

    Options options;
    ExecutionTime::generator_type generator;
    std::vector<Core> cores;
    std::vector<Thread> threads;
    std::priority_queue<Event, std::vector<Event>, std::greater<Event>> events;
    uint_t n_queued{0};
    Time now{0};
    bool started{false};
    std::vector<TraceEvent> trace;
};

void StackSimulation::Impl::push(Time time, EventKind kind, std::size_t index, uint_t value)
{
    events.push({time, kind, n_queued++, index, value});
}

void StackSimulation::Impl::record(TraceEventType type, const Thread &thread, uint_t job)
{
    if (options.trace)
    {
        trace.push_back(
            {to_seconds(now), type, thread.config.name, job, cores[thread.core].config.name});
    }
}

void StackSimulation::Impl::start()
{
    started = true;
    for (std::size_t i = 0; i < threads.size(); ++i)
    {
        auto &thread = threads[i];
        if (thread.code)
        {
            Context context(now, 0, thread.offset, thread.config.name);
            thread.code->setup(context);
        }
        push(thread.offset, EventKind::RELEASE, i, 0);
    }
}

void StackSimulation::Impl::handle(const Event &event)
{
    switch (event.kind)
    {
    case EventKind::FINISH:
        if (event.value == cores[event.index].dispatch)
        {
            finish(event.index);
        }
        break;
    case EventKind::SLICE_END:
        if (event.value == cores[event.index].dispatch)
        {
            end_slice(event.index);
        }
        break;
    case EventKind::DEADLINE:
        check_deadline(event.index, event.value);
        break;
    case EventKind::RELEASE:
    default:
        release(event.index, event.value);
        break;
    }
}

void StackSimulation::Impl::release(std::size_t index, uint_t job)
{
    auto &thread = threads[index];
    const Time execution = to_time(thread.config.execution.draw(generator));
    const bool asleep = thread.jobs.empty();
    thread.jobs.push_back({job, now, execution});
    ++thread.stats.n_released;
    record(TraceEventType::RELEASE, thread, job);

    push(now + thread.deadline, EventKind::DEADLINE, index, job);
    push(thread.offset + static_cast<Time>(job + 1) * thread.period, EventKind::RELEASE, index,
         job + 1);

    // A sleeping thread wakes up behind the ready threads of its priority
    if (asleep)
    {
        cores[thread.core].ready[thread.config.priority].push_back(index);
    }
}

void StackSimulation::Impl::check_deadline(std::size_t index, uint_t job)
{
    // A task's jobs finish in the order they were released
    auto &thread = threads[index];
    if (job >= thread.stats.n_finished)
    {
        ++thread.stats.n_deadline_misses;
        record(TraceEventType::DEADLINE_MISS, thread, job);
    }
}

void StackSimulation::Impl::finish(std::size_t index)
{
    auto &core = cores[index];
    auto &thread = threads[*core.running];
    const auto job = thread.jobs.front();
    thread.jobs.pop_front();
    ++thread.stats.n_finished;
    thread.stats.response_times.push_back(to_seconds(now - job.release));
    record(TraceEventType::FINISH, thread, job.number);

    if (!thread.jobs.empty())
    {
        // The next job is already released: the thread goes on with it
        run_on(index, *core.running);
        return;
    }
    // The thread sleeps until its next release
    thread.slice_left = core.slice;
    core.running.reset();
    ++core.dispatch;
}

void StackSimulation::Impl::end_slice(std::size_t index)
{
    auto &core = cores[index];
    const std::size_t running = *core.running;
    auto &thread = threads[running];
    thread.slice_left = core.slice;
    auto &equals = core.ready[thread.config.priority];
    if (equals.empty())
    {
        // No one to take turns with: a new slice
        run_on(index, running);
        return;
    }
    // Behind the threads of equal priority
    record(TraceEventType::PREEMPT, thread, thread.jobs.front().number);
    equals.push_back(running);
    core.running.reset();
    ++core.dispatch;
}

void StackSimulation::Impl::dispatch(std::size_t index)
{
    auto &core = cores[index];
    while (!core.ready.empty() && core.ready.begin()->second.empty())
    {
        core.ready.erase(core.ready.begin());
    }
    if (core.ready.empty())
    {
        return;
    }
    const int highest = core.ready.begin()->first;
    if (core.running)
    {
        auto &thread = threads[*core.running];
        if (highest <= thread.config.priority)
        {
            return;
        }
        // Preempted: in front of the threads of its priority
        record(TraceEventType::PREEMPT, thread, thread.jobs.front().number);
        core.ready[thread.config.priority].push_front(*core.running);
        core.running.reset();
    }
    auto &queue = core.ready.begin()->second;
    const std::size_t next = queue.front();
    queue.pop_front();
    run_on(index, next);
}

void StackSimulation::Impl::run_on(std::size_t index, std::size_t thread_index)
{
    auto &core = cores[index];
    auto &thread = threads[thread_index];
    auto &job = thread.jobs.front();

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
        thread.stats.start_delays.push_back(to_seconds(now - job.release));
        record(TraceEventType::START, thread, job.number);
        if (thread.code)
        {
            Context context(now, job.number, job.release, thread.config.name);
            thread.code->run(context);
        }
    }
    else
    {
        record(TraceEventType::RESUME, thread, job.number);
    }

    push(now + job.remaining, EventKind::FINISH, index, core.dispatch);
    if (thread.config.policy == SchedulingPolicy::ROUND_ROBIN && thread.slice_left < job.remaining)
    {
        push(now + thread.slice_left, EventKind::SLICE_END, index, core.dispatch);
    }
}

void StackSimulation::Impl::count_time(Core &core)
{
    if (!core.running)
    {
        return;
    }
    auto &thread = threads[*core.running];
    const Time elapsed = now - core.segment_start;
    thread.jobs.front().remaining -= elapsed;
    thread.slice_left -= elapsed;
    thread.stats.cpu_time += to_seconds(elapsed);
    core.stats.busy_time += to_seconds(elapsed);
    core.segment_start = now;
}

StackSimulation::StackSimulation(const Options &options) : impl_(std::make_unique<Impl>(options)) {}

StackSimulation::StackSimulation() : StackSimulation(Options{}) {}

StackSimulation::~StackSimulation() = default;

StackSimulation::StackSimulation(StackSimulation &&) noexcept = default;

StackSimulation &StackSimulation::operator=(StackSimulation &&) noexcept = default;

void StackSimulation::add_core(const CoreConfig &config)
{
    if (impl_->started)
    {
        throw std::logic_error("StackSimulation: cores are added before the simulation starts");
    }
    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a core needs a name");
    }
    for (const auto &core : impl_->cores)
    {
        if (core.config.name == config.name)
        {
            throw std::invalid_argument("StackSimulation: two cores named " + config.name);
        }
    }
    const Time slice = to_time(config.round_robin_slice);
    if (slice <= 0)
    {
        throw std::invalid_argument("StackSimulation: the round-robin slice of core " +
                                    config.name + " must be positive");
    }
    Core core;
    core.config = config;
    core.slice = slice;
    core.stats.name = config.name;
    impl_->cores.push_back(std::move(core));
}

void StackSimulation::add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code)
{
    if (impl_->started)
    {
        throw std::logic_error("StackSimulation: tasks are added before the simulation starts");
    }
    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a task needs a name");
    }
    for (const auto &thread : impl_->threads)
    {
        if (thread.config.name == config.name)
        {
            throw std::invalid_argument("StackSimulation: two tasks named " + config.name);
        }
    }
    std::optional<std::size_t> core;
    for (std::size_t i = 0; i < impl_->cores.size(); ++i)
    {
        if (impl_->cores[i].config.name == config.core)
        {
            core = i;
        }
    }
    if (!core)
    {
        throw std::invalid_argument("StackSimulation: task " + config.name + " is on core " +
                                    config.core + ", which the simulation does not have");
    }
    const Time period = to_time(config.period);
    const Time offset = to_time(config.offset);
    const Time deadline = to_time(config.deadline);
    if (period <= 0)
    {
        throw std::invalid_argument("StackSimulation: the period of task " + config.name +
                                    " must be positive");
    }
    if (offset < 0 || deadline < 0)
    {
        throw std::invalid_argument("StackSimulation: task " + config.name +
                                    " has a negative offset or deadline");
    }
    if (config.priority < MIN_PRIORITY || config.priority > MAX_PRIORITY)
    {
        throw std::invalid_argument("StackSimulation: the priority of task " + config.name +
                                    " is not from 1 to 99");
    }

    Thread thread{
        config, std::move(code),           *core, period, offset, deadline == 0 ? period : deadline,
        {},     impl_->cores[*core].slice, {}};
    thread.stats.name = config.name;
    thread.stats.core = config.core;
    impl_->threads.push_back(std::move(thread));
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
    while (!events.empty() && events.top().time <= end)
    {
        impl_->now = events.top().time;
        for (auto &core : impl_->cores)
        {
            impl_->count_time(core);
        }
        while (!events.empty() && events.top().time == impl_->now)
        {
            const Event event = events.top();
            events.pop();
            impl_->handle(event);
        }
        for (std::size_t i = 0; i < impl_->cores.size(); ++i)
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
    for (const auto &thread : impl_->threads)
    {
        report.tasks.push_back(thread.stats);
    }
    for (const auto &core : impl_->cores)
    {
        report.cores.push_back(core.stats);
    }
    return report;
}

} // namespace runtime
} // namespace bitsim
