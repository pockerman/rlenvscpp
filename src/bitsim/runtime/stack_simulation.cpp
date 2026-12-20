#include "bitsim/runtime/stack_simulation.h"

#include <array>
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

struct Job
{
    uint_t number;
    Time release;
    Time remaining;
    bool started{false};
};

struct Core
{
    explicit Core(const CoreConfig &config)
        : config(config), slice(to_time(config.round_robin_slice))
    {
        stats.name = config.name;
    }

    CoreConfig config;
    Time slice;
    // the ready threads that do not run, by priority, the highest first
    std::map<int_t, std::deque<uint_t>, std::greater<int_t>> ready;
    std::optional<uint_t> running;
    // when the running thread got the core, or when its time on it was last counted
    Time segment_start{0};
    // counts the core's dispatches; a FINISH or SLICE_END of an older one is out of date
    uint_t dispatch{0};
    std::optional<uint_t> last_ran;
    CoreStats stats;
};

// A task, and the thread it runs on
struct Thread
{
    Thread(const TaskConfig &config, std::shared_ptr<TaskBase> code, uint_t core, Time slice)
        : config(config), code(std::move(code)), core(core), period(to_time(config.period)),
          offset(to_time(config.offset)),
          deadline(config.deadline == 0.0 ? period : to_time(config.deadline)), slice_left(slice)
    {
        stats.name = config.name;
        stats.core = config.core;
    }

    TaskConfig config;
    std::shared_ptr<TaskBase> code;
    uint_t core;
    Time period;
    Time offset;
    Time deadline;
    // the jobs released and not finished, the oldest first; empty while the thread sleeps
    std::deque<Job> jobs;
    // what is left of a ROUND_ROBIN thread's slice
    Time slice_left;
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

void check_core(const CoreConfig &config, const std::vector<Core> &cores)
{
    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a core needs a name");
    }
    for (const auto &core : cores)
    {
        if (core.config.name == config.name)
        {
            throw std::invalid_argument("StackSimulation: two cores named " + config.name);
        }
    }
    if (to_time(config.round_robin_slice) <= 0)
    {
        throw std::invalid_argument("StackSimulation: the round-robin slice of core " +
                                    config.name + " must be positive");
    }
}

// Checks a task, and returns the index of its core
uint_t check_task(const TaskConfig &config, const std::vector<Core> &cores,
                  const std::vector<Thread> &threads)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackSimulation: task " + config.name + " " + what); };

    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a task needs a name");
    }
    for (const auto &thread : threads)
    {
        if (thread.config.name == config.name)
        {
            fail("is there twice");
        }
    }
    if (to_time(config.period) <= 0)
    {
        fail("needs a positive period");
    }
    if (to_time(config.offset) < 0 || to_time(config.deadline) < 0)
    {
        fail("has a negative offset or deadline");
    }
    if (config.priority < MIN_PRIORITY || config.priority > MAX_PRIORITY)
    {
        fail("has a priority that is not from 1 to 99");
    }
    if (!config.execution)
    {
        fail("has no execution time model");
    }
    for (uint_t i = 0; i < cores.size(); ++i)
    {
        if (cores[i].config.name == config.core)
        {
            return i;
        }
    }
    fail("is on core " + config.core + ", which the simulation does not have");
    return 0;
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
    void dispatch(uint_t core);
    void run_on(uint_t core, uint_t thread);
    void count_time(Core &core);
    void record(TraceEventType type, const Thread &thread, uint_t job);

    // The handlers of the events, in the order of EventKind
    static constexpr std::array<void (Impl::*)(const Event &), N_EVENT_KINDS> HANDLERS{
        &Impl::finish, &Impl::end_slice, &Impl::check_deadline, &Impl::release};

    StackSimulationOptions options;
    ExecutionTimeBase::generator_type generator;
    std::vector<Core> cores;
    std::vector<Thread> threads;
    EventQueue events;
    Time now{0};
    bool started{false};
    std::vector<TraceEvent> trace;
};

void StackSimulation::Impl::check_not_started() const
{
    if (started)
    {
        throw std::logic_error("StackSimulation: cores and tasks are added before it starts");
    }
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
    for (uint_t i = 0; i < threads.size(); ++i)
    {
        auto &thread = threads[i];
        if (thread.code)
        {
            Context context(now, 0, thread.offset, thread.config.name);
            thread.code->setup(context);
        }
        events.push(thread.offset, EventKind::RELEASE, i, 0);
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
    auto &thread = threads[index];
    const Time execution = to_time(thread.config.execution->draw(generator));
    const bool asleep = thread.jobs.empty();
    thread.jobs.push_back({job, now, execution});
    ++thread.stats.n_released;
    record(TraceEventType::RELEASE, thread, job);

    events.push(now + thread.deadline, EventKind::DEADLINE, index, job);
    events.push(thread.offset + static_cast<Time>(job + 1) * thread.period, EventKind::RELEASE,
                index, job + 1);

    // A sleeping thread wakes up behind the ready threads of its priority
    if (asleep)
    {
        cores[thread.core].ready[thread.config.priority].push_back(index);
    }
}

void StackSimulation::Impl::check_deadline(const Event &event)
{
    // A task's jobs finish in the order they were released
    auto &thread = threads[event.index];
    if (event.value >= thread.stats.n_finished)
    {
        ++thread.stats.n_deadline_misses;
        record(TraceEventType::DEADLINE_MISS, thread, event.value);
    }
}

void StackSimulation::Impl::finish(const Event &event)
{
    auto &core = cores[event.index];
    if (event.value != core.dispatch)
    {
        return; // the job was preempted before this time
    }
    auto &thread = threads[*core.running];
    const auto job = thread.jobs.front();
    thread.jobs.pop_front();
    ++thread.stats.n_finished;
    thread.stats.response_times.push_back(to_seconds(now - job.release));
    record(TraceEventType::FINISH, thread, job.number);

    if (!thread.jobs.empty())
    {
        // The next job is already released: the thread goes on with it
        run_on(event.index, *core.running);
        return;
    }
    // The thread sleeps until its next release
    thread.slice_left = core.slice;
    core.running.reset();
    ++core.dispatch;
}

void StackSimulation::Impl::end_slice(const Event &event)
{
    auto &core = cores[event.index];
    if (event.value != core.dispatch)
    {
        return; // the thread was preempted before this time
    }
    const uint_t running = *core.running;
    auto &thread = threads[running];
    thread.slice_left = core.slice;
    auto &equals = core.ready[thread.config.priority];
    if (equals.empty())
    {
        // No one to take turns with: a new slice
        run_on(event.index, running);
        return;
    }
    // Behind the threads of equal priority
    record(TraceEventType::PREEMPT, thread, thread.jobs.front().number);
    equals.push_back(running);
    core.running.reset();
    ++core.dispatch;
}

void StackSimulation::Impl::dispatch(uint_t index)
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
    const int_t highest = core.ready.begin()->first;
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
    const uint_t next = queue.front();
    queue.pop_front();
    run_on(index, next);
}

void StackSimulation::Impl::run_on(uint_t index, uint_t thread_index)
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

    events.push(now + job.remaining, EventKind::FINISH, index, core.dispatch);
    if (thread.config.policy == SchedulingPolicy::ROUND_ROBIN && thread.slice_left < job.remaining)
    {
        events.push(now + thread.slice_left, EventKind::SLICE_END, index, core.dispatch);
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

void StackSimulation::add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code)
{
    impl_->check_not_started();
    const uint_t core = check_task(config, impl_->cores, impl_->threads);
    impl_->threads.emplace_back(config, std::move(code), core, impl_->cores[core].slice);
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
