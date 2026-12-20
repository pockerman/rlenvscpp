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
#include <typeindex>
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
    DELIVER,
    DEADLINE,
    RELEASE
};

constexpr uint_t N_EVENT_KINDS = 5;

struct Event
{
    Time time;
    EventKind kind;
    // the order events were queued in, so that equal times are always handled in the same order
    uint_t sequence;
    // the core of a FINISH or SLICE_END, the delivery of a DELIVER, the task of a DEADLINE or
    // RELEASE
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

// A process's clock: c(t) = offset + rate t, plus noise on each reading
struct Clock
{
    explicit Clock(const ClockConfig &config)
        : offset(config.offset), rate(1.0 + 1.0e-6 * config.drift_ppm), jitter(config.jitter)
    {
    }

    // What the clock shows at the true time t, without noise
    real_t at(Time t) const { return offset + rate * to_seconds(t); }

    // A reading of the clock at the true time t, with its noise
    real_t read(Time t, ExecutionTimeBase::generator_type &generator) const
    {
        return jitter > 0.0 ? at(t) + std::normal_distribution<real_t>(0.0, jitter)(generator)
                            : at(t);
    }

    // The true time at which the clock shows c
    Time when(real_t c) const { return to_time((c - offset) / rate); }

    real_t offset;
    real_t rate;
    real_t jitter;
};

// A message as the simulation keeps it, whatever its type
struct Stored
{
    std::shared_ptr<const void> data;
    real_t stamp;
    Time origin;
    uint_t sequence;
};

// What a job publishes, held until it finishes
struct Held
{
    uint_t publisher;
    std::shared_ptr<const void> data;
    real_t stamp;
    Time origin;
};

struct Job
{
    uint_t task;
    uint_t number;
    Time release;
    Time remaining;
    bool started{false};
    // the oldest origin of the messages the job read
    std::optional<Time> read_origin;
    std::vector<Held> held;
};

struct Topic
{
    explicit Topic(const TopicConfig &config, bool configured)
        : config(config), configured(configured),
          same_process(to_time(config.same_process_latency)),
          same_core(to_time(config.same_core_latency)),
          other_core(to_time(config.other_core_latency))
    {
        stats.name = config.name;
    }

    TopicConfig config;
    // added with add_topic(), not only used
    bool configured;
    Time same_process;
    Time same_core;
    Time other_core;
    std::optional<std::type_index> type;
    std::vector<uint_t> subscriptions;
    TopicStats stats;
};

// A task's subscription to a topic, and the messages it has queued
struct Subscriber
{
    uint_t task;
    uint_t topic;
    // whether a message releases a job of the task
    bool trigger{false};
    std::deque<Stored> queue;
};

struct PublisherSlot
{
    uint_t task;
    uint_t topic;
};

// A message on its way to a subscriber
struct Delivery
{
    uint_t subscription;
    Stored message;
    Time published;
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
    Process(const ProcessConfig &config, uint_t core)
        : config(config), core(core), clock(config.clock)
    {
    }

    ProcessConfig config;
    uint_t core;
    Clock clock;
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
          periodic(config.period > 0.0),
          deadline(config.deadline == 0.0 ? to_time(config.period) : to_time(config.deadline))
    {
        stats.name = config.name;
        stats.process = config.process;
        stats.core = core;
    }

    TaskConfig config;
    std::shared_ptr<TaskBase> code;
    uint_t process;
    uint_t thread;
    bool periodic;
    // from a job's release; 0 for none
    Time deadline;
    TaskStats stats;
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
    if (!(config.clock.drift_ppm > -1.0e6) || !(config.clock.jitter >= 0.0))
    {
        fail("has a clock that does not move forward, or a negative jitter");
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
    const bool periodic = to_time(config.period) > 0;
    if (periodic == !config.triggers.empty())
    {
        fail("needs either a positive period or triggers");
    }
    if (to_time(config.period) < 0)
    {
        fail("has a negative period");
    }
    for (const auto &trigger : config.triggers)
    {
        if (trigger.empty())
        {
            fail("has a trigger with no name");
        }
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

void check_topic(const TopicConfig &config)
{
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackSimulation: topic " + config.name + " " + what); };

    if (config.name.empty())
    {
        throw std::invalid_argument("StackSimulation: a topic needs a name");
    }
    if (config.depth == 0)
    {
        fail("needs a depth of at least 1");
    }
    if (!(config.same_process_latency >= 0.0) || !(config.same_core_latency >= 0.0) ||
        !(config.other_core_latency >= 0.0))
    {
        fail("has a negative latency");
    }
    if (!(config.loss >= 0.0) || !(config.loss < 1.0))
    {
        fail("has a loss outside [0, 1)");
    }
}

} // namespace

struct StackSimulation::Impl
{
    explicit Impl(const StackSimulationOptions &options) : options(options), generator(options.seed)
    {
    }

    class Context;

    void check_not_started() const;
    void start();
    void handle(const Event &event);
    void release(const Event &event);
    void release_job(uint_t task);
    void push_periodic_release(uint_t task, uint_t period);
    void check_deadline(const Event &event);
    void finish(const Event &event);
    void publish(const Task &task, uint_t job, const Held &held);
    void deliver(const Event &event);
    uint_t topic_named(const std::string &name);
    uint_t subscribe(uint_t task, const std::string &topic, std::optional<std::type_index> type);
    uint_t advertise(uint_t task, const std::string &topic, std::type_index type);
    void set_type(Topic &topic, std::type_index type);
    Time latency(const Topic &topic, uint_t from, uint_t to) const;
    void end_slice(const Event &event);
    void wake(uint_t thread);
    void make_ready(uint_t thread, bool preempted);
    bool should_preempt(Core &core) const;
    void dispatch(uint_t core);
    Time normal_slice(const Core &core, const Thread &thread) const;
    void run_on(uint_t core, uint_t thread);
    void count_time(Core &core);
    void record(TraceEventType type, const Task &task, uint_t job, const std::string &topic = {});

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
    const Task &task_at(uint_t index) const
    {
        assert(index < tasks.size());
        return tasks[index];
    }
    Topic &topic_at(uint_t index)
    {
        assert(index < topics.size());
        return topics[index];
    }
    Subscriber &subscription_at(uint_t index)
    {
        assert(index < subscriptions.size());
        return subscriptions[index];
    }
    PublisherSlot &publisher_at(uint_t index)
    {
        assert(index < publishers.size());
        return publishers[index];
    }

    // The handlers of the events, in the order of EventKind
    static constexpr std::array<void (Impl::*)(const Event &), N_EVENT_KINDS> HANDLERS{
        &Impl::finish, &Impl::end_slice, &Impl::deliver, &Impl::check_deadline, &Impl::release};

    StackSimulationOptions options;
    ExecutionTimeBase::generator_type generator;
    std::vector<Core> cores;
    std::vector<Process> processes;
    std::vector<Thread> threads;
    std::vector<Task> tasks;
    std::vector<Topic> topics;
    std::vector<Subscriber> subscriptions;
    std::vector<PublisherSlot> publishers;
    // the messages on their way, by delivery
    std::map<uint_t, Delivery> deliveries;
    uint_t n_deliveries{0};
    EventQueue events;
    Time now{0};
    bool started{false};
    std::vector<TraceEvent> trace;
};

void StackSimulation::Impl::check_not_started() const
{
    if (started)
    {
        throw std::logic_error("StackSimulation: cores, processes, topics and tasks are added "
                               "before it starts");
    }
}

// What a task's code sees: its process's clock, its job, and its topics. In setup() it may
// subscribe and advertise; in run() read and publish
class StackSimulation::Impl::Context final : public TaskContextBase
{
  public:
    // For setup()
    Context(Impl &sim, uint_t task) : sim_(sim), task_(task), job_(nullptr)
    {
        const auto &clock = sim_.process_at(sim_.task_at(task_).process).clock;
        now_ = clock.at(sim_.now);
        release_ = now_;
    }

    // For run(), at the start of the job
    Context(Impl &sim, uint_t task, Job &job) : sim_(sim), task_(task), job_(&job)
    {
        const auto &clock = sim_.process_at(sim_.task_at(task_).process).clock;
        now_ = clock.read(sim_.now, sim_.generator);
        release_ = clock.at(job.release);
    }

    real_t now() const override { return now_; }
    uint_t job() const override { return job_ ? job_->number : 0; }
    real_t release_time() const override { return release_; }
    const std::string &task_name() const override { return sim_.task_at(task_).config.name; }

  protected:
    uint_t subscribe_(const std::string &topic, std::type_index type) override
    {
        in_setup_("subscribe to " + topic);
        return sim_.subscribe(task_, topic, type);
    }

    uint_t advertise_(const std::string &topic, std::type_index type) override
    {
        in_setup_("advertise " + topic);
        return sim_.advertise(task_, topic, type);
    }

    std::vector<RawMessage> take_(uint_t subscription) override
    {
        auto &queue = own_subscription_(subscription).queue;
        std::vector<RawMessage> messages;
        for (auto &message : queue)
        {
            messages.push_back(read_(subscription, message));
        }
        queue.clear();
        return messages;
    }

    std::optional<RawMessage> latest_(uint_t subscription) override
    {
        auto &queue = own_subscription_(subscription).queue;
        if (queue.empty())
        {
            return std::nullopt;
        }
        while (queue.size() > 1)
        {
            queue.pop_front();
        }
        return read_(subscription, queue.back());
    }

    void publish_(uint_t publisher, std::shared_ptr<const void> data) override
    {
        in_run_("publish");
        if (publisher >= sim_.publishers.size() || sim_.publisher_at(publisher).task != task_)
        {
            throw std::invalid_argument("StackSimulation: task " + task_name() +
                                        " publishes with a publisher that is not its own");
        }
        // The outputs come from the oldest input read so far; with none, from this job
        const Time origin = job_->read_origin ? *job_->read_origin : sim_.now;
        job_->held.push_back({publisher, std::move(data), now_, origin});
    }

  private:
    void in_setup_(const std::string &what) const
    {
        if (job_)
        {
            throw std::logic_error("StackSimulation: task " + task_name() + " can " + what +
                                   " only in setup()");
        }
    }

    void in_run_(const std::string &what) const
    {
        if (!job_)
        {
            throw std::logic_error("StackSimulation: task " + task_name() + " can " + what +
                                   " only in run()");
        }
    }

    Subscriber &own_subscription_(uint_t subscription)
    {
        in_run_("read messages");
        if (subscription >= sim_.subscriptions.size() ||
            sim_.subscription_at(subscription).task != task_)
        {
            throw std::invalid_argument("StackSimulation: task " + task_name() +
                                        " reads a subscription that is not its own");
        }
        return sim_.subscription_at(subscription);
    }

    // A message read: its age is counted, and its origin passes to what the job publishes
    RawMessage read_(uint_t subscription, const Stored &message)
    {
        auto &stats = sim_.topic_at(sim_.subscription_at(subscription).topic).stats;
        const real_t age = to_seconds(sim_.now - message.origin);
        stats.ages.push_back(age);
        sim_.task_at(task_).stats.input_ages[stats.name].push_back(age);
        job_->read_origin =
            job_->read_origin ? std::min(*job_->read_origin, message.origin) : message.origin;
        return {message.data, message.stamp, to_seconds(message.origin), message.sequence};
    }

    Impl &sim_;
    uint_t task_;
    Job *job_;
    real_t now_{0.0};
    real_t release_{0.0};
};

void StackSimulation::Impl::record(TraceEventType type, const Task &task, uint_t job,
                                   const std::string &topic)
{
    if (options.trace)
    {
        trace.push_back({to_seconds(now), type, task.config.name, job, task.config.process,
                         core_at(thread_at(task.thread).core).config.name, topic});
    }
}

void StackSimulation::Impl::start()
{
    started = true;
    for (uint_t i = 0; i < tasks.size(); ++i)
    {
        if (task_at(i).code)
        {
            Context context(*this, i);
            task_at(i).code->setup(context);
        }
    }
    for (uint_t i = 0; i < tasks.size(); ++i)
    {
        const auto &task = task_at(i);
        if (!task.periodic)
        {
            continue;
        }
        // The first release the process's clock reaches at or after the true time 0
        const auto &clock = process_at(task.process).clock;
        const real_t first = std::ceil((clock.at(0) - task.config.offset) / task.config.period);
        push_periodic_release(i, static_cast<uint_t>(std::max(first, 0.0)));
    }
}

// The release of period k, when the process's clock reads offset + k period
void StackSimulation::Impl::push_periodic_release(uint_t index, uint_t k)
{
    const auto &task = task_at(index);
    const auto &clock = process_at(task.process).clock;
    const Time time = clock.when(task.config.offset + static_cast<real_t>(k) * task.config.period);
    events.push(std::max<Time>(time, now), EventKind::RELEASE, index, k);
}

void StackSimulation::Impl::handle(const Event &event)
{
    (this->*HANDLERS[static_cast<uint_t>(event.kind)])(event);
}

void StackSimulation::Impl::release(const Event &event)
{
    release_job(event.index);
    push_periodic_release(event.index, event.value + 1);
}

// Jobs are numbered as they are released: 0, 1, 2, ...
void StackSimulation::Impl::release_job(uint_t index)
{
    auto &task = task_at(index);
    auto &thread = thread_at(task.thread);
    const uint_t job = task.stats.n_released;
    const Time execution = to_time(task.config.execution->draw(generator));
    const bool asleep = thread.jobs.empty();
    Job released{index, job, now, execution};
    thread.jobs.push_back(std::move(released));
    ++task.stats.n_released;
    record(TraceEventType::RELEASE, task, job);

    if (task.deadline > 0)
    {
        events.push(now + task.deadline, EventKind::DEADLINE, index, job);
    }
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
    // What the job published leaves now
    for (const auto &held : job.held)
    {
        publish(task, job.number, held);
    }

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

void StackSimulation::Impl::publish(const Task &task, uint_t job, const Held &held)
{
    auto &topic = topic_at(publisher_at(held.publisher).topic);
    const Stored message{held.data, held.stamp, held.origin, topic.stats.n_published++};
    record(TraceEventType::PUBLISH, task, job, topic.config.name);

    const uint_t publisher_task = publisher_at(held.publisher).task;
    for (const uint_t index : topic.subscriptions)
    {
        const auto &subscription = subscription_at(index);
        if (topic.config.loss > 0.0 &&
            std::uniform_real_distribution<real_t>(0.0, 1.0)(generator) < topic.config.loss)
        {
            ++topic.stats.n_lost;
            record(TraceEventType::LOSS, task_at(subscription.task), message.sequence,
                   topic.config.name);
            continue;
        }
        const uint_t delivery = n_deliveries++;
        deliveries.emplace(delivery, Delivery{index, message, now});
        events.push(now + latency(topic, publisher_task, subscription.task), EventKind::DELIVER,
                    delivery, 0);
    }
}

// The time from one task to another, by where their processes are
Time StackSimulation::Impl::latency(const Topic &topic, uint_t from, uint_t to) const
{
    const auto &sender = task_at(from);
    const auto &receiver = task_at(to);
    if (sender.process == receiver.process)
    {
        return topic.same_process;
    }
    if (thread_at(sender.thread).core == thread_at(receiver.thread).core)
    {
        return topic.same_core;
    }
    return topic.other_core;
}

void StackSimulation::Impl::deliver(const Event &event)
{
    const auto found = deliveries.find(event.index);
    assert(found != deliveries.end());
    const Delivery delivery = found->second;
    deliveries.erase(found);

    auto &subscription = subscription_at(delivery.subscription);
    auto &topic = topic_at(subscription.topic);
    const auto &task = task_at(subscription.task);
    if (subscription.queue.size() >= topic.config.depth)
    {
        ++topic.stats.n_dropped;
        record(TraceEventType::DROP, task, subscription.queue.front().sequence, topic.config.name);
        subscription.queue.pop_front();
    }
    subscription.queue.push_back(delivery.message);
    ++topic.stats.n_delivered;
    topic.stats.latencies.push_back(to_seconds(now - delivery.published));
    record(TraceEventType::DELIVER, task, delivery.message.sequence, topic.config.name);

    if (subscription.trigger)
    {
        release_job(subscription.task);
    }
}

uint_t StackSimulation::Impl::topic_named(const std::string &name)
{
    if (const auto found = find_named(topics, name))
    {
        return *found;
    }
    TopicConfig config;
    config.name = name;
    topics.emplace_back(config, false);
    return topics.size() - 1;
}

void StackSimulation::Impl::set_type(Topic &topic, std::type_index type)
{
    if (topic.type && *topic.type != type)
    {
        throw std::invalid_argument("StackSimulation: topic " + topic.config.name +
                                    " is used with two types of message");
    }
    topic.type = type;
}

uint_t StackSimulation::Impl::subscribe(uint_t task, const std::string &name,
                                        std::optional<std::type_index> type)
{
    const uint_t topic = topic_named(name);
    if (type)
    {
        set_type(topic_at(topic), *type);
    }
    // One subscription a task and topic: a trigger's, or the one the task made already
    for (const uint_t index : topic_at(topic).subscriptions)
    {
        if (subscription_at(index).task == task)
        {
            return index;
        }
    }
    subscriptions.push_back({task, topic});
    topic_at(topic).subscriptions.push_back(subscriptions.size() - 1);
    return subscriptions.size() - 1;
}

uint_t StackSimulation::Impl::advertise(uint_t task, const std::string &name, std::type_index type)
{
    const uint_t topic = topic_named(name);
    set_type(topic_at(topic), type);
    publishers.push_back({task, topic});
    return publishers.size() - 1;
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
            Context context(*this, job.task, job);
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
    // A trigger is a subscription that releases a job; its type comes from the tasks that use it
    for (const auto &trigger : config.triggers)
    {
        impl_->subscription_at(impl_->subscribe(impl_->tasks.size() - 1, trigger, std::nullopt))
            .trigger = true;
    }
}

void StackSimulation::add_topic(const TopicConfig &config)
{
    impl_->check_not_started();
    check_topic(config);
    if (const auto found = find_named(impl_->topics, config.name))
    {
        auto &topic = impl_->topic_at(*found);
        if (topic.configured)
        {
            throw std::invalid_argument("StackSimulation: topic " + config.name +
                                        " is added twice");
        }
        // Used by a trigger already: set how it behaves
        Topic configured(config, true);
        configured.subscriptions = topic.subscriptions;
        topic = configured;
        return;
    }
    impl_->topics.emplace_back(config, true);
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
    for (const auto &topic : impl_->topics)
    {
        report.topics.push_back(topic.stats);
    }
    return report;
}

} // namespace runtime
} // namespace bitsim
