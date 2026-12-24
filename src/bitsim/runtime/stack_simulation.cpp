#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/clock/process_clock.h"
#include "bitsim/runtime/impl/stack_checks.h"
#include "bitsim/runtime/impl/stack_events.h"
#include "bitsim/runtime/impl/stack_messages.h"
#include "bitsim/runtime/impl/stack_scheduling.h"
#include "bitsim/runtime/impl/stack_time.h"
#include "bitsim/runtime/impl/stack_topics.h"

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

using impl::Chain;
using impl::ChainMark;
using impl::check_chain;
using impl::check_core;
using impl::check_cores;
using impl::check_no_plant;
using impl::check_plant;
using impl::check_process;
using impl::check_task;
using impl::check_topic;
using impl::Core;
using impl::element;
using impl::Event;
using impl::EventKind;
using impl::EventQueue;
using impl::find_named;
using impl::is_real_time;
using impl::Job;
using impl::MessageInTransit;
using impl::N_EVENT_KINDS;
using impl::NICE_0_WEIGHT;
using impl::PendingMessage;
using impl::Process;
using impl::StoredMessage;
using impl::Task;
using impl::Thread;
using impl::Time;
using impl::to_seconds;
using impl::to_time;
using impl::Topic;
using impl::TopicPublisher;
using impl::TopicSubscriber;

} // namespace

struct StackSimulation::Impl
{
    explicit Impl(const StackSimulationOptions &options) : options(options), generator(options.seed)
    {
    }

    class Context;

    void check_not_started() const;
    void start();
    void link_chains();
    void link_chain(uint_t chain);
    bool has_publisher(uint_t topic) const;
    bool has_hop(uint_t from, uint_t to) const;
    void handle(const Event &event);
    void release(const Event &event);
    void release_job(uint_t task);
    void push_periodic_release(uint_t task, uint_t period);
    Time periodic_release(uint_t task, uint_t period) const;
    void correct_clock(uint_t process, const ClockCorrection &correction);
    void move_releases(uint_t process);
    void check_deadline(const Event &event);
    void finish(const Event &event);
    void publish(const Task &task, uint_t job, const PendingMessage &held);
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
    void advance_plant(Time t);
    void record(TraceEventType type, const Task &task, uint_t job, const std::string &topic = {});

    // The elements by index. The indices are the simulation's own, valid by construction, and
    // these run for every event: they are checked in Debug builds only
    Core &core_at(uint_t index) { return element(cores, index); }
    Process &process_at(uint_t index) { return element(processes, index); }
    const Process &process_at(uint_t index) const { return element(processes, index); }
    Thread &thread_at(uint_t index) { return element(threads, index); }
    const Thread &thread_at(uint_t index) const { return element(threads, index); }
    Task &task_at(uint_t index) { return element(tasks, index); }
    const Task &task_at(uint_t index) const { return element(tasks, index); }
    Topic &topic_at(uint_t index) { return element(topics, index); }
    const Topic &topic_at(uint_t index) const { return element(topics, index); }
    Chain &chain_at(uint_t index) { return element(chains, index); }
    TopicSubscriber &subscriber_at(uint_t index) { return element(subscribers, index); }
    TopicPublisher &publisher_at(uint_t index) { return element(publishers, index); }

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
    std::vector<TopicSubscriber> subscribers;
    std::vector<TopicPublisher> publishers;
    std::vector<Chain> chains;
    // the messages on their way, by number
    std::map<uint_t, MessageInTransit> in_transit;
    uint_t n_in_transit{0};
    EventQueue events;
    Time now{0};
    bool started{false};
    std::vector<TraceEvent> trace;
    // the robot, stepped in steps of plant_step; plant_time is how far it has been advanced
    std::shared_ptr<PlantBase> plant;
    Time plant_step{0};
    Time plant_time{0};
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
    Context(Impl &sim, uint_t task);

    // For run(), at the start of the job
    Context(Impl &sim, uint_t task, Job &job);

    real_t now() const override { return now_; }
    uint_t job() const override { return job_ ? job_->number : 0; }
    real_t release_time() const override { return release_; }
    const std::string &task_name() const override { return sim_.task_at(task_).config.name; }
    void correct_clock(const ClockCorrection &correction) override;

  protected:
    uint_t subscribe_(const std::string &topic, std::type_index type) override;
    uint_t advertise_(const std::string &topic, std::type_index type) override;
    std::vector<RawMessage> take_(uint_t subscription) override;
    std::optional<RawMessage> latest_(uint_t subscription) override;
    void publish_(uint_t publisher, std::shared_ptr<const void> data) override;

  private:
    void in_setup_(const std::string &what) const;
    void in_run_(const std::string &what) const;
    TopicSubscriber &own_subscriber_(uint_t subscription);
    RawMessage read_(uint_t subscription, const StoredMessage &message);

    Impl &sim_;
    uint_t task_;
    Job *job_;
    real_t now_{0.0};
    real_t release_{0.0};
};

StackSimulation::Impl::Context::Context(Impl &sim, uint_t task)
    : sim_(sim), task_(task), job_(nullptr)
{
    const auto &clock = sim_.process_at(sim_.task_at(task_).process).clock;
    now_ = clock.at(to_seconds(sim_.now));
    release_ = now_;
}

StackSimulation::Impl::Context::Context(Impl &sim, uint_t task, Job &job)
    : sim_(sim), task_(task), job_(&job)
{
    const auto &clock = sim_.process_at(sim_.task_at(task_).process).clock;
    now_ = clock.read(to_seconds(sim_.now), sim_.generator);
    release_ = clock.at(to_seconds(job.release));
}

uint_t StackSimulation::Impl::Context::subscribe_(const std::string &topic, std::type_index type)
{
    in_setup_("subscribe to " + topic);
    return sim_.subscribe(task_, topic, type);
}

uint_t StackSimulation::Impl::Context::advertise_(const std::string &topic, std::type_index type)
{
    in_setup_("advertise " + topic);
    return sim_.advertise(task_, topic, type);
}

auto StackSimulation::Impl::Context::take_(uint_t subscription) -> std::vector<RawMessage>
{
    auto &queue = own_subscriber_(subscription).queue;
    std::vector<RawMessage> messages;
    for (auto &message : queue)
    {
        messages.push_back(read_(subscription, message));
    }
    queue.clear();
    return messages;
}

auto StackSimulation::Impl::Context::latest_(uint_t subscription) -> std::optional<RawMessage>
{
    auto &queue = own_subscriber_(subscription).queue;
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

void StackSimulation::Impl::Context::publish_(uint_t publisher, std::shared_ptr<const void> data)
{
    in_run_("publish");
    if (publisher >= sim_.publishers.size() || sim_.publisher_at(publisher).task != task_)
    {
        throw std::invalid_argument("StackSimulation: task " + task_name() +
                                    " publishes with a publisher that is not its own");
    }
    // The outputs come from the oldest input read so far; with none, from this job
    const Time origin = job_->read_origin ? *job_->read_origin : sim_.now;
    auto &held = job_->held.emplace_back(publisher, std::move(data), now_, origin);

    // A chain starts with the message on its first topic; on the others the message carries the
    // readings of the messages the job read on the topic before
    for (const auto &link : sim_.topic_at(sim_.publisher_at(publisher).topic).chains)
    {
        if (link.position == 0)
        {
            held.chains.emplace_back(link.chain, 0, origin, origin);
            continue;
        }
        const auto &reads = job_->chain_reads;
        const auto before =
            std::find_if(reads.begin(), reads.end(),
                         [&](const ChainMark &mark) {
                             return mark.chain == link.chain && mark.position == link.position - 1;
                         });
        if (before != reads.end())
        {
            held.chains.emplace_back(link.chain, link.position, before->oldest, before->newest);
        }
    }
}

void StackSimulation::Impl::Context::correct_clock(const ClockCorrection &correction)
{
    in_run_("correct its clock");
    job_->corrections.push_back(correction);
}

void StackSimulation::Impl::Context::in_setup_(const std::string &what) const
{
    if (job_)
    {
        throw std::logic_error("StackSimulation: task " + task_name() + " can " + what +
                               " only in setup()");
    }
}

void StackSimulation::Impl::Context::in_run_(const std::string &what) const
{
    if (!job_)
    {
        throw std::logic_error("StackSimulation: task " + task_name() + " can " + what +
                               " only in run()");
    }
}

TopicSubscriber &StackSimulation::Impl::Context::own_subscriber_(uint_t subscription)
{
    in_run_("read messages");
    if (subscription >= sim_.subscribers.size() || sim_.subscriber_at(subscription).task != task_)
    {
        throw std::invalid_argument("StackSimulation: task " + task_name() +
                                    " reads a subscription that is not its own");
    }
    return sim_.subscriber_at(subscription);
}

// A message read: its age is counted, and its origin passes to what the job publishes
auto StackSimulation::Impl::Context::read_(uint_t subscription, const StoredMessage &message)
    -> RawMessage
{
    auto &stats = sim_.topic_at(sim_.subscriber_at(subscription).topic).stats;
    const real_t age = to_seconds(sim_.now - message.origin);
    stats.ages.push_back(age);
    sim_.task_at(task_).stats.input_ages[stats.name].push_back(age);
    job_->read_origin =
        job_->read_origin ? std::min(*job_->read_origin, message.origin) : message.origin;
    // On a chain's last topic the read is an end of the chain; on another, its readings pass on
    for (const auto &mark : message.chains)
    {
        auto &chain = sim_.chain_at(mark.chain);
        if (mark.position + 1 == chain.config.topics.size())
        {
            impl::reach_end(chain, mark, sim_.now);
        }
        else
        {
            impl::add_read_mark(job_->chain_reads, mark);
        }
    }
    return {message.data, message.stamp, to_seconds(message.origin), message.sequence,
            message.received};
}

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
    link_chains();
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

// Each chain's topics learn where they are on it, once the tasks have said what they use
void StackSimulation::Impl::link_chains()
{
    for (uint_t i = 0; i < chains.size(); ++i)
    {
        link_chain(i);
    }
}

void StackSimulation::Impl::link_chain(uint_t index)
{
    const auto &config = chain_at(index).config;
    const auto fail = [&](const std::string &what)
    { throw std::invalid_argument("StackSimulation: chain " + config.name + " " + what); };

    std::vector<uint_t> path;
    for (const auto &name : config.topics)
    {
        const auto topic = find_named(topics, name);
        if (!topic)
        {
            fail("has a topic no task uses: " + name);
        }
        path.push_back(*topic);
    }
    if (!has_publisher(path.front()))
    {
        fail("has no task that publishes its first topic, " + config.topics.front());
    }
    for (uint_t k = 0; k + 1 < path.size(); ++k)
    {
        if (!has_hop(path[k], path[k + 1]))
        {
            fail("has no task that reads " + config.topics[k] + " and publishes " +
                 config.topics[k + 1]);
        }
    }
    if (topic_at(path.back()).subscribers.empty())
    {
        fail("has no task that reads its last topic, " + config.topics.back());
    }
    for (uint_t k = 0; k < path.size(); ++k)
    {
        topic_at(path[k]).chains.emplace_back(index, k);
    }
}

bool StackSimulation::Impl::has_publisher(uint_t topic) const
{
    return std::any_of(publishers.begin(), publishers.end(),
                       [&](const TopicPublisher &publisher) { return publisher.topic == topic; });
}

// Whether a task reads the topic from and publishes on the topic to
bool StackSimulation::Impl::has_hop(uint_t from, uint_t to) const
{
    const auto &readers = topic_at(from).subscribers;
    return std::any_of(
        publishers.begin(), publishers.end(),
        [&](const TopicPublisher &publisher)
        {
            return publisher.topic == to &&
                   std::any_of(readers.begin(), readers.end(),
                               [&](uint_t reader)
                               { return element(subscribers, reader).task == publisher.task; });
        });
}

void StackSimulation::Impl::push_periodic_release(uint_t index, uint_t k)
{
    auto &task = task_at(index);
    task.next_period = k;
    task.next_release = periodic_release(index, k);
    events.push(task.next_release, EventKind::RELEASE, index, k);
}

// The release of period k, when the process's clock reads offset + k period, or now if it has
// passed it
Time StackSimulation::Impl::periodic_release(uint_t index, uint_t k) const
{
    const auto &task = task_at(index);
    const auto &clock = process_at(task.process).clock;
    const Time time =
        to_time(clock.when(task.config.offset + static_cast<real_t>(k) * task.config.period));
    return std::max<Time>(time, now);
}

// Correct a process's clock now, and release its periodic tasks by the corrected clock
void StackSimulation::Impl::correct_clock(uint_t process, const ClockCorrection &correction)
{
    process_at(process).clock.correct(to_seconds(now), correction);
    move_releases(process);
}

// The next release of each periodic task of the process, by the process's clock as it is now: the
// first period the clock has not passed, and none the task was released for already
void StackSimulation::Impl::move_releases(uint_t process)
{
    const auto clock_now = process_at(process).clock.at(to_seconds(now));
    for (uint_t i = 0; i < tasks.size(); ++i)
    {
        const auto &task = task_at(i);
        if (!task.periodic || task.process != process)
        {
            continue;
        }
        const auto first = std::ceil((clock_now - task.config.offset) / task.config.period);
        const auto period = std::max(task.next_period, static_cast<uint_t>(std::max(first, 0.0)));
        if (period == task.next_period && periodic_release(i, period) == task.next_release)
        {
            continue; // the release did not move: the event queued for it stands
        }
        push_periodic_release(i, period);
    }
}

void StackSimulation::Impl::handle(const Event &event)
{
    (this->*HANDLERS[static_cast<uint_t>(event.kind)])(event);
}

void StackSimulation::Impl::release(const Event &event)
{
    const auto &task = task_at(event.index);
    if (event.value != task.next_period || event.time != task.next_release)
    {
        return; // a correction of the clock moved the release
    }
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
    // What the job published leaves now, and its corrections of the clock take effect
    for (const auto &held : job.held)
    {
        publish(task, job.number, held);
    }
    for (const auto &correction : job.corrections)
    {
        correct_clock(task.process, correction);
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

void StackSimulation::Impl::publish(const Task &task, uint_t job, const PendingMessage &held)
{
    auto &topic = topic_at(publisher_at(held.publisher).topic);
    StoredMessage message{held.data, held.stamp, held.origin, topic.stats.n_published++};
    message.chains = held.chains;
    for (const auto &mark : held.chains)
    {
        if (mark.position == 0)
        {
            impl::enter(chain_at(mark.chain), mark.oldest);
        }
    }
    record(TraceEventType::PUBLISH, task, job, topic.config.name);

    const uint_t publisher_task = publisher_at(held.publisher).task;
    for (const uint_t index : topic.subscribers)
    {
        const auto &subscription = subscriber_at(index);
        if (topic.config.loss > 0.0 &&
            std::uniform_real_distribution<real_t>(0.0, 1.0)(generator) < topic.config.loss)
        {
            ++topic.stats.n_lost;
            record(TraceEventType::LOSS, task_at(subscription.task), message.sequence,
                   topic.config.name);
            continue;
        }
        const uint_t number = n_in_transit++;
        in_transit.emplace(number, MessageInTransit{index, message, now});
        events.push(now + latency(topic, publisher_task, subscription.task), EventKind::DELIVER,
                    number, 0);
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
    const auto found = in_transit.find(event.index);
    assert(found != in_transit.end());
    const MessageInTransit delivery = found->second;
    in_transit.erase(found);

    auto &subscription = subscriber_at(delivery.subscriber);
    auto &topic = topic_at(subscription.topic);
    const auto &task = task_at(subscription.task);
    if (subscription.queue.size() >= topic.config.depth)
    {
        ++topic.stats.n_dropped;
        record(TraceEventType::DROP, task, subscription.queue.front().sequence, topic.config.name);
        subscription.queue.pop_front();
    }
    subscription.queue.push_back(delivery.message);
    subscription.queue.back().received = process_at(task.process).clock.at(to_seconds(now));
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
    for (const uint_t index : topic_at(topic).subscribers)
    {
        if (subscriber_at(index).task == task)
        {
            return index;
        }
    }
    subscribers.emplace_back(task, topic);
    topic_at(topic).subscribers.push_back(subscribers.size() - 1);
    return subscribers.size() - 1;
}

uint_t StackSimulation::Impl::advertise(uint_t task, const std::string &name, std::type_index type)
{
    const uint_t topic = topic_named(name);
    set_type(topic_at(topic), type);
    publishers.emplace_back(task, topic);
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

// The plant, to the last step at or before t
void StackSimulation::Impl::advance_plant(Time t)
{
    if (!plant)
    {
        return;
    }
    while (plant_time + plant_step <= t)
    {
        plant->step(to_seconds(plant_step));
        plant_time += plant_step;
    }
}

StackSimulation::StackSimulation(const StackSimulationOptions &options)
    : impl_(std::make_unique<Impl>(options))
{
}

StackSimulation::~StackSimulation() = default;

StackSimulation::StackSimulation(StackSimulation &&) noexcept = default;

StackSimulation &StackSimulation::operator=(StackSimulation &&) noexcept = default;

StackSimulation &StackSimulation::add_core(const CoreConfig &config)
{
    impl_->check_not_started();
    check_core(config, impl_->cores);
    impl_->cores.emplace_back(config);
    return *this;
}

StackSimulation &StackSimulation::add_cores(const std::vector<std::string> &names)
{
    impl_->check_not_started();
    check_cores(names, impl_->cores);
    for (const auto &name : names)
    {
        impl_->cores.emplace_back(CoreConfig{name});
    }
    return *this;
}

StackSimulation &StackSimulation::add_process(const ProcessConfig &config)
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
    return *this;
}

StackSimulation &StackSimulation::add_task(const TaskConfig &config, std::shared_ptr<TaskBase> code)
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
        impl_->subscriber_at(impl_->subscribe(impl_->tasks.size() - 1, trigger, std::nullopt))
            .trigger = true;
    }
    return *this;
}

StackSimulation &StackSimulation::set_plant(std::shared_ptr<PlantBase> plant, real_t step)
{
    impl_->check_not_started();
    check_no_plant(impl_->plant != nullptr);
    check_plant(plant, step);
    impl_->plant = std::move(plant);
    impl_->plant_step = to_time(step);
    return *this;
}

StackSimulation &StackSimulation::add_topic(const TopicConfig &config)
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
        configured.subscribers = topic.subscribers;
        topic = configured;
        return *this;
    }
    impl_->topics.emplace_back(config, true);
    return *this;
}

StackSimulation &StackSimulation::add_chain(const ChainConfig &config)
{
    impl_->check_not_started();
    check_chain(config, impl_->chains);
    impl_->chains.emplace_back(config);
    return *this;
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
        impl_->advance_plant(impl_->now);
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
    impl_->advance_plant(end);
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

std::shared_ptr<TaskBase> StackSimulation::task(const std::string &name) const
{
    const auto index = impl::find_named(impl_->tasks, name);
    if (!index)
    {
        throw std::out_of_range("StackSimulation: no task " + name);
    }
    return impl_->task_at(*index).code;
}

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
    for (const auto &chain : impl_->chains)
    {
        report.chains.push_back(chain.stats);
    }
    for (const auto &process : impl_->processes)
    {
        report.processes.emplace_back(process.config.name,
                                      impl_->cores.at(process.core).config.name, process.clock);
    }
    return report;
}

} // namespace runtime
} // namespace bitsim
