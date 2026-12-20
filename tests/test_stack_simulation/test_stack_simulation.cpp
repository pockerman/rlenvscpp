// Tests of the stack simulation's core: periodic tasks with execution times on one core, scheduled
// FIFO or round-robin. The expected schedules are worked out by hand, most with response-time
// analysis, R = C + sum over higher priorities of ceil(R / T_j) C_j.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/execution_time_base.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::CoreConfig;
using bitsim::runtime::Executor;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::ConstantExecutionTime;
using bitsim::runtime::ExecutionTimeBase;
using bitsim::runtime::NormalExecutionTime;
using bitsim::runtime::SampledExecutionTime;
using bitsim::runtime::UniformExecutionTime;
using bitsim::runtime::SchedulingPolicy;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::StackSimulationOptions;
using bitsim::runtime::TaskState;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskConfig;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TraceEvent;
using bitsim::runtime::TraceEventType;

const std::string CORE = "core0";

// A task in a process of its own, "p_" + name, whose one thread has the policy and priority
TaskConfig periodic(StackSimulation &sim, const std::string &name, real_t period, real_t execution,
                    bitsim::int_t priority, real_t offset = 0.0,
                    SchedulingPolicy policy = SchedulingPolicy::FIFO)
{
    ProcessConfig process;
    process.name = "p_" + name;
    process.core = CORE;
    process.policy = policy;
    process.priority = priority;
    sim.add_process(process);

    TaskConfig config;
    config.name = name;
    config.process = process.name;
    config.period = period;
    config.offset = offset;
    config.execution = std::make_shared<ConstantExecutionTime>(execution);
    return config;
}


// A process on a core
void add_process(StackSimulation &sim, const std::string &name, SchedulingPolicy policy,
                 bitsim::int_t priority, bitsim::int_t nice = 0,
                 Executor executor = Executor::THREAD_PER_TASK, const std::string &core = CORE)
{
    sim.add_process({name, core, executor, policy, priority, nice});
}

// A task in a process
TaskConfig in(const std::string &process, const std::string &name, real_t period, real_t execution,
              real_t offset = 0.0, bitsim::int_t priority = 0)
{
    TaskConfig config;
    config.name = name;
    config.process = process;
    config.period = period;
    config.offset = offset;
    config.priority = priority;
    config.execution = std::make_shared<ConstantExecutionTime>(execution);
    return config;
}

StackSimulation one_core(real_t round_robin_slice = 0.1)
{
    StackSimulation sim;
    sim.add_core({CORE, round_robin_slice});
    return sim;
}

// The events of a task, in order
std::vector<TraceEvent> events_of(const StackReport &report, const std::string &task)
{
    std::vector<TraceEvent> events;
    std::copy_if(report.trace.begin(), report.trace.end(), std::back_inserter(events),
                 [&](const TraceEvent &event) { return event.task == task; });
    return events;
}

// When the given job of a task had the given event; -1 if it did not
real_t time_of(const StackReport &report, const std::string &task, uint_t job, TraceEventType type)
{
    for (const auto &event : report.trace)
    {
        if (event.task == task && event.job == job && event.type == type)
        {
            return event.time;
        }
    }
    return -1.0;
}

// Records what the simulation tells a task's code
class RecordingTask final : public TaskBase
{
  public:
    struct Call
    {
        real_t now;
        uint_t job;
        real_t release;
    };

    void setup(TaskContextBase &) override { ++n_setups; }
    void run(TaskContextBase &context) override
    {
        calls.push_back({context.now(), context.job(), context.release_time()});
        name = context.task_name();
    }

    uint_t n_setups{0};
    std::vector<Call> calls;
    std::string name;
};

} // namespace

TEST(TestExecutionTime, ConstantUniformNormalAndSamples)
{
    ExecutionTimeBase::generator_type generator(7);

    ConstantExecutionTime constant(0.002);
    EXPECT_DOUBLE_EQ(constant.draw(generator), 0.002);
    EXPECT_DOUBLE_EQ(constant.min(), 0.002);
    EXPECT_DOUBLE_EQ(constant.max(), 0.002);

    UniformExecutionTime uniform(0.001, 0.003);
    std::vector<real_t> draws;
    for (int i = 0; i < 1000; ++i)
    {
        draws.push_back(uniform.draw(generator));
    }
    EXPECT_GE(*std::min_element(draws.begin(), draws.end()), 0.001);
    EXPECT_LE(*std::max_element(draws.begin(), draws.end()), 0.003);
    EXPECT_NE(draws[0], draws[1]);

    // Clipped: a mean at the lower bound puts about half the draws on it
    NormalExecutionTime normal(0.001, 0.0005, 0.001, 0.002);
    uint_t n_clipped = 0;
    for (int i = 0; i < 1000; ++i)
    {
        const real_t time = normal.draw(generator);
        EXPECT_GE(time, 0.001);
        EXPECT_LE(time, 0.002);
        n_clipped += time == 0.001 ? 1 : 0;
    }
    EXPECT_GT(n_clipped, 400u);
    EXPECT_LT(n_clipped, 600u);

    SampledExecutionTime samples({0.003, 0.001, 0.002});
    EXPECT_DOUBLE_EQ(samples.min(), 0.001);
    EXPECT_DOUBLE_EQ(samples.max(), 0.003);
    EXPECT_DOUBLE_EQ(samples.draw(generator), 0.003);
    EXPECT_DOUBLE_EQ(samples.draw(generator), 0.001);
    EXPECT_DOUBLE_EQ(samples.draw(generator), 0.002);
    EXPECT_DOUBLE_EQ(samples.draw(generator), 0.003);
}

// Bounds that are equal leave one time to draw
TEST(TestExecutionTime, EqualBoundsGiveThatTime)
{
    ExecutionTimeBase::generator_type generator(7);
    UniformExecutionTime uniform(0.002, 0.002);
    NormalExecutionTime normal(0.002, 0.001, 0.002, 0.002);
    SampledExecutionTime samples({0.002, 0.002});
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_DOUBLE_EQ(uniform.draw(generator), 0.002);
        EXPECT_DOUBLE_EQ(normal.draw(generator), 0.002);
        EXPECT_DOUBLE_EQ(samples.draw(generator), 0.002);
    }
}

TEST(TestExecutionTime, RejectsWhatCannotBe)
{
    EXPECT_THROW(ConstantExecutionTime(-0.001), std::invalid_argument);
    EXPECT_THROW(UniformExecutionTime(0.002, 0.001), std::invalid_argument);
    EXPECT_THROW(NormalExecutionTime(0.001, -1.0, 0.0, 0.002), std::invalid_argument);
    EXPECT_THROW(NormalExecutionTime(0.003, 0.001, 0.0, 0.002), std::invalid_argument);
    EXPECT_THROW(SampledExecutionTime({}), std::invalid_argument);
    EXPECT_THROW(SampledExecutionTime({0.001, -0.001}), std::invalid_argument);
}

TEST(TestExecutionTime, BuildsTheModelsFromJson)
{
    using json = ExecutionTimeBase::json;
    ExecutionTimeBase::generator_type generator(7);

    const auto constant = ExecutionTimeBase::create(json::parse(R"({"constant": 0.002})"));
    EXPECT_NE(std::dynamic_pointer_cast<ConstantExecutionTime>(constant), nullptr);
    EXPECT_DOUBLE_EQ(constant->draw(generator), 0.002);

    const auto uniform = ExecutionTimeBase::create(json::parse(R"({"uniform": [0.001, 0.003]})"));
    EXPECT_NE(std::dynamic_pointer_cast<UniformExecutionTime>(uniform), nullptr);
    EXPECT_DOUBLE_EQ(uniform->min(), 0.001);
    EXPECT_DOUBLE_EQ(uniform->max(), 0.003);

    const auto normal = ExecutionTimeBase::create(
        json::parse(R"({"normal": {"mean": 0.08, "std_dev": 0.02, "min": 0.0, "max": 0.2}})"));
    const auto as_normal = std::dynamic_pointer_cast<NormalExecutionTime>(normal);
    ASSERT_NE(as_normal, nullptr);
    EXPECT_DOUBLE_EQ(as_normal->mean(), 0.08);
    EXPECT_DOUBLE_EQ(as_normal->std_dev(), 0.02);

    const auto samples = ExecutionTimeBase::create(json::parse(R"({"samples": [0.003, 0.001]})"));
    EXPECT_DOUBLE_EQ(samples->draw(generator), 0.003);
    EXPECT_DOUBLE_EQ(samples->draw(generator), 0.001);

    // Not one key; a name with no model; parameters of the wrong shape or values
    EXPECT_THROW(ExecutionTimeBase::create(json::parse(R"({})")), std::invalid_argument);
    EXPECT_THROW(ExecutionTimeBase::create(json::parse(R"({"constant": 1, "uniform": [0, 1]})")),
                 std::invalid_argument);
    EXPECT_THROW(ExecutionTimeBase::create(json::parse(R"([0.001])")), std::invalid_argument);
    EXPECT_THROW(ExecutionTimeBase::create(json::parse(R"({"gamma": [2, 3]})")),
                 std::invalid_argument);
    EXPECT_THROW(ExecutionTimeBase::create(json::parse(R"({"uniform": [0.001]})")),
                 std::invalid_argument);
    EXPECT_THROW(ExecutionTimeBase::create(json::parse(R"({"uniform": "fast"})")),
                 std::invalid_argument);
    EXPECT_THROW(ExecutionTimeBase::create(json::parse(R"({"normal": {"mean": 0.08}})")),
                 std::invalid_argument);
    EXPECT_THROW(ExecutionTimeBase::create(json::parse(R"({"constant": -1})")),
                 std::invalid_argument);
}

// A model of one's own: every other job takes twice as long
namespace
{
class AlternatingExecutionTime final : public ExecutionTimeBase
{
  public:
    explicit AlternatingExecutionTime(real_t time) : ExecutionTimeBase(time, 2.0 * time) {}

    real_t draw(generator_type &) override
    {
        long_ = !long_;
        return long_ ? max() : min();
    }

  private:
    bool long_{true};
};
} // namespace

TEST(TestExecutionTime, ClientsRegisterModelsOfTheirOwn)
{
    using json = ExecutionTimeBase::json;
    EXPECT_FALSE(ExecutionTimeBase::is_registered("alternating"));
    ExecutionTimeBase::register_type("alternating", [](const json &parameters)
                                     { return std::make_shared<AlternatingExecutionTime>(
                                           parameters.get<real_t>()); });
    EXPECT_TRUE(ExecutionTimeBase::is_registered("alternating"));
    EXPECT_THROW(ExecutionTimeBase::register_type("", nullptr), std::invalid_argument);

    auto sim = one_core();
    auto config = periodic(sim, "a", 1.0, 0.0, 1);
    config.execution = ExecutionTimeBase::create(json::parse(R"({"alternating": 0.1})"));
    sim.add_task(config);
    const auto report = sim.run(3.5);

    const auto &responses = report.task("a").response_times;
    ASSERT_EQ(responses.size(), 4u);
    EXPECT_DOUBLE_EQ(responses[0], 0.1);
    EXPECT_DOUBLE_EQ(responses[1], 0.2);
    EXPECT_DOUBLE_EQ(responses[2], 0.1);
    EXPECT_DOUBLE_EQ(responses[3], 0.2);
}

TEST(TestStackSimulation, OneTaskRunsAtEachRelease)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "controller", 0.01, 0.002, 50, 0.001));
    const auto report = sim.run(0.1);

    // Released at 1, 11, ..., 91 ms; the last finishes at 93 ms
    const auto &stats = report.task("controller");
    EXPECT_EQ(stats.n_released, 10u);
    EXPECT_EQ(stats.n_finished, 10u);
    EXPECT_EQ(stats.n_deadline_misses, 0u);
    EXPECT_DOUBLE_EQ(stats.min_response(), 0.002);
    EXPECT_DOUBLE_EQ(stats.max_response(), 0.002);
    EXPECT_DOUBLE_EQ(stats.max_start_delay(), 0.0);
    EXPECT_NEAR(stats.cpu_time, 0.02, 1e-12);
    EXPECT_NEAR(report.load(CORE), 0.2, 1e-12);
    EXPECT_DOUBLE_EQ(time_of(report, "controller", 9, TraceEventType::FINISH), 0.093);
}

// The example of the guide to simulating a software stack: an IMU driver, a controller and a
// planner on one core, rate-monotonic priorities, U = 0.6
TEST(TestStackSimulation, TheGuidesExampleMeetsItsResponseTimes)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "imu_driver", 0.005, 0.0005, 3));
    sim.add_task(periodic(sim, "controller", 0.010, 0.002, 2));
    sim.add_task(periodic(sim, "planner", 0.100, 0.030, 1));
    const auto report = sim.run(1.0);

    // The worst responses come at the critical instant, t = 0, where all are released together
    EXPECT_DOUBLE_EQ(report.task("imu_driver").max_response(), 0.0005);
    EXPECT_DOUBLE_EQ(report.task("controller").max_response(), 0.0025);
    // 30, 39, 42, 44.5, 44.5 ms
    EXPECT_DOUBLE_EQ(report.task("planner").max_response(), 0.0445);
    for (const auto &stats : report.tasks)
    {
        EXPECT_EQ(stats.n_deadline_misses, 0u) << stats.name;
    }
    EXPECT_NEAR(report.load(CORE), 0.6, 1e-9);
}

// A classic set: (C, T) = (1, 4), (2, 6), (3, 12), U = 0.83. R = 1, 3 and 10, the last iterating
// 3, 6, 7, 9, 10, 10
TEST(TestStackSimulation, AClassicRateMonotonicSet)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "t1", 4.0, 1.0, 3));
    sim.add_task(periodic(sim, "t2", 6.0, 2.0, 2));
    sim.add_task(periodic(sim, "t3", 12.0, 3.0, 1));
    const auto report = sim.run(24.0);

    EXPECT_DOUBLE_EQ(report.task("t1").max_response(), 1.0);
    EXPECT_DOUBLE_EQ(report.task("t2").max_response(), 3.0);
    EXPECT_DOUBLE_EQ(report.task("t3").max_response(), 10.0);
    EXPECT_EQ(report.task("t3").n_deadline_misses, 0u);
    EXPECT_EQ(report.task("t3").n_finished, 2u);
}

// (C, T) = (2, 4), (3, 6), U = 1: the second task's first job is preempted at 4 and finishes at 7,
// after its deadline at 6, although the core is never more than full
TEST(TestStackSimulation, ATaskSetAboveTheBoundMissesADeadline)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "fast", 4.0, 2.0, 2));
    sim.add_task(periodic(sim, "slow", 6.0, 3.0, 1));
    const auto report = sim.run(12.0);

    EXPECT_DOUBLE_EQ(time_of(report, "slow", 0, TraceEventType::DEADLINE_MISS), 6.0);
    EXPECT_DOUBLE_EQ(time_of(report, "slow", 0, TraceEventType::FINISH), 7.0);
    EXPECT_GE(report.task("slow").n_deadline_misses, 1u);
    EXPECT_EQ(report.task("fast").n_deadline_misses, 0u);
}

TEST(TestStackSimulation, AHigherPriorityPreemptsAndTheLowerResumes)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "low", 10.0, 4.0, 1));
    sim.add_task(periodic(sim, "high", 10.0, 1.0, 2, 1.0));
    const auto report = sim.run(9.0);

    const std::vector<std::tuple<real_t, TraceEventType, std::string>> expected{
        {0.0, TraceEventType::RELEASE, "low"},  {0.0, TraceEventType::START, "low"},
        {1.0, TraceEventType::RELEASE, "high"}, {1.0, TraceEventType::PREEMPT, "low"},
        {1.0, TraceEventType::START, "high"},   {2.0, TraceEventType::FINISH, "high"},
        {2.0, TraceEventType::RESUME, "low"},   {5.0, TraceEventType::FINISH, "low"}};
    ASSERT_EQ(report.trace.size(), expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i)
    {
        EXPECT_DOUBLE_EQ(report.trace[i].time, std::get<0>(expected[i])) << i;
        EXPECT_EQ(report.trace[i].type, std::get<1>(expected[i])) << i;
        EXPECT_EQ(report.trace[i].task, std::get<2>(expected[i])) << i;
    }
    EXPECT_DOUBLE_EQ(report.task("low").max_response(), 5.0);
    EXPECT_EQ(report.core(CORE).n_context_switches, 3u);
}

TEST(TestStackSimulation, FifoThreadsOfEqualPriorityRunToTheEnd)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "a", 10.0, 3.0, 5));
    sim.add_task(periodic(sim, "b", 10.0, 3.0, 5));
    const auto report = sim.run(10.0);

    EXPECT_DOUBLE_EQ(time_of(report, "a", 0, TraceEventType::FINISH), 3.0);
    EXPECT_DOUBLE_EQ(time_of(report, "b", 0, TraceEventType::START), 3.0);
    EXPECT_DOUBLE_EQ(time_of(report, "b", 0, TraceEventType::FINISH), 6.0);
    EXPECT_LT(time_of(report, "a", 0, TraceEventType::PREEMPT), 0.0);
}

// Two round-robin threads of 0.25 s with slices of 0.1 s: a, b, a, b, then a's last 0.05 s, then
// b's
TEST(TestStackSimulation, RoundRobinThreadsOfEqualPriorityTakeTurns)
{
    auto sim = one_core(0.1);
    sim.add_task(periodic(sim, "a", 1.0, 0.25, 5, 0.0, SchedulingPolicy::ROUND_ROBIN));
    sim.add_task(periodic(sim, "b", 1.0, 0.25, 5, 0.0, SchedulingPolicy::ROUND_ROBIN));
    const auto report = sim.run(1.0);

    std::vector<real_t> preempted;
    for (const auto &event : report.trace)
    {
        if (event.type == TraceEventType::PREEMPT)
        {
            preempted.push_back(event.time);
        }
    }
    ASSERT_EQ(preempted.size(), 4u);
    EXPECT_DOUBLE_EQ(preempted[0], 0.1);
    EXPECT_DOUBLE_EQ(preempted[1], 0.2);
    EXPECT_DOUBLE_EQ(preempted[2], 0.3);
    EXPECT_DOUBLE_EQ(preempted[3], 0.4);
    EXPECT_DOUBLE_EQ(time_of(report, "a", 0, TraceEventType::FINISH), 0.45);
    EXPECT_DOUBLE_EQ(time_of(report, "b", 0, TraceEventType::FINISH), 0.5);
}

TEST(TestStackSimulation, ARoundRobinThreadAloneKeepsTheCore)
{
    auto sim = one_core(0.1);
    sim.add_task(periodic(sim, "a", 1.0, 0.25, 5, 0.0, SchedulingPolicy::ROUND_ROBIN));
    const auto report = sim.run(1.0);

    EXPECT_DOUBLE_EQ(time_of(report, "a", 0, TraceEventType::FINISH), 0.25);
    EXPECT_LT(time_of(report, "a", 0, TraceEventType::PREEMPT), 0.0);
}

// a runs 0 - 0.05, is preempted by h until 0.07, and resumes with the 0.05 s left of its slice, so
// it gives way to b at 0.12, not at 0.17
TEST(TestStackSimulation, APreemptedRoundRobinThreadKeepsTheRestOfItsSlice)
{
    auto sim = one_core(0.1);
    sim.add_task(periodic(sim, "a", 10.0, 0.3, 1, 0.0, SchedulingPolicy::ROUND_ROBIN));
    sim.add_task(periodic(sim, "b", 10.0, 0.3, 1, 0.0, SchedulingPolicy::ROUND_ROBIN));
    sim.add_task(periodic(sim, "h", 10.0, 0.02, 2, 0.05));
    const auto report = sim.run(1.0);

    const auto a = events_of(report, "a");
    ASSERT_GE(a.size(), 6u);
    EXPECT_EQ(a[2].type, TraceEventType::PREEMPT);
    EXPECT_DOUBLE_EQ(a[2].time, 0.05);
    EXPECT_EQ(a[3].type, TraceEventType::RESUME);
    EXPECT_DOUBLE_EQ(a[3].time, 0.07);
    EXPECT_EQ(a[4].type, TraceEventType::PREEMPT);
    EXPECT_DOUBLE_EQ(a[4].time, 0.12);
    // a: 0.05 + 0.05 + 0.1 (0.22 - 0.32) + 0.1 (0.42 - 0.52); b: 0.12 - 0.22, 0.32 - 0.42,
    // 0.52 - 0.62
    EXPECT_DOUBLE_EQ(time_of(report, "a", 0, TraceEventType::FINISH), 0.52);
    EXPECT_DOUBLE_EQ(time_of(report, "b", 0, TraceEventType::FINISH), 0.62);
}

// A job of 1.5 s every second: each job waits for the one before, and every deadline is missed
TEST(TestStackSimulation, AJobReleasedWhileThePreviousRunsWaitsForIt)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "slow", 1.0, 1.5, 1));
    const auto report = sim.run(3.0);

    const auto &stats = report.task("slow");
    EXPECT_EQ(stats.n_released, 4u);
    EXPECT_EQ(stats.n_finished, 2u);
    // jobs 0, 1 and 2, whose deadlines at 1, 2 and 3 s all pass before they finish
    EXPECT_EQ(stats.n_deadline_misses, 3u);
    ASSERT_EQ(stats.response_times.size(), 2u);
    EXPECT_DOUBLE_EQ(stats.response_times[0], 1.5);
    EXPECT_DOUBLE_EQ(stats.response_times[1], 2.0);
    ASSERT_GE(stats.start_delays.size(), 2u);
    EXPECT_DOUBLE_EQ(stats.start_delays[1], 0.5);
}

TEST(TestStackSimulation, ATasksCodeRunsWhenItsJobStarts)
{
    auto sim = one_core();
    auto code = std::make_shared<RecordingTask>();
    sim.add_task(periodic(sim, "high", 0.01, 0.001, 2));
    sim.add_task(periodic(sim, "low", 0.01, 0.002, 1), code);
    sim.run(0.03);

    EXPECT_EQ(code->n_setups, 1u);
    EXPECT_EQ(code->name, "low");
    ASSERT_EQ(code->calls.size(), 3u);
    for (uint_t k = 0; k < 3; ++k)
    {
        // released at 10 k ms, started once high has finished, 1 ms later
        EXPECT_EQ(code->calls[k].job, k);
        EXPECT_NEAR(code->calls[k].release, 0.01 * k, 1e-12);
        EXPECT_NEAR(code->calls[k].now, 0.01 * k + 0.001, 1e-12);
    }
}

TEST(TestStackSimulation, TheSameSeedGivesTheSameRun)
{
    const auto run = [](uint_t seed)
    {
        StackSimulation sim(StackSimulationOptions{seed, true});
        sim.add_core({CORE});
        auto a = periodic(sim, "a", 0.01, 0.0, 2);
        a.execution = std::make_shared<UniformExecutionTime>(0.001, 0.004);
        auto b = periodic(sim, "b", 0.02, 0.0, 1);
        b.execution = std::make_shared<NormalExecutionTime>(0.008, 0.002, 0.004, 0.012);
        sim.add_task(a);
        sim.add_task(b);
        return sim.run(1.0);
    };
    const auto first = run(1);
    const auto again = run(1);
    const auto other = run(2);

    ASSERT_EQ(first.trace.size(), again.trace.size());
    for (std::size_t i = 0; i < first.trace.size(); ++i)
    {
        EXPECT_EQ(first.trace[i].time, again.trace[i].time);
        EXPECT_EQ(first.trace[i].type, again.trace[i].type);
    }
    EXPECT_NE(first.task("b").response_times, other.task("b").response_times);
}

TEST(TestStackSimulation, RunningInStepsIsRunningAtOnce)
{
    const auto build = [](StackSimulation &sim)
    {
        sim.add_core({CORE, 0.003});
        sim.add_task(periodic(sim, "a", 0.01, 0.004, 1, 0.0, SchedulingPolicy::ROUND_ROBIN));
        sim.add_task(periodic(sim, "b", 0.015, 0.005, 1, 0.002, SchedulingPolicy::ROUND_ROBIN));
        sim.add_task(periodic(sim, "c", 0.05, 0.003, 2, 0.001));
    };
    StackSimulation at_once;
    build(at_once);
    const auto whole = at_once.run(0.5);

    StackSimulation in_steps;
    build(in_steps);
    for (int i = 1; i <= 37; ++i)
    {
        in_steps.run_until(0.5 * i / 37.0);
    }
    const auto stepped = in_steps.report();

    ASSERT_EQ(whole.trace.size(), stepped.trace.size());
    for (std::size_t i = 0; i < whole.trace.size(); ++i)
    {
        EXPECT_EQ(whole.trace[i].time, stepped.trace[i].time) << i;
        EXPECT_EQ(whole.trace[i].type, stepped.trace[i].type) << i;
        EXPECT_EQ(whole.trace[i].task, stepped.trace[i].task) << i;
    }
    for (const auto &stats : whole.tasks)
    {
        EXPECT_NEAR(stats.cpu_time, stepped.task(stats.name).cpu_time, 1e-12) << stats.name;
    }
}

TEST(TestStackSimulation, WithoutATraceTheStatisticsStay)
{
    StackSimulation sim(StackSimulationOptions{42, false});
    sim.add_core({CORE});
    sim.add_task(periodic(sim, "a", 0.01, 0.002, 1));
    const auto report = sim.run(0.1);

    EXPECT_TRUE(report.trace.empty());
    EXPECT_EQ(report.task("a").n_finished, 10u);
    EXPECT_THROW(report.timeline("a"), std::logic_error);
}

TEST(TestStackSimulation, RejectsWhatCannotBe)
{
    StackSimulation sim;
    EXPECT_THROW(sim.add_core({""}), std::invalid_argument);
    EXPECT_THROW(sim.add_core({CORE, 0.0}), std::invalid_argument);
    EXPECT_THROW(sim.add_core({CORE, 0.1, 0.0}), std::invalid_argument);
    EXPECT_THROW(sim.add_core({CORE, 0.1, 0.006, 0.0}), std::invalid_argument);
    EXPECT_THROW(sim.add_core({CORE, 0.1, 0.006, 0.00075, -0.001}), std::invalid_argument);
    sim.add_core({CORE});
    EXPECT_THROW(sim.add_core({CORE}), std::invalid_argument);

    const auto process = [](const std::string &name, SchedulingPolicy policy, bitsim::int_t priority,
                            bitsim::int_t nice = 0, const std::string &core = CORE,
                            Executor executor = Executor::THREAD_PER_TASK)
    { return ProcessConfig{name, core, executor, policy, priority, nice}; };
    EXPECT_THROW(sim.add_process(process("", SchedulingPolicy::FIFO, 1)), std::invalid_argument);
    EXPECT_THROW(sim.add_process(process("rt", SchedulingPolicy::FIFO, 0)), std::invalid_argument);
    EXPECT_THROW(sim.add_process(process("rt", SchedulingPolicy::ROUND_ROBIN, 100)),
                 std::invalid_argument);
    EXPECT_THROW(sim.add_process(process("normal", SchedulingPolicy::NORMAL, 0, -21)),
                 std::invalid_argument);
    EXPECT_THROW(sim.add_process(process("normal", SchedulingPolicy::NORMAL, 0, 20)),
                 std::invalid_argument);
    EXPECT_THROW(sim.add_process(process("rt", SchedulingPolicy::FIFO, 1, 0, "core9")),
                 std::invalid_argument);
    sim.add_process(process("rt", SchedulingPolicy::FIFO, 10));
    sim.add_process(process("normal", SchedulingPolicy::NORMAL, 0, 5));
    sim.add_process(
        process("single", SchedulingPolicy::FIFO, 10, 0, CORE, Executor::SINGLE_THREADED));
    EXPECT_THROW(sim.add_process(process("rt", SchedulingPolicy::FIFO, 10)),
                 std::invalid_argument);

    const auto task = [](const std::string &name, const std::string &in, real_t period,
                         bitsim::int_t priority = 0, real_t offset = 0.0)
    {
        TaskConfig config;
        config.name = name;
        config.process = in;
        config.period = period;
        config.priority = priority;
        config.offset = offset;
        return config;
    };
    EXPECT_THROW(sim.add_task(task("", "rt", 0.01)), std::invalid_argument);
    EXPECT_THROW(sim.add_task(task("a", "nowhere", 0.01)), std::invalid_argument);
    EXPECT_THROW(sim.add_task(task("a", "rt", 0.0)), std::invalid_argument);
    EXPECT_THROW(sim.add_task(task("a", "rt", 0.01, 0, -1.0)), std::invalid_argument);
    EXPECT_THROW(sim.add_task(task("a", "rt", 0.01, 100)), std::invalid_argument);
    // A priority of its own needs a thread of its own, of a real-time policy
    EXPECT_THROW(sim.add_task(task("a", "normal", 0.01, 5)), std::invalid_argument);
    EXPECT_THROW(sim.add_task(task("a", "single", 0.01, 5)), std::invalid_argument);
    auto no_model = task("a", "rt", 0.01);
    no_model.execution = nullptr;
    EXPECT_THROW(sim.add_task(no_model), std::invalid_argument);
    sim.add_task(task("a", "rt", 0.01, 20));
    EXPECT_THROW(sim.add_task(task("a", "rt", 0.01)), std::invalid_argument);

    sim.run_until(0.05);
    EXPECT_THROW(sim.add_task(task("b", "rt", 0.01)), std::logic_error);
    EXPECT_THROW(sim.add_process(process("late", SchedulingPolicy::FIFO, 1)), std::logic_error);
    EXPECT_THROW(sim.add_core({"core1"}), std::logic_error);
    EXPECT_THROW(sim.run_until(0.04), std::invalid_argument);
}

// low runs 0 - 1, is preempted by high until 2, finishes at 5, and sleeps until 10
TEST(TestStackReport, TheStatesOfATasksThread)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "low", 10.0, 4.0, 1, 0.0));
    sim.add_task(periodic(sim, "high", 10.0, 1.0, 2, 1.0));
    const auto report = sim.run(9.0);

    const auto low = report.timeline("low");
    const std::vector<std::pair<real_t, TaskState>> expected{{0.0, TaskState::RUNNING},
                                                             {1.0, TaskState::READY},
                                                             {2.0, TaskState::RUNNING},
                                                             {5.0, TaskState::SLEEPING}};
    ASSERT_EQ(low.size(), expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i)
    {
        EXPECT_DOUBLE_EQ(low[i].time, expected[i].first) << i;
        EXPECT_EQ(low[i].state, expected[i].second) << i;
    }

    EXPECT_EQ(report.state_at("high", 0.5), TaskState::SLEEPING);
    EXPECT_EQ(report.state_at("high", 1.0), TaskState::RUNNING);
    EXPECT_EQ(report.state_at("low", 1.5), TaskState::READY);
    EXPECT_EQ(report.state_at("low", 2.0), TaskState::RUNNING);
    EXPECT_EQ(report.state_at("low", 7.0), TaskState::SLEEPING);
    EXPECT_EQ(bitsim::runtime::to_string(TaskState::READY), "ready");
    EXPECT_THROW(report.timeline("nobody"), std::out_of_range);
}

// The same run as a chart, a column a second, each line labelled with the task and its core: low
// runs, waits, runs three, sleeps; high runs once. From 1 s on, the columns start a second later
TEST(TestStackReport, ChartsTheStates)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "low", 10.0, 4.0, 1, 0.0));
    sim.add_task(periodic(sim, "high", 10.0, 1.0, 2, 1.0));
    const auto report = sim.run(9.0);

    std::istringstream chart(report.chart({"low", "high"}, 0.0, 6.0, 1.0));
    std::string axis, low, high;
    std::getline(chart, axis);
    std::getline(chart, low);
    std::getline(chart, high);
    EXPECT_EQ(axis.substr(0, 14), "t [ms]        ");
    EXPECT_EQ(low, "low (core0)   #-###.");
    EXPECT_EQ(high, "high (core0)  .#....");

    std::istringstream later(report.chart({"low"}, 1.0, 3.0, 1.0));
    std::getline(later, axis);
    std::getline(later, low);
    EXPECT_EQ(axis.substr(13, 4), "1000");
    EXPECT_EQ(low, "low (core0)  -#");
}

// A task's jobs pile up: it stays ready between them, and never sleeps
TEST(TestStackReport, AThreadWithJobsWaitingDoesNotSleep)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "slow", 1.0, 1.5, 1));
    const auto report = sim.run(3.0);

    for (const auto &change : report.timeline("slow"))
    {
        EXPECT_TRUE(change.time == 0.0 || change.state != TaskState::SLEEPING) << change.time;
    }
}

TEST(TestStackReport, WritesTheTraceAndASummary)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "controller", 0.01, 0.002, 2));
    sim.add_task(periodic(sim, "planner", 0.1, 0.03, 1));
    const auto report = sim.run(0.2);

    const auto file = std::filesystem::temp_directory_path() / "bitsim_test_stack_trace.csv";
    report.write_trace(file);
    std::ifstream in(file);
    std::string header;
    std::getline(in, header);
    EXPECT_EQ(header, "time,event,task,job,process,core");
    std::string first;
    std::getline(in, first);
    EXPECT_EQ(first, "0.000000000,release,controller,0,p_controller,core0");
    std::size_t n_lines = 2;
    for (std::string line; std::getline(in, line);)
    {
        ++n_lines;
    }
    EXPECT_EQ(n_lines, report.trace.size() + 1);
    std::filesystem::remove(file);

    const auto summary = report.summary();
    EXPECT_NE(summary.find("controller"), std::string::npos);
    EXPECT_NE(summary.find("planner"), std::string::npos);
    EXPECT_NE(summary.find("core0"), std::string::npos);

    EXPECT_THROW(report.task("nobody"), std::out_of_range);
    EXPECT_DOUBLE_EQ(report.task("controller").response_percentile(0.5), 0.002);
}

// Two NORMAL threads of equal nice that never sleep share the core: each runs for half the
// latency, 3 ms, in turn
TEST(TestNormalPolicy, ThreadsOfEqualNiceShareTheCore)
{
    auto sim = one_core();
    add_process(sim, "a", SchedulingPolicy::NORMAL, 0);
    add_process(sim, "b", SchedulingPolicy::NORMAL, 0);
    sim.add_task(in("a", "a", 10.0, 5.0));
    sim.add_task(in("b", "b", 10.0, 5.0));
    const auto report = sim.run(1.0);

    EXPECT_NEAR(report.task("a").cpu_time, 0.5, 0.003);
    EXPECT_NEAR(report.task("b").cpu_time, 0.5, 0.003);
    EXPECT_NEAR(report.load(CORE), 1.0, 1e-12);
}

// Shares by weight: nice 0 weighs 1024 and nice 5 weighs 335, so 1024 / 1359 = 75.3 % and 24.7 %
TEST(TestNormalPolicy, TheNiceValueSetsTheShares)
{
    auto sim = one_core();
    add_process(sim, "favoured", SchedulingPolicy::NORMAL, 0, 0);
    add_process(sim, "nice", SchedulingPolicy::NORMAL, 0, 5);
    sim.add_task(in("favoured", "favoured", 10.0, 5.0));
    sim.add_task(in("nice", "nice", 10.0, 5.0));
    const auto report = sim.run(2.0);

    EXPECT_NEAR(report.task("favoured").cpu_time / 2.0, 1024.0 / 1359.0, 0.005);
    EXPECT_NEAR(report.task("nice").cpu_time / 2.0, 335.0 / 1359.0, 0.005);
}

// A real-time thread runs before any NORMAL one: the NORMAL task gets only what is left
TEST(TestNormalPolicy, RealTimeThreadsRunFirst)
{
    auto sim = one_core();
    add_process(sim, "rt", SchedulingPolicy::FIFO, 10);
    add_process(sim, "normal", SchedulingPolicy::NORMAL, 0, -20);
    sim.add_task(in("rt", "controller", 1.0, 0.4, 0.1));
    sim.add_task(in("normal", "planner", 10.0, 5.0));
    const auto report = sim.run(1.0);

    EXPECT_DOUBLE_EQ(report.task("controller").max_response(), 0.4);
    EXPECT_DOUBLE_EQ(report.task("controller").max_start_delay(), 0.0);
    EXPECT_NEAR(report.task("planner").cpu_time, 0.6, 1e-12);
    EXPECT_EQ(report.state_at("planner", 0.3), TaskState::READY);
}

// A real-time thread that never sleeps starves the NORMAL threads of its core
TEST(TestNormalPolicy, ASpinningRealTimeThreadStarvesTheRest)
{
    auto sim = one_core();
    add_process(sim, "rt", SchedulingPolicy::FIFO, 10);
    add_process(sim, "normal", SchedulingPolicy::NORMAL, 0);
    sim.add_task(in("rt", "spinner", 1.0, 2.0));
    sim.add_task(in("normal", "logger", 0.1, 0.001));
    const auto report = sim.run(3.0);

    EXPECT_EQ(report.task("logger").n_finished, 0u);
    EXPECT_TRUE(report.task("logger").start_delays.empty());
    EXPECT_EQ(report.task("logger").n_deadline_misses, 30u);
}

// A controller that sleeps between short jobs wakes half a latency, 3 ms, behind a busy planner in
// virtual runtime, more than the wakeup granularity of 1 ms: it preempts the planner at once
TEST(TestNormalPolicy, AWakingThreadFarBehindPreemptsAtOnce)
{
    auto sim = one_core();
    add_process(sim, "navigation", SchedulingPolicy::NORMAL, 0);
    add_process(sim, "control", SchedulingPolicy::NORMAL, 0);
    sim.add_task(in("navigation", "planner", 100.0, 10.0));
    sim.add_task(in("control", "controller", 0.01, 0.0005, 0.005));
    const auto report = sim.run(1.0);

    EXPECT_DOUBLE_EQ(report.task("controller").max_start_delay(), 0.0);
    EXPECT_DOUBLE_EQ(report.task("controller").max_response(), 0.0005);
    EXPECT_EQ(report.task("controller").n_deadline_misses, 0u);
}

// With a wakeup granularity of 10 ms the controller does not preempt: it waits for the end of
// the planner's slice
TEST(TestNormalPolicy, AWakingThreadNotFarEnoughBehindWaitsForTheSlice)
{
    StackSimulation sim;
    sim.add_core({CORE, 0.1, 0.006, 0.00075, 0.01});
    add_process(sim, "navigation", SchedulingPolicy::NORMAL, 0);
    add_process(sim, "control", SchedulingPolicy::NORMAL, 0);
    sim.add_task(in("navigation", "planner", 100.0, 10.0));
    sim.add_task(in("control", "controller", 0.01, 0.0005, 0.005));
    const auto report = sim.run(1.0);

    EXPECT_GT(report.task("controller").max_start_delay(), 0.001);
    EXPECT_LE(report.task("controller").max_start_delay(), 0.006);
}

// One thread for two tasks: b, released at 1 ms, waits for a's job to finish at 4 ms, and no job
// is preempted
TEST(TestExecutors, ASingleThreadedExecutorRunsOneJobAtATime)
{
    auto sim = one_core();
    add_process(sim, "node", SchedulingPolicy::FIFO, 50, 0, Executor::SINGLE_THREADED);
    sim.add_task(in("node", "a", 0.01, 0.004));
    sim.add_task(in("node", "b", 0.01, 0.004, 0.001));
    const auto report = sim.run(0.1);

    EXPECT_DOUBLE_EQ(time_of(report, "b", 0, TraceEventType::START), 0.004);
    EXPECT_DOUBLE_EQ(report.task("b").max_response(), 0.007);
    EXPECT_DOUBLE_EQ(report.task("a").max_response(), 0.004);
    for (const auto &event : report.trace)
    {
        EXPECT_NE(event.type, TraceEventType::PREEMPT) << event.time;
        EXPECT_EQ(event.process, "node");
    }
}

// The same tasks with a thread each, b's of higher priority: b preempts a at 1 ms
TEST(TestExecutors, AThreadPerTaskLetsAUrgentTaskPreempt)
{
    auto sim = one_core();
    add_process(sim, "node", SchedulingPolicy::FIFO, 50);
    sim.add_task(in("node", "a", 0.01, 0.004));
    sim.add_task(in("node", "b", 0.01, 0.004, 0.001, 60));
    const auto report = sim.run(0.1);

    EXPECT_DOUBLE_EQ(report.task("b").max_response(), 0.004);
    EXPECT_DOUBLE_EQ(time_of(report, "a", 0, TraceEventType::PREEMPT), 0.001);
    EXPECT_DOUBLE_EQ(report.task("a").max_response(), 0.008);
}

// Two processes on two cores run at the same time; on one core, one after the other
TEST(TestCores, ProcessesOnTwoCoresRunInParallel)
{
    StackSimulation sim;
    sim.add_core({"core0"});
    sim.add_core({"core1"});
    add_process(sim, "p0", SchedulingPolicy::FIFO, 10, 0, Executor::THREAD_PER_TASK, "core0");
    add_process(sim, "p1", SchedulingPolicy::FIFO, 10, 0, Executor::THREAD_PER_TASK, "core1");
    add_process(sim, "p2", SchedulingPolicy::FIFO, 10, 0, Executor::THREAD_PER_TASK, "core1");
    sim.add_task(in("p0", "a", 1.0, 0.5));
    sim.add_task(in("p1", "b", 1.0, 0.5));
    sim.add_task(in("p2", "c", 1.0, 0.25));
    const auto report = sim.run(1.0);

    EXPECT_DOUBLE_EQ(time_of(report, "a", 0, TraceEventType::FINISH), 0.5);
    EXPECT_DOUBLE_EQ(time_of(report, "b", 0, TraceEventType::FINISH), 0.5);
    EXPECT_DOUBLE_EQ(time_of(report, "c", 0, TraceEventType::FINISH), 0.75);
    EXPECT_EQ(report.task("a").core, "core0");
    EXPECT_EQ(report.task("c").core, "core1");
    EXPECT_NEAR(report.load("core0"), 0.5, 1e-12);
    EXPECT_NEAR(report.load("core1"), 0.75, 1e-12);
}
