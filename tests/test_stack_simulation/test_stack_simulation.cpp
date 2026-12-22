// Tests of the stack simulation's core: periodic tasks with execution times on one core, scheduled
// FIFO or round-robin. The expected schedules are worked out by hand, most with response-time
// analysis, R = C + sum over higher priorities of ceil(R / T_j) C_j.

#include "bitsim/bitsim_types.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/diff_drive_tasks.h"
#include "bitsim/runtime/execution_time_base.h"
#include "bitsim/runtime/plant_base.h"
#include "bitsim/runtime/sensor_task.h"
#include "bitsim/sensors/messages/sensor_reading.h"
#include "bitsim/sensors/sensor_base.h"
#include "bitsim/sensors/sensor_manager.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::ClockConfig;
using bitsim::runtime::CoreConfig;
using bitsim::runtime::Message;
using bitsim::runtime::Publisher;
using bitsim::runtime::Subscription;
using bitsim::runtime::TopicConfig;
using bitsim::runtime::Executor;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::ConstantExecutionTime;
using bitsim::runtime::ExecutionTimeBase;
using bitsim::runtime::NormalExecutionTime;
using bitsim::runtime::ProcessClock;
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
    EXPECT_EQ(header, "time,event,task,job,process,core,topic");
    std::string first;
    std::getline(in, first);
    EXPECT_EQ(first, "0.000000000,release,controller,0,p_controller,core0,");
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

// add_cores() adds cores by name, and the add_ methods chain
TEST(TestCores, AddsCoresByNameAndChains)
{
    StackSimulation sim;
    sim.add_cores({"core0", "core1"})
        .add_process({"p0", "core0", Executor::THREAD_PER_TASK, SchedulingPolicy::FIFO, 10, 0})
        .add_process({"p1", "core1", Executor::THREAD_PER_TASK, SchedulingPolicy::FIFO, 10, 0})
        .add_task(in("p0", "a", 1.0, 0.5))
        .add_task(in("p1", "b", 1.0, 0.5));
    const auto report = sim.run(1.0);

    EXPECT_EQ(report.task("a").core, "core0");
    EXPECT_EQ(report.task("b").core, "core1");
}

// A core given twice, in the list or already added, is rejected, and then no core of the list is
// added: core1 can still be added after the failed calls
TEST(TestCores, RejectsACoreGivenTwice)
{
    StackSimulation sim;
    sim.add_core({"core0"});
    EXPECT_THROW(sim.add_cores({"core1", "core1"}), std::invalid_argument);
    EXPECT_THROW(sim.add_cores({"core1", "core0"}), std::invalid_argument);
    EXPECT_THROW(sim.add_core({"core0"}), std::invalid_argument);
    EXPECT_NO_THROW(sim.add_cores({"core1"}));
}

// ---------------------------------------------------------------------------
// Topics, messages and clocks
// ---------------------------------------------------------------------------

namespace
{

// Publishes its job's number on a topic
class Source final : public TaskBase
{
  public:
    explicit Source(std::string topic) : topic_(std::move(topic)) {}
    void setup(TaskContextBase &context) override { out_ = context.advertise<uint_t>(topic_); }
    void run(TaskContextBase &context) override { context.publish(out_, context.job()); }

  private:
    std::string topic_;
    Publisher<uint_t> out_;
};

// Reads a topic, every message or the latest, and publishes the sum of what it read on another,
// if it has one
class Relay final : public TaskBase
{
  public:
    Relay(std::string in, std::string out, bool latest) : in_(std::move(in)), out_(std::move(out)), latest_(latest) {}

    void setup(TaskContextBase &context) override
    {
        input_ = context.subscribe<uint_t>(in_);
        if (!out_.empty())
        {
            output_ = context.advertise<uint_t>(out_);
        }
    }

    void run(TaskContextBase &context) override
    {
        std::vector<Message<uint_t>> read;
        if (latest_)
        {
            if (const auto message = context.latest(input_))
            {
                read.push_back(*message);
            }
        }
        else
        {
            read = context.take(input_);
        }
        reads.push_back(read);
        uint_t sum = 0;
        for (const auto &message : read)
        {
            sum += message.value();
        }
        if (!out_.empty() && !read.empty())
        {
            context.publish(output_, sum);
        }
    }

    std::vector<std::vector<Message<uint_t>>> reads;

  private:
    std::string in_;
    std::string out_;
    bool latest_;
    Subscription<uint_t> input_;
    Publisher<uint_t> output_;
};

// A task of the given process, periodic or triggered
TaskConfig task_in(const std::string &process, const std::string &name, real_t period,
                   real_t execution, real_t offset = 0.0, std::vector<std::string> triggers = {})
{
    auto config = in(process, name, period, execution, offset);
    config.triggers = std::move(triggers);
    return config;
}

} // namespace

// A sensor every 10 ms (1 ms), a filter triggered by it (2 ms) and a controller at 5 ms past each
// 10 (1 ms), each on a core of its own, no latency. The filter reads the sensor's message at
// 10k + 1, 1 ms after its origin at 10k; it publishes at 10k + 3 with that origin, and the
// controller reads it at 10k + 5: 5 ms old
TEST(TestTopics, DataAgesAlongAChain)
{
    StackSimulation sim;
    for (const auto *core : {"core0", "core1", "core2"})
    {
        sim.add_core({core});
    }
    add_process(sim, "drivers", SchedulingPolicy::FIFO, 90, 0, Executor::THREAD_PER_TASK, "core0");
    add_process(sim, "estimation", SchedulingPolicy::FIFO, 80, 0, Executor::THREAD_PER_TASK, "core1");
    add_process(sim, "control", SchedulingPolicy::FIFO, 70, 0, Executor::THREAD_PER_TASK, "core2");
    auto controller = std::make_shared<Relay>("/pose", "", true);
    sim.add_task(task_in("drivers", "sensor", 0.01, 0.001), std::make_shared<Source>("/imu"));
    sim.add_task(task_in("estimation", "filter", 0.0, 0.002, 0.0, {"/imu"}),
                 std::make_shared<Relay>("/imu", "/pose", false));
    sim.add_task(task_in("control", "controller", 0.01, 0.001, 0.005), controller);
    const auto report = sim.run(0.1);

    const auto &imu = report.topic("/imu");
    const auto &pose = report.topic("/pose");
    EXPECT_EQ(imu.n_published, 10u);
    EXPECT_EQ(imu.n_delivered, 10u);
    EXPECT_EQ(report.task("filter").n_released, 10u);
    ASSERT_EQ(imu.ages.size(), 10u);
    for (const real_t age : imu.ages)
    {
        EXPECT_NEAR(age, 0.001, 1e-12);
    }
    ASSERT_EQ(pose.ages.size(), 10u);
    for (const real_t age : pose.ages)
    {
        EXPECT_NEAR(age, 0.005, 1e-12);
    }
    // the controller's reads carry the sensor's job number, and its origin
    ASSERT_EQ(controller->reads.size(), 10u);
    for (uint_t k = 0; k < 10; ++k)
    {
        ASSERT_EQ(controller->reads[k].size(), 1u);
        EXPECT_EQ(controller->reads[k][0].value(), k);
        EXPECT_NEAR(controller->reads[k][0].origin, 0.01 * k, 1e-12);
        EXPECT_NEAR(controller->reads[k][0].stamp, 0.01 * k + 0.001, 1e-12);
    }
}

// A message takes the time its subscriber's place gives: 0.1 ms within the process, 0.5 ms to
// another process on the core, 2 ms to another core
TEST(TestTopics, LatencyByWhereTheSubscriberIs)
{
    StackSimulation sim;
    sim.add_core({"core0"});
    sim.add_core({"core1"});
    sim.add_topic({"/data", 10, 0.0001, 0.0005, 0.002, 0.0});
    add_process(sim, "a", SchedulingPolicy::FIFO, 50, 0, Executor::THREAD_PER_TASK, "core0");
    add_process(sim, "b", SchedulingPolicy::FIFO, 50, 0, Executor::THREAD_PER_TASK, "core0");
    add_process(sim, "c", SchedulingPolicy::FIFO, 50, 0, Executor::THREAD_PER_TASK, "core1");
    sim.add_task(task_in("a", "source", 1.0, 0.0), std::make_shared<Source>("/data"));
    for (const auto *process : {"a", "b", "c"})
    {
        sim.add_task(task_in(process, std::string("reader_") + process, 0.0, 0.0, 0.0, {"/data"}),
                     std::make_shared<Relay>("/data", "", false));
    }
    const auto report = sim.run(0.5);

    EXPECT_DOUBLE_EQ(time_of(report, "reader_a", 0, TraceEventType::DELIVER), 0.0001);
    EXPECT_DOUBLE_EQ(time_of(report, "reader_b", 0, TraceEventType::DELIVER), 0.0005);
    EXPECT_DOUBLE_EQ(time_of(report, "reader_c", 0, TraceEventType::DELIVER), 0.002);
    EXPECT_DOUBLE_EQ(report.topic("/data").max_latency(), 0.002);
    EXPECT_EQ(report.topic("/data").n_delivered, 3u);
}

// A job reads when it starts and publishes when it finishes, even if it was preempted: low
// starts at 0, is preempted from 1 to 3 and finishes at 5, and publishes then
TEST(TestTopics, AJobPublishesWhenItFinishes)
{
    auto sim = one_core();
    sim.add_task(periodic(sim, "low", 10.0, 3.0, 1), std::make_shared<Source>("/out"));
    sim.add_task(periodic(sim, "high", 10.0, 2.0, 2, 1.0));
    const auto report = sim.run(9.0);

    EXPECT_DOUBLE_EQ(time_of(report, "low", 0, TraceEventType::PUBLISH), 5.0);
    EXPECT_EQ(report.topic("/out").n_published, 1u);
    EXPECT_EQ(report.topic("/out").n_delivered, 0u);
}

// A source every ms and a reader every 10 ms, with queues of 3: each take() has the newest 3, and
// 7 of every 10 are dropped
TEST(TestTopics, AFullQueueDropsTheOldest)
{
    auto sim = one_core();
    sim.add_topic({"/fast", 3});
    auto reader = std::make_shared<Relay>("/fast", "", false);
    sim.add_task(periodic(sim, "source", 0.001, 0.0, 2), std::make_shared<Source>("/fast"));
    sim.add_task(periodic(sim, "reader", 0.01, 0.0, 1, 0.0095), reader);
    const auto report = sim.run(0.05);

    ASSERT_EQ(reader->reads.size(), 5u);
    for (uint_t k = 0; k < 5; ++k)
    {
        // read at 10k + 9.5 ms: the messages of 10k + 7, 8 and 9 ms
        ASSERT_EQ(reader->reads[k].size(), 3u) << k;
        EXPECT_EQ(reader->reads[k][0].value(), 10 * k + 7);
        EXPECT_EQ(reader->reads[k][2].value(), 10 * k + 9);
    }
    EXPECT_EQ(report.topic("/fast").n_dropped, 35u);
}

// latest() hands over the newest message and keeps it: read again with nothing new, it is the same
TEST(TestTopics, TheLatestMessageStays)
{
    auto sim = one_core();
    auto reader = std::make_shared<Relay>("/slow", "", true);
    sim.add_task(periodic(sim, "source", 0.1, 0.0, 2), std::make_shared<Source>("/slow"));
    sim.add_task(periodic(sim, "reader", 0.03, 0.0, 1, 0.01), reader);
    const auto report = sim.run(0.2);

    // reads at 10, 40, 70 ms see message 0; at 100 ms, released with message 1, message 1 (the
    // source's job at 100 ms runs first, at its higher priority); at 130, 160, 190 ms message 1
    ASSERT_EQ(reader->reads.size(), 7u);
    const std::vector<uint_t> expected{0, 0, 0, 1, 1, 1, 1};
    for (uint_t k = 0; k < expected.size(); ++k)
    {
        ASSERT_EQ(reader->reads[k].size(), 1u) << k;
        EXPECT_EQ(reader->reads[k][0].value(), expected[k]) << k;
    }
    // a message read again is older the second time
    const auto &ages = report.topic("/slow").ages;
    EXPECT_NEAR(ages[0], 0.01, 1e-12);
    EXPECT_NEAR(ages[2], 0.07, 1e-12);
    EXPECT_EQ(report.topic("/slow").n_dropped, 0u);
}

// With a loss of 30 %, about 300 of 1000 messages are lost; the same seed loses the same ones
TEST(TestTopics, ATopicLosesMessages)
{
    const auto run = [](uint_t seed)
    {
        StackSimulation sim(StackSimulationOptions{seed, true});
        sim.add_core({CORE});
        sim.add_topic({"/radio", 10, 0.0, 0.0, 0.0, 0.3});
        add_process(sim, "a", SchedulingPolicy::FIFO, 2);
        add_process(sim, "b", SchedulingPolicy::FIFO, 1);
        sim.add_task(task_in("a", "source", 0.01, 0.0), std::make_shared<Source>("/radio"));
        sim.add_task(task_in("b", "reader", 0.0, 0.0, 0.0, {"/radio"}),
                     std::make_shared<Relay>("/radio", "", false));
        return sim.run(9.995);
    };
    const auto first = run(1);
    const auto &radio = first.topic("/radio");
    EXPECT_EQ(radio.n_published, 1000u);
    EXPECT_EQ(radio.n_lost + radio.n_delivered, 1000u);
    EXPECT_NEAR(static_cast<real_t>(radio.n_lost), 300.0, 45.0);
    EXPECT_EQ(first.task("reader").n_released, radio.n_delivered);
    EXPECT_EQ(run(1).topic("/radio").n_lost, radio.n_lost);
    EXPECT_NE(run(2).topic("/radio").n_lost, radio.n_lost);
}

// A clock 2 ms ahead that runs 1000 ppm fast: c(t) = 0.002 + 1.001 t. A task every 100 ms of that
// clock is released when it reads 0.1, 0.2, ...: at (0.1 k - 0.002) / 1.001, and its messages are
// stamped with what the clock reads then
TEST(TestClocks, ADriftingClockReleasesAndStamps)
{
    StackSimulation sim;
    sim.add_core({CORE});
    ProcessConfig process{"drifting", CORE, Executor::THREAD_PER_TASK, SchedulingPolicy::FIFO, 10, 0};
    process.clock = ClockConfig{0.002, 1000.0, 0.0};
    sim.add_process(process);
    add_process(sim, "reader", SchedulingPolicy::FIFO, 5);
    auto reader = std::make_shared<Relay>("/stamped", "", false);
    sim.add_task(task_in("drifting", "source", 0.1, 0.0), std::make_shared<Source>("/stamped"));
    sim.add_task(task_in("reader", "reader", 0.0, 0.0, 0.0, {"/stamped"}), reader);
    const auto report = sim.run(0.5);

    // the clock reads 0.002 at 0: its first release is at 0.1
    for (uint_t k = 1; k <= 4; ++k)
    {
        const real_t release = (0.1 * static_cast<real_t>(k) - 0.002) / 1.001;
        EXPECT_NEAR(time_of(report, "source", k - 1, TraceEventType::RELEASE), release, 1e-9) << k;
        ASSERT_GE(reader->reads.size(), k);
        EXPECT_NEAR(reader->reads[k - 1][0].stamp, 0.1 * static_cast<real_t>(k), 1e-9) << k;
        EXPECT_NEAR(reader->reads[k - 1][0].origin, release, 1e-9) << k;
    }
}

// A clock with a read jitter of 1 ms: stamps scatter around the clock's time, within a few
// standard deviations, and the same seed gives the same stamps
TEST(TestClocks, AJitteryClockScattersTheStamps)
{
    const auto stamps = [](uint_t seed)
    {
        StackSimulation sim(StackSimulationOptions{seed, true});
        sim.add_core({CORE});
        ProcessConfig process{"jittery", CORE, Executor::THREAD_PER_TASK, SchedulingPolicy::FIFO, 10, 0};
        process.clock = ClockConfig{0.0, 0.0, 0.001};
        sim.add_process(process);
        add_process(sim, "reader", SchedulingPolicy::FIFO, 5);
        auto reader = std::make_shared<Relay>("/stamped", "", false);
        sim.add_task(task_in("jittery", "source", 0.01, 0.0), std::make_shared<Source>("/stamped"));
        sim.add_task(task_in("reader", "reader", 0.0, 0.0, 0.0, {"/stamped"}), reader);
        sim.run(0.995);
        std::vector<real_t> errors;
        for (const auto &read : reader->reads)
        {
            errors.push_back(read[0].stamp - read[0].origin);
        }
        return errors;
    };
    const auto errors = stamps(3);
    ASSERT_EQ(errors.size(), 100u);
    real_t sum_of_squares = 0.0;
    for (const real_t error : errors)
    {
        EXPECT_LT(std::abs(error), 0.005);
        sum_of_squares += error * error;
    }
    EXPECT_NEAR(std::sqrt(sum_of_squares / 100.0), 0.001, 0.0003);
    EXPECT_EQ(stamps(3), errors);
}

namespace
{
// A clock 2 ms ahead that runs 1000 ppm fast shows c(t) = 0.002 + 1.001 t, and shows c at
// t = (c - 0.002) / 1.001. Without jitter a reading is what it shows
TEST(TestClocks, AProcessClockAndItsInverse)
{
    const ProcessClock clock(ClockConfig{0.002, 1000.0, 0.0});
    std::mt19937_64 generator(1);
    EXPECT_NEAR(clock.at(0.0), 0.002, 1e-15);
    EXPECT_NEAR(clock.at(1.0), 1.003, 1e-12);
    EXPECT_NEAR(clock.when(1.003), 1.0, 1e-12);
    EXPECT_NEAR(clock.when(clock.at(0.37)), 0.37, 1e-12);
    EXPECT_DOUBLE_EQ(clock.read(0.5, generator), clock.at(0.5));
}

// Uses a topic in the wrong place, or with another type
class Misuse final : public TaskBase
{
  public:
    enum class What
    {
        SUBSCRIBE_IN_RUN,
        PUBLISH_IN_SETUP,
        WRONG_TYPE
    };
    explicit Misuse(What what) : what_(what) {}

    void setup(TaskContextBase &context) override
    {
        if (what_ == What::WRONG_TYPE)
        {
            context.subscribe<double>("/numbers");
        }
        if (what_ == What::PUBLISH_IN_SETUP)
        {
            context.publish(context.advertise<uint_t>("/numbers"), uint_t{1});
        }
    }
    void run(TaskContextBase &context) override
    {
        if (what_ == What::SUBSCRIBE_IN_RUN)
        {
            context.subscribe<uint_t>("/numbers");
        }
    }

  private:
    What what_;
};
} // namespace

TEST(TestTopics, RejectsWhatCannotBe)
{
    const auto run_with = [](Misuse::What what)
    {
        auto sim = one_core();
        sim.add_task(periodic(sim, "source", 0.01, 0.0, 2), std::make_shared<Source>("/numbers"));
        sim.add_task(periodic(sim, "misuse", 0.01, 0.0, 1), std::make_shared<Misuse>(what));
        sim.run(0.02);
    };
    EXPECT_THROW(run_with(Misuse::What::SUBSCRIBE_IN_RUN), std::logic_error);
    EXPECT_THROW(run_with(Misuse::What::PUBLISH_IN_SETUP), std::logic_error);
    EXPECT_THROW(run_with(Misuse::What::WRONG_TYPE), std::invalid_argument);

    auto sim = one_core();
    EXPECT_THROW(sim.add_topic({""}), std::invalid_argument);
    EXPECT_THROW(sim.add_topic({"/t", 0}), std::invalid_argument);
    EXPECT_THROW(sim.add_topic({"/t", 10, -0.001}), std::invalid_argument);
    EXPECT_THROW(sim.add_topic({"/t", 10, 0.0, 0.0, 0.0, 1.0}), std::invalid_argument);
    sim.add_topic({"/t"});
    EXPECT_THROW(sim.add_topic({"/t"}), std::invalid_argument);

    add_process(sim, "p", SchedulingPolicy::FIFO, 1);
    // periodic and triggered, or neither
    EXPECT_THROW(sim.add_task(task_in("p", "both", 0.01, 0.0, 0.0, {"/t"})), std::invalid_argument);
    EXPECT_THROW(sim.add_task(task_in("p", "neither", 0.0, 0.0)), std::invalid_argument);
    EXPECT_THROW(sim.add_task(task_in("p", "unnamed", 0.0, 0.0, 0.0, {""})),
                 std::invalid_argument);
    // a trigger may name a topic before it is added
    sim.add_task(task_in("p", "triggered", 0.0, 0.0, 0.0, {"/later"}));
    sim.add_topic({"/later", 2});

    ProcessConfig backwards{"backwards", CORE, Executor::THREAD_PER_TASK, SchedulingPolicy::FIFO, 1, 0};
    backwards.clock = ClockConfig{0.0, -1.0e6, 0.0};
    EXPECT_THROW(sim.add_process(backwards), std::invalid_argument);
    backwards.clock = ClockConfig{0.0, 0.0, -0.001};
    EXPECT_THROW(sim.add_process(backwards), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// The plant
// ---------------------------------------------------------------------------

namespace
{

using bitsim::control::cmds::DiffDriveVelocityCmd;
using bitsim::runtime::DiffDriveCommandTask;
using bitsim::runtime::DiffDriveInterfaceBase;
using bitsim::runtime::DiffDriveOdometryTask;
using bitsim::runtime::PlantBase;
using bitsim::runtime::SensorTask;
using bitsim::sensors::SensorReading;

// A robot on a line: it moves along x at the commanded speed, in the plant's steps. Its odometry
// is exact
class LineRobot final : public DiffDriveInterfaceBase
{
  public:
    bitsim::sensors::SensorManager &sensors() override { return sensors_; }
    void set_velocity(real_t v, real_t /*omega*/) override { speed = v; }
    Pose odometry() const override { return Pose{x, 0.0, 0.0}; }

    real_t x{0.0};
    real_t speed{0.0};

  private:
    bitsim::sensors::SensorManager sensors_;
};

// The plant of a LineRobot, which counts its time
class LinePlant final : public PlantBase
{
  public:
    explicit LinePlant(std::shared_ptr<LineRobot> robot) : robot_(std::move(robot)) {}

    void step(real_t h) override;

    real_t time{0.0};
    uint_t n_steps{0};

  private:
    std::shared_ptr<LineRobot> robot_;
};

void LinePlant::step(real_t h)
{
    robot_->x += robot_->speed * h;
    time += h;
    ++n_steps;
}

// A sensor that reads the plant's time
class PlantClockSensor final : public bitsim::sensors::SensorBase
{
  public:
    explicit PlantClockSensor(std::shared_ptr<const LinePlant> plant)
        : SensorBase("PlantClockSensor", "clock"), plant_(std::move(plant))
    {
    }

    void init() override { enable(); }
    const std::vector<real_t> &read_values() override;
    std::string backend_type_str() const override { return "TEST"; }
    std::string sensor_units() const override { return "s"; }

  private:
    std::shared_ptr<const LinePlant> plant_;
};

const std::vector<real_t> &PlantClockSensor::read_values()
{
    values_.assign(1, plant_->time);
    return values_;
}

// Keeps every message of type T on a topic
template <typename T> class Recorder final : public TaskBase
{
  public:
    explicit Recorder(std::string topic) : topic_(std::move(topic)) {}

    void setup(TaskContextBase &context) override { input_ = context.subscribe<T>(topic_); }
    void run(TaskContextBase &context) override;

    std::vector<T> values;

  private:
    std::string topic_;
    bitsim::runtime::Subscription<T> input_;
};

template <typename T> void Recorder<T>::run(TaskContextBase &context)
{
    for (const auto &message : context.take(input_))
    {
        values.push_back(message.value());
    }
}

// Commands a speed of 1 m/s at every job
class SpeedController final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override { context.publish(command_, {1.0, 0.0}); }

  private:
    bitsim::runtime::Publisher<DiffDriveVelocityCmd> command_;
};

void SpeedController::setup(TaskContextBase &context)
{
    command_ = context.advertise<DiffDriveVelocityCmd>("/cmd_vel");
}

struct LineWorld
{
    std::shared_ptr<LineRobot> robot{std::make_shared<LineRobot>()};
    std::shared_ptr<LinePlant> plant{std::make_shared<LinePlant>(robot)};
};

} // namespace

// The plant steps every 1 ms; a sensor task every 2.5 ms reads it when its jobs start, at 0, 2.5,
// 5 and 7.5 ms: the plant has then been advanced to the last step at or before, 0, 2, 5 and 7 ms
TEST(TestPlant, ASensorReadsThePlantAsItWasWhenTheJobStarts)
{
    LineWorld world;
    StackSimulation sim;
    sim.add_core({CORE}).set_plant(world.plant, 0.001);
    add_process(sim, "drivers", SchedulingPolicy::FIFO, 10);
    auto recorder = std::make_shared<Recorder<SensorReading>>("/clock");
    sim.add_task(in("drivers", "clock_driver", 0.0025, 0.0),
                 std::make_shared<SensorTask>(std::make_shared<PlantClockSensor>(world.plant),
                                              "/clock"))
        .add_task(task_in("drivers", "recorder", 0.0, 0.0, 0.0, {"/clock"}), recorder);
    sim.run_until(0.009);

    const std::vector<real_t> expected{0.0, 0.002, 0.005, 0.007};
    ASSERT_EQ(recorder->values.size(), expected.size());
    for (uint_t i = 0; i < expected.size(); ++i)
    {
        EXPECT_NEAR(recorder->values[i].values.at(0), expected[i], 1e-12) << i;
    }
    // and at the end it is advanced to 9 ms
    EXPECT_EQ(world.plant->n_steps, 9u);
}

// A controller every 10 ms computes for 2 ms and commands 1 m/s, which leaves at 2 ms. The motor
// driver, triggered by it, applies it at once, or 0.5 ms later from another core. Either way the
// command acts from the plant's step in which it arrives, the one from 2 ms, so at 10 ms the robot
// has gone 1 m/s x 8 ms = 8 mm
TEST(TestPlant, ACommandActsFromTheStepInWhichItArrives)
{
    for (const bool other_core : {false, true})
    {
        LineWorld world;
        StackSimulation sim;
        sim.add_cores({"core0", "core1"}).set_plant(world.plant, 0.001);
        sim.add_topic({"/cmd_vel", 10, 0.0, 0.0, 0.0005, 0.0});
        add_process(sim, "control", SchedulingPolicy::FIFO, 10);
        add_process(sim, "motors", SchedulingPolicy::FIFO, 20, 0, Executor::THREAD_PER_TASK,
                    other_core ? "core1" : CORE);
        auto driver = std::make_shared<DiffDriveCommandTask>(world.robot, "/cmd_vel");
        sim.add_task(in("control", "controller", 0.010, 0.002), std::make_shared<SpeedController>())
            .add_task(task_in("motors", "motor_driver", 0.0, 0.0, 0.0, {"/cmd_vel"}), driver);
        const auto report = sim.run(0.010);

        EXPECT_NEAR(time_of(report, "motor_driver", 0, TraceEventType::START),
                    other_core ? 0.0025 : 0.002, 1e-12);
        EXPECT_EQ(driver->n_applied(), 1u);
        EXPECT_NEAR(world.robot->x, 0.008, 1e-12) << other_core;
    }
}

// The odometry every 5 ms reads where the robot is, moving at 1 m/s from the start: 0, 5 and 10 mm
TEST(TestPlant, TheOdometryReadsTheEncoders)
{
    LineWorld world;
    world.robot->speed = 1.0;
    StackSimulation sim;
    sim.add_core({CORE}).set_plant(world.plant, 0.001);
    add_process(sim, "drivers", SchedulingPolicy::FIFO, 10);
    auto recorder = std::make_shared<Recorder<DiffDriveInterfaceBase::Pose>>("/odom");
    sim.add_task(in("drivers", "odometry", 0.005, 0.0),
                 std::make_shared<DiffDriveOdometryTask>(world.robot, "/odom"))
        .add_task(task_in("drivers", "recorder", 0.0, 0.0, 0.0, {"/odom"}), recorder);
    sim.run_until(0.011);

    ASSERT_EQ(recorder->values.size(), 3u);
    for (uint_t i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(recorder->values[i].x, 0.005 * static_cast<real_t>(i), 1e-12) << i;
    }
}

TEST(TestPlant, RejectsWhatCannotBe)
{
    LineWorld world;
    StackSimulation sim;
    sim.add_core({CORE});
    EXPECT_THROW(sim.set_plant(nullptr, 0.001), std::invalid_argument);
    EXPECT_THROW(sim.set_plant(world.plant, 0.0), std::invalid_argument);
    sim.set_plant(world.plant, 0.001);
    EXPECT_THROW(sim.set_plant(world.plant, 0.001), std::invalid_argument);
    sim.run_until(0.001);
    EXPECT_THROW(sim.set_plant(std::make_shared<LinePlant>(world.robot), 0.001), std::logic_error);

    EXPECT_THROW(SensorTask(nullptr, "/x"), std::invalid_argument);
    EXPECT_THROW(SensorTask(std::make_shared<PlantClockSensor>(world.plant), ""),
                 std::invalid_argument);
    EXPECT_THROW(DiffDriveCommandTask(nullptr, "/cmd_vel"), std::invalid_argument);
    EXPECT_THROW(DiffDriveOdometryTask(world.robot, ""), std::invalid_argument);
}
