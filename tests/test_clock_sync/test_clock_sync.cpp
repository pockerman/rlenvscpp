// Tests of clock correction: a ProcessClock corrected in pieces, a StackSimulation that applies a
// job's corrections when it finishes and releases by the corrected clock, the receive stamps of
// messages, and the NTP style synchronisation tasks. The expected times are worked out by hand in
// the comments.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/clock/tasks/clock_sync_client_task.h"
#include "bitsim/runtime/clock/tasks/clock_sync_request_task.h"
#include "bitsim/runtime/clock/tasks/clock_sync_server_task.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/clock/process_clock.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_registry.h"

#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::ClockConfig;
using bitsim::runtime::ClockCorrection;
using bitsim::runtime::ClockSyncClientConfig;
using bitsim::runtime::ClockSyncClientTask;
using bitsim::runtime::ClockSyncRequestConfig;
using bitsim::runtime::ClockSyncRequestTask;
using bitsim::runtime::ClockSyncServerTask;
using bitsim::runtime::ConstantExecutionTime;
using bitsim::runtime::Executor;
using bitsim::runtime::ProcessClock;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::Publisher;
using bitsim::runtime::SchedulingPolicy;
using bitsim::runtime::StackContext;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::Subscription;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskConfig;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TaskRegistry;
using bitsim::runtime::TopicConfig;
using bitsim::runtime::TraceEventType;

const auto TOLERANCE = 1.0e-9;
const auto REQUEST = std::string("/sync/request");
const auto RESPONSE = std::string("/sync/response");

// A process with its own core and clock
void add_process(StackSimulation &sim, const std::string &name, const std::string &core,
                 const ClockConfig &clock = {})
{
    ProcessConfig process{name, core, Executor::THREAD_PER_TASK, SchedulingPolicy::FIFO, 10, 0};
    process.clock = clock;
    sim.add_process(process);
}

TaskConfig task_in(const std::string &process, const std::string &name, real_t period,
                   real_t execution, real_t offset = 0.0,
                   const std::vector<std::string> &triggers = {})
{
    TaskConfig config;
    config.name = name;
    config.process = process;
    config.period = period;
    config.offset = offset;
    config.triggers = triggers;
    config.execution = std::make_shared<ConstantExecutionTime>(execution);
    return config;
}

// When the given job of a task was released; -1 if it was not
real_t release_of(const StackReport &report, const std::string &task, uint_t job)
{
    for (const auto &event : report.trace)
    {
        if (event.task == task && event.job == job && event.type == TraceEventType::RELEASE)
        {
            return event.time;
        }
    }
    return -1.0;
}

// Records its clock at each job, and corrects it in the jobs given
class Correcting final : public TaskBase
{
  public:
    explicit Correcting(std::map<uint_t, ClockCorrection> corrections = {})
        : corrections_(std::move(corrections))
    {
    }

    void setup(TaskContextBase &) override {}

    void run(TaskContextBase &context) override
    {
        nows.push_back(context.now());
        releases.push_back(context.release_time());
        const auto found = corrections_.find(context.job());
        if (found != corrections_.end())
        {
            context.correct_clock(found->second);
        }
    }

    std::vector<real_t> nows;
    std::vector<real_t> releases;

  private:
    std::map<uint_t, ClockCorrection> corrections_;
};

// Publishes its job's number
class Source final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override { out_ = context.advertise<uint_t>("/x"); }
    void run(TaskContextBase &context) override { context.publish(out_, context.job()); }

  private:
    Publisher<uint_t> out_;
};

// Keeps the receive stamps of what it reads
class Receiver final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override { in_ = context.subscribe<uint_t>("/x"); }

    void run(TaskContextBase &context) override
    {
        for (const auto &message : context.take(in_))
        {
            received.push_back(message.received);
        }
    }

    std::vector<real_t> received;

  private:
    Subscription<uint_t> in_;
};

// Corrects its clock in setup(), which it may not
class CorrectsInSetup final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override { context.correct_clock({0.001, 0.0}); }
    void run(TaskContextBase &) override {}
};

// A client and its timer in a process, which ask the server
void add_client(StackSimulation &sim, const std::string &process, real_t period, bool correct_rate)
{
    const auto client = "client_" + process;
    sim.add_task(task_in(process, "timer_" + process, period, 0.0),
                 std::make_shared<ClockSyncRequestTask>(ClockSyncRequestConfig{REQUEST, client}));
    sim.add_task(task_in(process, client, 0.0, 0.0, 0.0, {RESPONSE}),
                 std::make_shared<ClockSyncClientTask>(
                     ClockSyncClientConfig{RESPONSE, client, correct_rate}));
}

// A client in "drifting", on core1, and the server in "reference", on core0, with a perfect
// clock; the request and the response take the latencies given between the cores
StackSimulation synchronised(const ClockConfig &drifting, real_t period, bool correct_rate,
                             real_t request_latency, real_t response_latency)
{
    StackSimulation sim;
    sim.add_core({"core0"}).add_core({"core1"});
    add_process(sim, "reference", "core0");
    add_process(sim, "drifting", "core1", drifting);
    TopicConfig request{REQUEST};
    request.other_core_latency = request_latency;
    TopicConfig response{RESPONSE};
    response.other_core_latency = response_latency;
    sim.add_topic(request).add_topic(response);
    sim.add_task(task_in("reference", "server", 0.0, 0.0, 0.0, {REQUEST}),
                 std::make_shared<ClockSyncServerTask>(REQUEST, RESPONSE));
    add_client(sim, "drifting", period, correct_rate);
    return sim;
}

// How far a process's clock was from the true time at the end of the run
real_t error_at_end(const StackReport &report, const std::string &process)
{
    return report.process(process).clock.at(report.duration) - report.duration;
}

} // namespace

// A clock at 0 s and no drift, stepped by 10 ms at 1 s and sped up by 100 ppm: it shows 0.5 at
// 0.5 still, 1.01 at 1, and 1.01 + 1.0001 = 2.0101 at 2
TEST(TestProcessClock, ACorrectionStepsTheClockAndChangesItsRate)
{
    ProcessClock clock(ClockConfig{});
    clock.correct(1.0, {0.01, 100.0});
    EXPECT_NEAR(clock.at(0.5), 0.5, TOLERANCE);
    EXPECT_NEAR(clock.at(1.0), 1.01, TOLERANCE);
    EXPECT_NEAR(clock.at(2.0), 2.0101, TOLERANCE);
    EXPECT_NEAR(clock.when(2.0101), 2.0, TOLERANCE);
    EXPECT_NEAR(clock.drift_ppm(), 100.0, 1.0e-6);
    ASSERT_EQ(clock.corrections().size(), 1u);
    EXPECT_EQ(clock.corrections()[0].time, 1.0);
    EXPECT_EQ(clock.corrections()[0].correction.step, 0.01);
}

// Two corrections at one time add up; a drift of 1000 ppm taken out leaves a perfect rate
TEST(TestProcessClock, CorrectionsAtOneTimeAddUp)
{
    ProcessClock clock(ClockConfig{0.0, 1000.0, 0.0});
    // at 1 it shows 1.001; two steps of -0.5 ms bring it to 1
    clock.correct(1.0, {-0.0005, -500.0});
    clock.correct(1.0, {-0.0005, -500.0});
    EXPECT_NEAR(clock.at(1.0), 1.0, TOLERANCE);
    EXPECT_NEAR(clock.at(3.0), 3.0, TOLERANCE);
    EXPECT_NEAR(clock.at(0.5), 0.5005, TOLERANCE);
    EXPECT_EQ(clock.corrections().size(), 2u);
}

TEST(TestProcessClock, RejectsWhatCannotBe)
{
    ProcessClock clock(ClockConfig{});
    clock.correct(1.0, {0.001, 0.0});
    EXPECT_THROW(clock.correct(0.5, {0.001, 0.0}), std::invalid_argument);
    // a rate of -2e6 ppm would run the clock backwards
    EXPECT_THROW(clock.correct(2.0, {0.0, -2.0e6}), std::invalid_argument);
}

// A task of period 10 ms and 2 ms of execution steps its clock by 5 ms in job 0. At 0.002 the
// clock jumps from 0.002 to 0.007, so period 1, at 0.010 on the clock, comes at 0.005, and job 1
// reads 0.010 then; period 2 at 0.015. A second task of the process, offset 4 ms, had its first
// release at 0.004 on the clock: the jump passed it, so its job 0 is period 1, at 0.014 on the
// clock, 0.009. A task in another process is not moved
TEST(TestClockCorrection, ACorrectionTakesEffectWhenTheJobFinishes)
{
    StackSimulation sim;
    sim.add_core({"core0"}).add_core({"core1"});
    add_process(sim, "p", "core0");
    add_process(sim, "q", "core1");
    auto corrector = std::make_shared<Correcting>(std::map<uint_t, ClockCorrection>{{0, {0.005}}});
    sim.add_task(task_in("p", "corrector", 0.01, 0.002), corrector);
    sim.add_task(task_in("p", "later", 0.01, 0.0, 0.004), std::make_shared<Correcting>());
    sim.add_task(task_in("q", "other", 0.01, 0.0), std::make_shared<Correcting>());
    const auto report = sim.run(0.02);

    EXPECT_NEAR(release_of(report, "corrector", 1), 0.005, TOLERANCE);
    EXPECT_NEAR(release_of(report, "corrector", 2), 0.015, TOLERANCE);
    ASSERT_GE(corrector->nows.size(), 2u);
    EXPECT_NEAR(corrector->nows[1], 0.010, TOLERANCE);
    EXPECT_NEAR(corrector->releases[1], 0.010, TOLERANCE);
    EXPECT_NEAR(release_of(report, "later", 0), 0.009, TOLERANCE);
    EXPECT_NEAR(release_of(report, "later", 1), 0.019, TOLERANCE);
    EXPECT_NEAR(release_of(report, "other", 1), 0.010, TOLERANCE);
    EXPECT_NEAR(release_of(report, "other", 2), 0.020, TOLERANCE);

    // The report's clock says what it showed before the step and after
    const auto &clock = report.process("p").clock;
    EXPECT_NEAR(clock.at(0.001), 0.001, TOLERANCE);
    EXPECT_NEAR(clock.at(0.003), 0.008, TOLERANCE);
    EXPECT_EQ(report.process("q").clock.corrections().size(), 0u);
}

// A step of 25 ms at 0.002 takes the clock to 0.027: periods 1 and 2 are skipped, and period 3,
// at 0.030 on the clock, is job 1, at 0.005
TEST(TestClockCorrection, AStepForwardSkipsTheReleasesItJumpsOver)
{
    StackSimulation sim;
    sim.add_core({"core0"});
    add_process(sim, "p", "core0");
    auto corrector = std::make_shared<Correcting>(std::map<uint_t, ClockCorrection>{{0, {0.025}}});
    sim.add_task(task_in("p", "corrector", 0.01, 0.002), corrector);
    const auto report = sim.run(0.012);

    EXPECT_NEAR(release_of(report, "corrector", 1), 0.005, TOLERANCE);
    // period 4, at 0.040 on the clock, comes at 0.015, after the run
    EXPECT_EQ(release_of(report, "corrector", 2), -1.0);
    ASSERT_EQ(corrector->nows.size(), 2u);
    EXPECT_NEAR(corrector->nows[1], 0.030, TOLERANCE);
}

// A step of -5 ms at 0.002 takes the clock back to -0.003: period 1, at 0.010 on the clock, comes
// at 0.015
TEST(TestClockCorrection, AStepBackDelaysTheNextRelease)
{
    StackSimulation sim;
    sim.add_core({"core0"});
    add_process(sim, "p", "core0");
    auto corrector =
        std::make_shared<Correcting>(std::map<uint_t, ClockCorrection>{{0, {-0.005}}});
    sim.add_task(task_in("p", "corrector", 0.01, 0.002), corrector);
    const auto report = sim.run(0.02);

    EXPECT_NEAR(release_of(report, "corrector", 1), 0.015, TOLERANCE);
    ASSERT_EQ(corrector->nows.size(), 2u);
    EXPECT_NEAR(corrector->nows[1], 0.010, TOLERANCE);
}

// Corrections that move nothing leave the releases as they were: ten in 95 ms
TEST(TestClockCorrection, ACorrectionOfNothingReleasesAsBefore)
{
    std::map<uint_t, ClockCorrection> every_job;
    for (uint_t k = 0; k < 10; ++k)
    {
        every_job[k] = ClockCorrection{};
    }
    StackSimulation sim;
    sim.add_core({"core0"});
    add_process(sim, "p", "core0");
    sim.add_task(task_in("p", "corrector", 0.01, 0.002), std::make_shared<Correcting>(every_job));
    const auto report = sim.run(0.095);
    EXPECT_EQ(report.task("corrector").n_released, 10u);
}

TEST(TestClockCorrection, ATaskCorrectsItsClockOnlyInRun)
{
    StackSimulation sim;
    sim.add_core({"core0"});
    add_process(sim, "p", "core0");
    sim.add_task(task_in("p", "corrector", 0.01, 0.0), std::make_shared<CorrectsInSetup>());
    EXPECT_THROW(sim.run(0.01), std::logic_error);
}

// The subscriber's clock reads 3 ms at 0. A message published at 0.002, when the job finishes,
// arrives 1 ms later, at 0.003, which the subscriber's clock shows as 0.006
TEST(TestClockCorrection, AMessageCarriesTheSubscribersClockWhenItArrived)
{
    StackSimulation sim;
    sim.add_core({"core0"}).add_core({"core1"});
    add_process(sim, "pub", "core0");
    add_process(sim, "sub", "core1", ClockConfig{0.003, 0.0, 0.0});
    TopicConfig topic{"/x"};
    topic.other_core_latency = 0.001;
    sim.add_topic(topic);
    auto receiver = std::make_shared<Receiver>();
    sim.add_task(task_in("pub", "source", 0.01, 0.002), std::make_shared<Source>());
    sim.add_task(task_in("sub", "receiver", 0.0, 0.0, 0.0, {"/x"}), receiver);
    sim.run(0.015);
    ASSERT_EQ(receiver->received.size(), 2u);
    EXPECT_NEAR(receiver->received[0], 0.006, TOLERANCE);
    EXPECT_NEAR(receiver->received[1], 0.016, TOLERANCE);
}

// The client's clock is 4 ms ahead; both topics take 1 ms. Its clock passes 0 at 0, so the timer's
// first release is period 1, 0.1 on its clock, at 0.096: t1 = 0.1. The request arrives at 0.097,
// t2 = 0.097, the server answers at once, t3 = 0.097, and the answer arrives at 0.098, t4 =
// 0.102. theta = ((0.097 - 0.1) + (0.097 - 0.102)) / 2 = -0.004, delta = 0.002 - 0 = 0.002. The
// client steps the clock by -0.004 at once, and it is right from then on
TEST(TestClockSync, TheClientMeasuresAndStepsOutTheOffset)
{
    auto sim = synchronised(ClockConfig{0.004, 0.0, 0.0}, 0.1, false, 0.001, 0.001);
    const auto report = sim.run(0.15);

    const auto client = sim.task<ClockSyncClientTask>("client_drifting");
    ASSERT_EQ(client->measurements().size(), 1u);
    EXPECT_NEAR(client->measurements()[0].time, 0.102, TOLERANCE);
    EXPECT_NEAR(client->measurements()[0].offset, -0.004, TOLERANCE);
    EXPECT_NEAR(client->measurements()[0].delay, 0.002, TOLERANCE);
    EXPECT_NEAR(error_at_end(report, "drifting"), 0.0, TOLERANCE);
    EXPECT_NEAR(error_at_end(report, "reference"), 0.0, TOLERANCE);
}

// The request takes 2 ms and the answer none: t2 = t3 = 0.098, t4 = 0.102 on the client's clock
// at 0.098. theta = ((0.098 - 0.1) + (0.098 - 0.102)) / 2 = -0.003: half the asymmetry, 1 ms, is
// left on the clock
TEST(TestClockSync, AnAsymmetricPathBiasesTheOffsetByHalfTheDifference)
{
    auto sim = synchronised(ClockConfig{0.004, 0.0, 0.0}, 0.1, false, 0.002, 0.0);
    const auto report = sim.run(0.15);
    EXPECT_NEAR(sim.task<ClockSyncClientTask>("client_drifting")->measurements()[0].offset, -0.003,
                TOLERANCE);
    EXPECT_NEAR(error_at_end(report, "drifting"), 0.001, TOLERANCE);
}

// A clock 100 ppm fast, synchronised every second over topics that take no time. Steps alone
// leave it drifting: the clock is right after each step, and 100 us fast a second later, just
// before the next. Correcting the rate too takes the drift out: the second answer measures it
TEST(TestClockSync, CorrectingTheRateTakesTheDriftOut)
{
    const auto drifting = ClockConfig{0.0, 100.0, 0.0};
    auto steps = synchronised(drifting, 1.0, false, 0.0, 0.0);
    const auto stepped = steps.run(20.5);
    EXPECT_NEAR(stepped.process("drifting").clock.drift_ppm(), 100.0, 1.0e-6);
    // the last step was at about 20 s
    EXPECT_NEAR(error_at_end(stepped, "drifting"), 0.5 * 1.0e-4, 1.0e-7);

    auto rate = synchronised(drifting, 1.0, true, 0.0, 0.0);
    const auto corrected = rate.run(20.5);
    EXPECT_NEAR(corrected.process("drifting").clock.drift_ppm(), 0.0, 0.01);
    EXPECT_NEAR(error_at_end(corrected, "drifting"), 0.0, 1.0e-6);
}

// Clients answer only to answers to their own requests: two clients share a server
TEST(TestClockSync, TwoClientsShareAServer)
{
    StackSimulation sim;
    sim.add_core({"core0"}).add_core({"core1"});
    add_process(sim, "reference", "core0");
    add_process(sim, "a", "core1", ClockConfig{0.004, 0.0, 0.0});
    add_process(sim, "b", "core1", ClockConfig{-0.003, 0.0, 0.0});
    sim.add_task(task_in("reference", "server", 0.0, 0.0, 0.0, {REQUEST}),
                 std::make_shared<ClockSyncServerTask>(REQUEST, RESPONSE));
    add_client(sim, "a", 0.1, false);
    add_client(sim, "b", 0.1, false);
    const auto report = sim.run(0.35);
    EXPECT_NEAR(sim.task<ClockSyncClientTask>("client_a")->measurements()[0].offset, -0.004,
                TOLERANCE);
    EXPECT_NEAR(sim.task<ClockSyncClientTask>("client_b")->measurements()[0].offset, 0.003,
                TOLERANCE);
    EXPECT_NEAR(error_at_end(report, "a"), 0.0, TOLERANCE);
    EXPECT_NEAR(error_at_end(report, "b"), 0.0, TOLERANCE);
}

// The summary lists the clocks when one was corrected, and not otherwise: the first correction is
// at 0.098
TEST(TestClockSync, TheSummaryShowsTheClocksWhenOneWasCorrected)
{
    auto sim = synchronised(ClockConfig{0.004, 0.0, 0.0}, 0.1, false, 0.001, 0.001);
    EXPECT_EQ(sim.run(0.05).summary().find("corrections"), std::string::npos);
    const auto summary = sim.run(0.1).summary();
    EXPECT_NE(summary.find("corrections"), std::string::npos);
    EXPECT_NE(summary.find("drifting"), std::string::npos);
}

TEST(TestClockSync, TheRegistryBuildsTheTasks)
{
    const auto timer = TaskRegistry::create(
        "clock_sync_request", {{"request", REQUEST}, {"client", "c"}}, StackContext{});
    EXPECT_NE(std::dynamic_pointer_cast<ClockSyncRequestTask>(timer), nullptr);
    const auto client = TaskRegistry::create(
        "clock_sync_client", {{"response", RESPONSE}, {"client", "c"}, {"correct_rate", true}},
        StackContext{});
    EXPECT_NE(std::dynamic_pointer_cast<ClockSyncClientTask>(client), nullptr);
    const auto server = TaskRegistry::create(
        "clock_sync_server", {{"request", REQUEST}, {"response", RESPONSE}}, StackContext{});
    EXPECT_NE(std::dynamic_pointer_cast<ClockSyncServerTask>(server), nullptr);
    EXPECT_EQ(TaskRegistry::keys("clock_sync_client"),
              (std::vector<std::string>{"response", "client", "correct_rate"}));
    EXPECT_THROW(TaskRegistry::create("clock_sync_server", {{"request", REQUEST}}, StackContext{}),
                 std::invalid_argument);
    EXPECT_THROW(ClockSyncServerTask("", RESPONSE), std::invalid_argument);
    EXPECT_THROW(ClockSyncClientTask(ClockSyncClientConfig{RESPONSE, "", false}),
                 std::invalid_argument);
    EXPECT_THROW(ClockSyncRequestTask(ClockSyncRequestConfig{"", "c"}), std::invalid_argument);
}
