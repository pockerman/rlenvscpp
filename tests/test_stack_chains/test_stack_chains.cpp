// Tests of chains: StackSimulation::add_chain(), the "chains" of a stack file, and the end-to-end
// latency and data age of ChainStats. The expected values are worked out by hand in the comments.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/chain_config.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_registry.h"

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::ChainConfig;
using bitsim::runtime::StackContext;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::StackSimulationOptions;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TaskRegistry;
using json = nlohmann::json;

const auto NO_CONTEXT = StackContext{};
const auto OPTIONS = StackSimulationOptions{};
const auto TOLERANCE = 1.0e-12;

// Reads its inputs, every message queued ("all") or the latest only, and publishes a number on its
// output if it read something; with no inputs it always publishes, and with no output it only
// reads
class Relay final : public TaskBase
{
  public:
    Relay(std::vector<std::string> inputs, std::string output, bool read_all)
        : input_names_(std::move(inputs)), output_name_(std::move(output)), read_all_(read_all)
    {
    }

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    std::vector<std::string> input_names_;
    std::string output_name_;
    bool read_all_;
    std::vector<bitsim::runtime::Subscription<real_t>> inputs_;
    bitsim::runtime::Publisher<real_t> output_;
};

void Relay::setup(TaskContextBase &context)
{
    for (const auto &name : input_names_)
    {
        inputs_.push_back(context.subscribe<real_t>(name));
    }
    if (!output_name_.empty())
    {
        output_ = context.advertise<real_t>(output_name_);
    }
}

void Relay::run(TaskContextBase &context)
{
    bool read = inputs_.empty();
    for (const auto &input : inputs_)
    {
        if (read_all_)
        {
            read = !context.take(input).empty() || read;
        }
        else
        {
            read = context.latest(input).has_value() || read;
        }
    }
    if (read && !output_name_.empty())
    {
        context.publish(output_, 1.0);
    }
}

void register_relay()
{
    TaskRegistry::register_type(
        "relay", {[](const json &task, const StackContext &)
                  {
                      return std::make_shared<Relay>(
                          task.value("inputs", std::vector<std::string>{}),
                          task.value("output", std::string{}), task.value("read", "latest") == "all");
                  },
                  {"inputs", "output", "read"}});
}

// Four tasks, each in its own process on its own core, FIFO, topics with no latency: a sensor
// every 10 ms for 1 ms publishes /a; a filter, triggered by /a, 2 ms, publishes /b; a controller
// every 20 ms for 1 ms reads the latest /b and publishes /c; a motor driver, triggered by /c,
// 0.5 ms, reads it. The chain /a, /b, /c.
const auto UNDERSAMPLED = json::parse(R"({
  "cores": ["c0", "c1", "c2", "c3"],
  "processes": [
    {"name": "p0", "core": "c0", "policy": "FIFO", "priority": 50},
    {"name": "p1", "core": "c1", "policy": "FIFO", "priority": 50},
    {"name": "p2", "core": "c2", "policy": "FIFO", "priority": 50},
    {"name": "p3", "core": "c3", "policy": "FIFO", "priority": 50}
  ],
  "tasks": [
    {"name": "sensor", "process": "p0", "type": "relay", "output": "/a", "period": 0.01,
     "priority": 50, "execution": {"constant": 0.001}},
    {"name": "filter", "process": "p1", "type": "relay", "inputs": ["/a"], "output": "/b",
     "triggers": ["/a"], "priority": 50, "execution": {"constant": 0.002}},
    {"name": "controller", "process": "p2", "type": "relay", "inputs": ["/b"], "output": "/c",
     "period": 0.02, "priority": 50, "execution": {"constant": 0.001}},
    {"name": "motor", "process": "p3", "type": "relay", "inputs": ["/c"], "triggers": ["/c"],
     "priority": 50, "execution": {"constant": 0.0005}}
  ],
  "chains": [
    {"name": "sensor_to_motor", "topics": ["/a", "/b", "/c"]}
  ]
})");

// A sensor every 10 ms for 1 ms publishes /a; a filter every 20 ms for 1 ms takes every /a queued
// and publishes /b; an end task triggered by /b reads it
const auto QUEUED = json::parse(R"({
  "cores": ["c0", "c1", "c2"],
  "processes": [
    {"name": "p0", "core": "c0", "policy": "FIFO", "priority": 50},
    {"name": "p1", "core": "c1", "policy": "FIFO", "priority": 50},
    {"name": "p2", "core": "c2", "policy": "FIFO", "priority": 50}
  ],
  "tasks": [
    {"name": "sensor", "process": "p0", "type": "relay", "output": "/a", "period": 0.01,
     "priority": 50, "execution": {"constant": 0.001}},
    {"name": "filter", "process": "p1", "type": "relay", "inputs": ["/a"], "output": "/b",
     "read": "all", "period": 0.02, "priority": 50, "execution": {"constant": 0.001}},
    {"name": "end", "process": "p2", "type": "relay", "inputs": ["/b"], "triggers": ["/b"],
     "priority": 50, "execution": {"constant": 0.001}}
  ],
  "chains": [
    {"name": "queued", "topics": ["/a", "/b"]}
  ]
})");

class StackChainsTest : public ::testing::Test
{
  protected:
    static void SetUpTestSuite() { register_relay(); }

    // The stack with its chains replaced
    static json with_chains(json stack, const json &chains)
    {
        stack["chains"] = chains;
        return stack;
    }
};

void expect_values(const std::vector<real_t> &values, const std::vector<real_t> &expected)
{
    ASSERT_EQ(values.size(), expected.size());
    for (uint_t i = 0; i < values.size(); ++i)
    {
        EXPECT_NEAR(values[i], expected[i], TOLERANCE) << "value " << i;
    }
}

TEST_F(StackChainsTest, AReadingOvertakenIsActedOnWithTheNextOne)
{
    // The sensor's readings come from 0, 10, 20, 30, 40 ms (published 1 ms later, 5 of them by
    // 45 ms), the filter's /b from them at 3, 13, 23, 33, 43 ms. The controller reads nothing at
    // 0 ms and publishes nothing; at 20 ms it reads the latest /b, from the reading of 10 ms, and
    // publishes /c at 21 ms, which the motor reads at 21 ms: a data age of 11 ms. That end acts
    // on the readings of 0 and 10 ms, waited 21 and 11 ms; the one of 20 ms is newer. At 40 ms
    // the same again, from the reading of 30 ms: an age of 11 ms; latencies of 21 and 11 ms.
    auto sim = StackSimulation::from_json(UNDERSAMPLED, NO_CONTEXT, OPTIONS);
    const auto chain = sim.run(0.045).chain("sensor_to_motor");

    EXPECT_EQ(chain.topics, (std::vector<std::string>{"/a", "/b", "/c"}));
    EXPECT_EQ(chain.n_entered, 5u);
    EXPECT_EQ(chain.n_ends, 2u);
    expect_values(chain.ages, {0.011, 0.011});
    expect_values(chain.latencies, {0.021, 0.011, 0.021, 0.011});
    EXPECT_NEAR(chain.mean_latency(), 0.016, TOLERANCE);
    EXPECT_NEAR(chain.max_latency(), 0.021, TOLERANCE);
    EXPECT_NEAR(chain.max_age(), 0.011, TOLERANCE);
    // Sorted 11, 11, 21, 21 ms: the half is the 2nd, three quarters the 3rd
    EXPECT_NEAR(chain.latency_percentile(0.5), 0.011, TOLERANCE);
    EXPECT_NEAR(chain.latency_percentile(0.75), 0.021, TOLERANCE);
}

TEST_F(StackChainsTest, AJobThatReadsAQueuePassesOnItsOldestAndNewestReading)
{
    // At 20 ms the filter takes the readings of 0 and 10 ms, published at 1 and 11 ms, and
    // publishes /b at 21 ms, read then: a data age from the oldest, 21 ms, and latencies of 21
    // and 11 ms. The reading of 20 ms, published at 21 ms, is not acted on by 25 ms
    auto sim = StackSimulation::from_json(QUEUED, NO_CONTEXT, OPTIONS);
    const auto chain = sim.run(0.025).chain("queued");

    EXPECT_EQ(chain.n_entered, 3u);
    EXPECT_EQ(chain.n_ends, 1u);
    expect_values(chain.ages, {0.021});
    expect_values(chain.latencies, {0.021, 0.011});
}

TEST_F(StackChainsTest, ChainsOfOneStackAreFollowedApart)
{
    // The chain /b, /c of the undersampled stack starts at the filter: a reading of /b comes from
    // the reading of /a behind it, so the ends of 21 and 41 ms have the same ages as the long
    // chain; the readings of /b from 0 and 10 ms (3 and 13 ms) are acted on at 21 ms
    const auto stack = with_chains(UNDERSAMPLED, json::parse(R"([
        {"name": "long", "topics": ["/a", "/b", "/c"]},
        {"name": "short", "topics": ["/b", "/c"]}
    ])"));
    auto sim = StackSimulation::from_json(stack, NO_CONTEXT, OPTIONS);
    const auto report = sim.run(0.045);

    EXPECT_EQ(report.chains.size(), 2u);
    expect_values(report.chain("short").ages, {0.011, 0.011});
    expect_values(report.chain("short").latencies, report.chain("long").latencies);
    EXPECT_EQ(report.chain("short").n_entered, 5u);
}

TEST_F(StackChainsTest, ASummaryShowsTheChains)
{
    auto sim = StackSimulation::from_json(UNDERSAMPLED, NO_CONTEXT, OPTIONS);
    const auto summary = sim.run(0.045).summary();

    EXPECT_NE(summary.find("chain "), std::string::npos);
    EXPECT_NE(summary.find("sensor_to_motor"), std::string::npos);
}

TEST_F(StackChainsTest, AReportWithoutChainsSummarisesAsBefore)
{
    const auto stack = with_chains(UNDERSAMPLED, json::array());
    auto sim = StackSimulation::from_json(stack, NO_CONTEXT, OPTIONS);
    const auto report = sim.run(0.045);

    EXPECT_TRUE(report.chains.empty());
    EXPECT_EQ(report.summary().find("chain "), std::string::npos);
    EXPECT_THROW(report.chain("sensor_to_motor"), std::out_of_range);
}

TEST_F(StackChainsTest, AChainIsCheckedWhenItIsAdded)
{
    StackSimulation sim;
    sim.add_chain({"ok", {"/a", "/b"}});

    EXPECT_THROW(sim.add_chain({"", {"/a", "/b"}}), std::invalid_argument);
    EXPECT_THROW(sim.add_chain({"ok", {"/a", "/b"}}), std::invalid_argument);
    EXPECT_THROW(sim.add_chain({"one", {"/a"}}), std::invalid_argument);
    EXPECT_THROW(sim.add_chain({"twice", {"/a", "/b", "/a"}}), std::invalid_argument);
    EXPECT_THROW(sim.add_chain({"unnamed", {"/a", ""}}), std::invalid_argument);
}

TEST_F(StackChainsTest, AChainCannotBeAddedOnceTheSimulationStarted)
{
    auto sim = StackSimulation::from_json(UNDERSAMPLED, NO_CONTEXT, OPTIONS);
    sim.run_until(0.001);

    EXPECT_THROW(sim.add_chain({"late", {"/a", "/b"}}), std::logic_error);
}

TEST_F(StackChainsTest, AChainTheTasksDoNotLinkFailsWhenTheSimulationStarts)
{
    const auto fails = [](const json &chain)
    {
        auto sim = StackSimulation::from_json(with_chains(UNDERSAMPLED, json::array({chain})),
                                              NO_CONTEXT, OPTIONS);
        EXPECT_THROW(sim.run_until(0.001), std::invalid_argument) << chain.dump();
    };
    // A topic no task uses
    fails(json::parse(R"({"name": "x", "topics": ["/a", "/nowhere"]})"));
    // No task reads /a and publishes /c
    fails(json::parse(R"({"name": "x", "topics": ["/a", "/c"]})"));
    // In the wrong order: no task reads /b and publishes /a
    fails(json::parse(R"({"name": "x", "topics": ["/b", "/a"]})"));
}

TEST_F(StackChainsTest, AChainNeedsATaskThatReadsItsLastTopic)
{
    // No task reads /b
    const auto stack = json::parse(R"({
      "cores": ["c0"],
      "processes": [{"name": "p0", "core": "c0"}],
      "tasks": [
        {"name": "sensor", "process": "p0", "type": "relay", "output": "/a", "period": 0.01},
        {"name": "filter", "process": "p0", "type": "relay", "inputs": ["/a"], "output": "/b",
         "period": 0.01}
      ],
      "chains": [{"name": "x", "topics": ["/a", "/b"]}]
    })");
    auto sim = StackSimulation::from_json(stack, NO_CONTEXT, OPTIONS);

    EXPECT_THROW(sim.run_until(0.001), std::invalid_argument);
}

TEST_F(StackChainsTest, AChainInAStackFileTakesANameAndTopicsOnly)
{
    const auto fails = [](const json &chain)
    {
        EXPECT_THROW(StackSimulation::from_json(with_chains(UNDERSAMPLED, json::array({chain})),
                                                NO_CONTEXT, OPTIONS),
                     std::invalid_argument)
            << chain.dump();
    };
    fails(json::parse(R"({"name": "x", "topics": ["/a", "/b"], "colour": "red"})"));
    fails(json::parse(R"({"name": "x"})"));
    fails(json::parse(R"({"name": "x", "topics": "/a"})"));
    fails(json::parse(R"({"name": "x", "topics": ["/a"]})"));
    EXPECT_THROW(StackSimulation::from_json(with_chains(UNDERSAMPLED, json::object()), NO_CONTEXT,
                                            OPTIONS),
                 std::invalid_argument);
}

} // namespace
