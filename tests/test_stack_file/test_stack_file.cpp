// Tests of stack files: StackSimulation::from_json() and from_file(), the readers of stack_file.h
// and the TaskRegistry. A stack read from JSON must run as the same stack built in C++; the
// expected schedules are worked out by hand.

#include "bitsim/bitsim_types.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/diff_drive_tasks.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/plant_base.h"
#include "bitsim/runtime/stack_file.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_registry.h"
#include "bitsim/sensors/sensor_base.h"
#include "bitsim/sensors/sensor_manager.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::control::cmds::DiffDriveVelocityCmd;
using bitsim::runtime::ConstantExecutionTime;
using bitsim::runtime::DiffDriveCommandTask;
using bitsim::runtime::DiffDriveInterfaceBase;
using bitsim::runtime::Executor;
using bitsim::runtime::PlantBase;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::SchedulingPolicy;
using bitsim::runtime::StackFileContext;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::StackSimulationOptions;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskConfig;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TaskRegistry;
using bitsim::runtime::TopicConfig;
using json = nlohmann::json;

const auto NO_CONTEXT = StackFileContext{};
const auto OPTIONS = StackSimulationOptions{};

// Two tasks on one core, FIFO: "fast" every 5 ms for 1 ms at priority 20, "slow" every 10 ms for
// 3 ms at priority 10. The slow task's worst response, R = 3 + ceil(R / 5) 1, is 4 ms
const auto TWO_TASKS = json::parse(R"({
  "cores": ["core0"],
  "processes": [
    {"name": "rt", "core": "core0", "executor": "THREAD_PER_TASK", "policy": "FIFO",
     "priority": 10}
  ],
  "tasks": [
    {"name": "fast", "process": "rt", "period": 0.005, "priority": 20,
     "execution": {"constant": 0.001}},
    {"name": "slow", "process": "rt", "period": 0.01, "priority": 10,
     "execution": {"constant": 0.003}}
  ]
})");

// A publisher and a subscriber in two processes on two cores, a topic with a latency between
// cores of 0.5 ms, and a process clock with an offset
const auto TWO_CORES = json::parse(R"({
  "cores": ["core0", {"name": "core1", "round_robin_slice": 0.05}],
  "processes": [
    {"name": "source", "core": "core0", "policy": "FIFO", "priority": 50},
    {"name": "sink", "core": "core1", "executor": "SINGLE_THREADED", "policy": "NORMAL",
     "nice": -5, "clock": {"offset": 0.002, "drift_ppm": 40.0}}
  ],
  "topics": [
    {"name": "/data", "depth": 3,
     "latency": {"same_process": 0.0, "same_core": 0.0001, "other_core": 0.0005}}
  ],
  "tasks": [
    {"name": "publisher", "process": "source", "type": "test_publisher", "period": 0.01,
     "priority": 50, "execution": {"constant": 0.002}},
    {"name": "subscriber", "process": "sink", "type": "test_subscriber", "triggers": ["/data"],
     "execution": {"constant": 0.001}}
  ]
})");

// Publishes a number on /data at every job
class NumberPublisher final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override { output_ = context.advertise<real_t>("/data"); }
    void run(TaskContextBase &context) override { context.publish(output_, 1.0); }

  private:
    bitsim::runtime::Publisher<real_t> output_;
};

// Counts the numbers on /data
class NumberSubscriber final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override { input_ = context.subscribe<real_t>("/data"); }
    void run(TaskContextBase &context) override { n_read += context.take(input_).size(); }

    uint_t n_read{0};

  private:
    bitsim::runtime::Subscription<real_t> input_;
};

// Commands 1 m/s at every job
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

void register_test_types()
{
    TaskRegistry::register_type(
        "test_publisher", {[](const json &, const StackFileContext &) {
                               return std::make_shared<NumberPublisher>();
                           },
                           {}});
    TaskRegistry::register_type(
        "test_subscriber", {[](const json &, const StackFileContext &) {
                                return std::make_shared<NumberSubscriber>();
                            },
                            {}});
    TaskRegistry::register_type(
        "speed_controller", {[](const json &, const StackFileContext &) {
                                 return std::make_shared<SpeedController>();
                             },
                             {}});
}

// The same stack as TWO_CORES, built in C++
StackSimulation two_cores_in_cpp()
{
    ProcessConfig source{"source", "core0", Executor::THREAD_PER_TASK, SchedulingPolicy::FIFO, 50};
    ProcessConfig sink{"sink", "core1", Executor::SINGLE_THREADED, SchedulingPolicy::NORMAL};
    sink.nice = -5;
    sink.clock = {0.002, 40.0};
    TaskConfig publisher;
    publisher.name = "publisher";
    publisher.process = "source";
    publisher.period = 0.01;
    publisher.priority = 50;
    publisher.execution = std::make_shared<ConstantExecutionTime>(0.002);
    TaskConfig subscriber;
    subscriber.name = "subscriber";
    subscriber.process = "sink";
    subscriber.triggers = {"/data"};
    subscriber.execution = std::make_shared<ConstantExecutionTime>(0.001);
    bitsim::runtime::CoreConfig core1{"core1"};
    core1.round_robin_slice = 0.05;

    StackSimulation sim;
    sim.add_core({"core0"})
        .add_core(core1)
        .add_process(source)
        .add_process(sink)
        .add_topic(TopicConfig{"/data", 3, 0.0, 0.0001, 0.0005})
        .add_task(publisher, std::make_shared<NumberPublisher>())
        .add_task(subscriber, std::make_shared<NumberSubscriber>());
    return sim;
}

// The message of what a call threw, or empty if it threw nothing
template <typename F> std::string error_of(F call)
{
    try
    {
        call();
    }
    catch (const std::exception &error)
    {
        return error.what();
    }
    return {};
}

bool contains(const std::string &text, const std::string &part)
{
    return text.find(part) != std::string::npos;
}

// A robot on a line, and its plant: it moves along x at the commanded speed
class LineRobot final : public DiffDriveInterfaceBase
{
  public:
    bitsim::sensors::SensorManager &sensors() override { return sensors_; }
    void set_velocity(real_t v, real_t /*omega*/) override { speed = v; }
    Pose odometry() const override { return Pose{x, 0.0, 0.0}; }
    void stop() override { speed = 0.0; }

    real_t x{0.0};
    real_t speed{0.0};

  private:
    bitsim::sensors::SensorManager sensors_;
};

class LinePlant final : public PlantBase
{
  public:
    explicit LinePlant(std::shared_ptr<LineRobot> robot) : robot_(std::move(robot)) {}
    void step(real_t h) override { robot_->x += robot_->speed * h; }

  private:
    std::shared_ptr<LineRobot> robot_;
};

// A sensor that reads the robot's position
class PositionSensor final : public bitsim::sensors::SensorBase
{
  public:
    explicit PositionSensor(std::shared_ptr<const LineRobot> robot)
        : SensorBase("PositionSensor", "Position"), robot_(std::move(robot))
    {
    }

    void init() override { enable(); }
    const std::vector<real_t> &read_values() override;
    std::string backend_type_str() const override { return "TEST"; }
    std::string sensor_units() const override { return "m"; }

  private:
    std::shared_ptr<const LineRobot> robot_;
};

const std::vector<real_t> &PositionSensor::read_values()
{
    values_.assign(1, robot_->x);
    return values_;
}

// The robot's stack: a controller every 10 ms, the motor driver on /cmd_vel, the odometry and the
// position sensor every 20 ms; none takes time, so a command reaches the wheels when it is published
const auto LINE_STACK = json::parse(R"({
  "cores": ["core0"],
  "plant_step": 0.001,
  "processes": [{"name": "robot", "core": "core0", "policy": "FIFO", "priority": 50}],
  "tasks": [
    {"name": "controller", "process": "robot", "type": "speed_controller", "period": 0.01},
    {"name": "motor_driver", "process": "robot", "type": "diff_drive_command",
     "subscribes": "/cmd_vel", "triggers": ["/cmd_vel"]},
    {"name": "odometry", "process": "robot", "type": "diff_drive_odometry", "publishes": "/odom",
     "period": 0.02},
    {"name": "position_driver", "process": "robot", "type": "sensor", "sensor": "Position",
     "publishes": "/position", "period": 0.02}
  ]
})");

struct LineWorld
{
    LineWorld()
    {
        robot->sensors().add(std::make_shared<PositionSensor>(robot));
        robot->sensors().get("Position")->init();
    }

    std::shared_ptr<LineRobot> robot{std::make_shared<LineRobot>()};
    std::shared_ptr<LinePlant> plant{std::make_shared<LinePlant>(robot)};
    StackFileContext context{robot, plant};
};

class TestStackFile : public ::testing::Test
{
  protected:
    static void SetUpTestSuite() { register_test_types(); }
};

} // namespace

TEST_F(TestStackFile, TheTasksOfAFileRunAsWorkedOutByHand)
{
    auto sim = StackSimulation::from_json(TWO_TASKS, NO_CONTEXT, OPTIONS);
    const auto report = sim.run(0.1);

    EXPECT_NEAR(report.task("fast").max_response(), 0.001, 1e-12);
    EXPECT_NEAR(report.task("slow").max_response(), 0.004, 1e-12);
    // 20 jobs of 1 ms and 10 of 3 ms in 100 ms: 50 %
    EXPECT_NEAR(report.load("core0"), 0.5, 1e-12);
}

TEST_F(TestStackFile, AStackFromAFileRunsAsTheSameStackBuiltInCpp)
{
    auto from_file = StackSimulation::from_json(TWO_CORES, NO_CONTEXT, OPTIONS);
    auto in_cpp = two_cores_in_cpp();
    const auto read = from_file.run(0.1).trace;
    const auto built = in_cpp.run(0.1).trace;

    ASSERT_EQ(read.size(), built.size());
    ASSERT_FALSE(read.empty());
    for (uint_t i = 0; i < read.size(); ++i)
    {
        EXPECT_EQ(read[i].time, built[i].time) << i;
        EXPECT_EQ(read[i].type, built[i].type) << i;
        EXPECT_EQ(read[i].task, built[i].task) << i;
        EXPECT_EQ(read[i].job, built[i].job) << i;
        EXPECT_EQ(read[i].topic, built[i].topic) << i;
    }
}

TEST_F(TestStackFile, TheApplicationGetsItsTasksBack)
{
    auto sim = StackSimulation::from_json(TWO_CORES, NO_CONTEXT, OPTIONS);
    sim.run(0.1);

    // 10 messages, published at 2, 12, ..., 92 ms: each reaches the other core 0.5 ms later
    const auto subscriber = sim.task<NumberSubscriber>("subscriber");
    ASSERT_TRUE(subscriber);
    EXPECT_EQ(subscriber->n_read, 10u);
    EXPECT_FALSE(sim.task<NumberSubscriber>("publisher"));
    EXPECT_THROW(sim.task("absent"), std::out_of_range);
}

TEST_F(TestStackFile, ATaskWithNoTypeOnlyTakesTime)
{
    auto sim = StackSimulation::from_json(TWO_TASKS, NO_CONTEXT, OPTIONS);
    EXPECT_FALSE(sim.task("fast"));
}

// Ideal: no execution time, so every response is 0; no latency, so the subscriber's job is
// released when the publisher's is; a perfect clock. The publisher's jobs at 0, 10, ..., 100 ms
// all publish at their release, the last at the end of the run: 11 messages, against 10 when the
// job at 100 ms finishes at 102 ms
TEST_F(TestStackFile, TheIdealSwitchTurnsEveryTimingOff)
{
    auto stack = TWO_CORES;
    stack["ideal"] = true;
    auto sim = StackSimulation::from_json(stack, NO_CONTEXT, OPTIONS);
    const auto report = sim.run(0.1);

    EXPECT_EQ(report.task("publisher").max_response(), 0.0);
    EXPECT_EQ(report.task("subscriber").max_response(), 0.0);
    EXPECT_EQ(report.topic("/data").max_latency(), 0.0);
    EXPECT_EQ(report.load("core0"), 0.0);
    EXPECT_EQ(report.task("subscriber").n_finished, 11u);
}

TEST_F(TestStackFile, TheRobotsTasksDriveItThroughThePlant)
{
    LineWorld world;
    auto sim = StackSimulation::from_json(LINE_STACK, world.context, OPTIONS);
    sim.run_until(0.095);

    // The controller's jobs at 0, 10, ..., 90 ms: 10 commands, the first at 0, so the robot drives
    // at 1 m/s from the start, and the plant has been stepped to 95 ms
    const auto motor = sim.task<DiffDriveCommandTask>("motor_driver");
    ASSERT_TRUE(motor);
    EXPECT_EQ(motor->n_applied(), 10u);
    EXPECT_NEAR(world.robot->x, 0.095, 1e-9);
    // The odometry and the position driver at 0, 20, ..., 80 ms
    const auto report = sim.report();
    EXPECT_EQ(report.topic("/odom").n_published, 5u);
    EXPECT_EQ(report.topic("/position").n_published, 5u);
}

TEST_F(TestStackFile, AMisspeltKeyIsAnError)
{
    auto stack = TWO_TASKS;
    stack["tasks"][1]["perido"] = 0.01;
    const auto error =
        error_of([&] { StackSimulation::from_json(stack, NO_CONTEXT, OPTIONS); });
    EXPECT_TRUE(contains(error, "task slow")) << error;
    EXPECT_TRUE(contains(error, "perido")) << error;

    auto top = TWO_TASKS;
    top["chains"] = json::array();
    EXPECT_THROW(StackSimulation::from_json(top, NO_CONTEXT, OPTIONS), std::invalid_argument);
}

TEST_F(TestStackFile, ATypesOwnKeysAreTakenOnlyByItsTasks)
{
    // "publishes" belongs to the sensor and odometry types, not to a task without a type
    auto stack = TWO_TASKS;
    stack["tasks"][0]["publishes"] = "/fast";
    EXPECT_THROW(StackSimulation::from_json(stack, NO_CONTEXT, OPTIONS), std::invalid_argument);
}

TEST_F(TestStackFile, AnUnknownNameIsAnError)
{
    auto policy = TWO_TASKS;
    policy["processes"][0]["policy"] = "EDF";
    const auto error =
        error_of([&] { StackSimulation::from_json(policy, NO_CONTEXT, OPTIONS); });
    EXPECT_TRUE(contains(error, "EDF")) << error;
    EXPECT_TRUE(contains(error, "ROUND_ROBIN")) << error;

    auto executor = TWO_TASKS;
    executor["processes"][0]["executor"] = "MULTI_THREADED";
    EXPECT_THROW(StackSimulation::from_json(executor, NO_CONTEXT, OPTIONS),
                 std::invalid_argument);

    auto type = TWO_TASKS;
    type["tasks"][0]["type"] = "planner";
    EXPECT_THROW(StackSimulation::from_json(type, NO_CONTEXT, OPTIONS), std::invalid_argument);
}

TEST_F(TestStackFile, AMissingOrMistypedEntryIsAnError)
{
    auto no_cores = TWO_TASKS;
    no_cores.erase("cores");
    EXPECT_THROW(StackSimulation::from_json(no_cores, NO_CONTEXT, OPTIONS),
                 std::invalid_argument);

    auto no_process = TWO_TASKS;
    no_process["tasks"][0].erase("process");
    const auto error =
        error_of([&] { StackSimulation::from_json(no_process, NO_CONTEXT, OPTIONS); });
    EXPECT_TRUE(contains(error, "task fast")) << error;

    auto text_period = TWO_TASKS;
    text_period["tasks"][0]["period"] = "5 ms";
    EXPECT_THROW(StackSimulation::from_json(text_period, NO_CONTEXT, OPTIONS),
                 std::invalid_argument);

    auto bad_model = TWO_TASKS;
    bad_model["tasks"][0]["execution"] = json::parse(R"({"gamma": 1.0})");
    const auto model_error =
        error_of([&] { StackSimulation::from_json(bad_model, NO_CONTEXT, OPTIONS); });
    EXPECT_TRUE(contains(model_error, "task fast")) << model_error;
}

TEST_F(TestStackFile, AnInvalidValueIsCaughtByTheSimulationsChecks)
{
    auto stack = TWO_TASKS;
    stack["tasks"][0]["period"] = -0.005;
    EXPECT_THROW(StackSimulation::from_json(stack, NO_CONTEXT, OPTIONS), std::invalid_argument);
}

TEST_F(TestStackFile, APlantAndItsStepComeTogether)
{
    LineWorld world;
    auto no_step = LINE_STACK;
    no_step.erase("plant_step");
    EXPECT_THROW(StackSimulation::from_json(no_step, world.context, OPTIONS),
                 std::invalid_argument);

    auto step_only = TWO_TASKS;
    step_only["plant_step"] = 0.001;
    EXPECT_THROW(StackSimulation::from_json(step_only, NO_CONTEXT, OPTIONS),
                 std::invalid_argument);
}

TEST_F(TestStackFile, TheRobotsTypesNeedARobotAndItsSensor)
{
    LineWorld world;
    const auto no_robot = StackFileContext{nullptr, world.plant};
    EXPECT_THROW(StackSimulation::from_json(LINE_STACK, no_robot, OPTIONS), std::invalid_argument);

    auto stack = LINE_STACK;
    stack["tasks"][3]["sensor"] = "Lidar";
    const auto error = error_of([&] { StackSimulation::from_json(stack, world.context, OPTIONS); });
    EXPECT_TRUE(contains(error, "Lidar")) << error;
}

TEST_F(TestStackFile, AFileIsReadAsItsJson)
{
    const auto path = std::filesystem::temp_directory_path() / "bitsim_test_stack_file.json";
    {
        std::ofstream file(path);
        file << TWO_TASKS.dump(2);
    }
    auto sim = StackSimulation::from_file(path, NO_CONTEXT, OPTIONS);
    EXPECT_NEAR(sim.run(0.1).task("slow").max_response(), 0.004, 1e-12);

    {
        std::ofstream file(path);
        file << "{\"cores\": [";
    }
    EXPECT_THROW(StackSimulation::from_file(path, NO_CONTEXT, OPTIONS), std::invalid_argument);
    std::filesystem::remove(path);
    EXPECT_THROW(StackSimulation::from_file(path, NO_CONTEXT, OPTIONS), std::runtime_error);
}

TEST(TestStackFileReaders, ACoreIsANameOrAnObject)
{
    EXPECT_EQ(bitsim::runtime::read_core_config(json("core0")).name, "core0");
    const auto core =
        bitsim::runtime::read_core_config(json::parse(R"({"name": "c", "normal_latency": 0.01})"));
    EXPECT_EQ(core.name, "c");
    EXPECT_EQ(core.normal_latency, 0.01);
    EXPECT_EQ(core.round_robin_slice, bitsim::runtime::CoreConfig{}.round_robin_slice);
}

TEST(TestStackFileReaders, PoliciesAndExecutorsByName)
{
    EXPECT_EQ(bitsim::runtime::read_scheduling_policy("ROUND_ROBIN"),
              SchedulingPolicy::ROUND_ROBIN);
    EXPECT_EQ(bitsim::runtime::read_executor("SINGLE_THREADED"), Executor::SINGLE_THREADED);
    EXPECT_THROW(bitsim::runtime::read_scheduling_policy("fifo"), std::invalid_argument);
}

TEST(TestTaskRegistry, TheLibrarysTypesAreRegistered)
{
    EXPECT_TRUE(TaskRegistry::is_registered("sensor"));
    EXPECT_TRUE(TaskRegistry::is_registered("diff_drive_odometry"));
    EXPECT_TRUE(TaskRegistry::is_registered("diff_drive_command"));
    EXPECT_EQ(TaskRegistry::keys("sensor"), (std::vector<std::string>{"sensor", "publishes"}));
    EXPECT_THROW(TaskRegistry::keys("absent"), std::invalid_argument);
    EXPECT_THROW(TaskRegistry::register_type("", {}), std::invalid_argument);
}
