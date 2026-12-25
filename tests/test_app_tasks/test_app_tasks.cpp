// Tests of DiffDriveAppTasks: a DiffDriveApp run as two tasks of a StackSimulation, its sensors
// and motors tasks of their own over topics; the stack file types "diff_drive_app_sensors" and
// "diff_drive_app_step"; and SensorBase::set_values(). The expected times are worked out by hand
// in the comments. The clocks are perfect, so a stamp and a receive time are true times.

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/diff_drive_app_tasks.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/robot_app.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/sensors/sensor_base.h"
#include "bitsim/sensors/sensor_manager.h"

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::consts::TOLERANCE;
using bitsim::uint_t;
using bitsim::runtime::AppStepTopics;
using bitsim::runtime::DiffDriveApp;
using bitsim::runtime::DiffDriveAppTasks;
using bitsim::runtime::DiffDriveInterfaceBase;
using bitsim::runtime::StackContext;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::StackSimulationOptions;
using bitsim::sensors::SensorBase;
using bitsim::sensors::SensorManager;
using json = nlohmann::json;
using Pose = DiffDriveInterfaceBase::Pose;

const auto OPTIONS = StackSimulationOptions{};

// A sensor whose reading is how many times it has been read; it counts apart from its values, as a
// real sensor reads its backend, so that set_values() does not change the count
class CountingSensor final : public SensorBase
{
  public:
    explicit CountingSensor(const std::string &name) : SensorBase("CountingSensor", name)
    {
        init();
    }

    void init() override
    {
        values_.assign(1, 0.0);
        enable();
    }

    const std::vector<real_t> &read_values() override
    {
        ++n_reads_;
        values_[0] = static_cast<real_t>(n_reads_);
        return values_;
    }

    std::string backend_type_str() const override { return "TEST"; }
    std::string sensor_units() const override { return "reads"; }

  private:
    uint_t n_reads_{0};
};

// A robot that moves along x at the commanded speed, at every sync
class FakeRobot final : public DiffDriveInterfaceBase
{
  public:
    explicit FakeRobot(const std::vector<std::string> &sensor_names);

    SensorManager &sensors() override { return sensors_; }
    void set_velocity(real_t v, real_t omega) override;
    void sync(real_t t) override;
    Pose odometry() const override { return pose_; }

    uint_t n_commands{0};

  private:
    SensorManager sensors_;
    real_t v_{0.0};
    real_t last_sync_{0.0};
    Pose pose_;
};

FakeRobot::FakeRobot(const std::vector<std::string> &sensor_names)
{
    for (const auto &name : sensor_names)
    {
        sensors_.add(std::make_shared<CountingSensor>(name));
    }
}

void FakeRobot::set_velocity(real_t v, real_t)
{
    v_ = v;
    ++n_commands;
}

void FakeRobot::sync(real_t t)
{
    pose_.x += v_ * (t - last_sync_);
    last_sync_ = t;
}

// What the application was given
struct Reading
{
    std::string sensor;
    real_t value;
    real_t stamp;
};

// Keeps what it is given; each step drives at 1 m/s, until the odometry says it has gone a
// distance
class RecordingApp final : public DiffDriveApp
{
  public:
    RecordingApp(real_t period, real_t distance) : period_(period), distance_(distance) {}

    real_t control_period() const override { return period_; }
    void setup(DiffDriveInterfaceBase &) override { ++n_setups; }
    void on_sensors(const std::vector<sensor_ptr> &read, real_t t) override;
    void step(real_t t, DiffDriveInterfaceBase &robot) override;
    bool done() const override { return x_ >= distance_; }

    std::vector<Reading> readings;
    std::vector<real_t> step_times;
    std::vector<real_t> odometry;
    uint_t n_setups{0};

  private:
    real_t period_;
    real_t distance_;
    real_t x_{0.0};
};

void RecordingApp::on_sensors(const std::vector<sensor_ptr> &read, real_t t)
{
    for (const auto &sensor : read)
    {
        readings.push_back({sensor->sensor_name(), sensor->last_read_values().at(0), t});
    }
}

void RecordingApp::step(real_t t, DiffDriveInterfaceBase &robot)
{
    step_times.push_back(t);
    x_ = robot.odometry().x;
    odometry.push_back(x_);
    robot.set_velocity(1.0, 0.0);
}

// Commands the robot in setup(), which it cannot
class EagerApp final : public DiffDriveApp
{
  public:
    real_t control_period() const override { return 0.01; }
    void setup(DiffDriveInterfaceBase &robot) override { robot.stop(); }
    void step(real_t, DiffDriveInterfaceBase &) override {}
};

// The sensors of the robot of a Fixture
const auto SENSORS = std::vector<std::string>{"A", "B"};

// The robot, the application and the context of a stack
struct Fixture
{
    explicit Fixture(real_t period = 0.02, real_t distance = 1.0);

    std::shared_ptr<FakeRobot> robot{std::make_shared<FakeRobot>(SENSORS)};
    std::shared_ptr<RecordingApp> app;
    StackContext context;
};

Fixture::Fixture(real_t period, real_t distance)
    : app(std::make_shared<RecordingApp>(period, distance))
{
    context.robot = robot;
    context.apps["app"] = std::make_shared<DiffDriveAppTasks>(app, robot);
}

// The driver of A reads it every 10 ms; its readings take 15 ms to arrive, so the driver has read
// the sensor again before each one does
const auto LATE_READINGS = json::parse(R"({
  "cores": ["c0"],
  "processes": [{"name": "p0", "core": "c0", "policy": "FIFO", "priority": 50}],
  "topics": [{"name": "/a", "latency": {"same_process": 0.015}}],
  "tasks": [
    {"name": "driver", "process": "p0", "type": "sensor", "sensor": "A", "publishes": "/a",
     "period": 0.01, "priority": 60},
    {"name": "app_sensors", "process": "p0", "type": "diff_drive_app_sensors", "app": "app",
     "subscribes": ["/a"], "triggers": ["/a"], "priority": 50}
  ]
})");

// Two drivers at the time 0: B's reading arrives at 0.001, A's at 0.002, and only A's releases
// the sensor task, which takes both
const auto TWO_SENSORS = json::parse(R"({
  "cores": ["c0"],
  "processes": [{"name": "p0", "core": "c0", "policy": "FIFO", "priority": 50}],
  "topics": [{"name": "/a", "latency": {"same_process": 0.002}},
             {"name": "/b", "latency": {"same_process": 0.001}}],
  "tasks": [
    {"name": "driver_a", "process": "p0", "type": "sensor", "sensor": "A", "publishes": "/a",
     "period": 0.01, "priority": 60},
    {"name": "driver_b", "process": "p0", "type": "sensor", "sensor": "B", "publishes": "/b",
     "period": 0.01, "priority": 60},
    {"name": "app_sensors", "process": "p0", "type": "diff_drive_app_sensors", "app": "app",
     "subscribes": ["/a", "/b"], "triggers": ["/a"], "priority": 50}
  ]
})");

// The odometry every 10 ms, the application's step every 20 ms from 5 ms, and the motor driver
// woken by each command; every topic takes 1 ms
const auto DRIVING = json::parse(R"({
  "cores": ["c0"],
  "processes": [{"name": "p0", "core": "c0", "policy": "FIFO", "priority": 50}],
  "topics": [{"name": "/odom", "latency": {"same_process": 0.001}},
             {"name": "/cmd", "latency": {"same_process": 0.001}}],
  "tasks": [
    {"name": "odometry", "process": "p0", "type": "diff_drive_odometry", "publishes": "/odom",
     "period": 0.01, "priority": 60},
    {"name": "app_step", "process": "p0", "type": "diff_drive_app_step", "app": "app",
     "odometry": "/odom", "command": "/cmd", "period": 0.02, "offset": 0.005, "priority": 50},
    {"name": "motor", "process": "p0", "type": "diff_drive_command", "subscribes": "/cmd",
     "triggers": ["/cmd"], "priority": 70}
  ]
})");

json with_step_period(json stack, real_t period)
{
    stack["tasks"][1]["period"] = period;
    return stack;
}

TEST(TestSensorBase, SetValuesIsAsIfTheSensorHadReadThem)
{
    CountingSensor sensor("A");
    sensor.set_values({7.0});
    EXPECT_EQ(sensor.last_read_values(), std::vector<real_t>{7.0});
    EXPECT_THROW(sensor.set_values({1.0, 2.0}), std::invalid_argument);
}

TEST(TestAppTasks, TheApplicationSeesTheReadingsAsTheyArrived)
{
    // Readings 1, 2 and 3 are taken at 0, 0.01 and 0.02 and arrive at 0.015, 0.025 and 0.035; by
    // then the sensor has read 2, 3 and 4, but the application is given what arrived
    Fixture fixture;
    auto sim = StackSimulation::from_json(LATE_READINGS, fixture.context, OPTIONS);
    sim.run(0.04);

    const auto &readings = fixture.app->readings;
    ASSERT_EQ(readings.size(), 3u);
    for (uint_t k = 0; k < 3; ++k)
    {
        EXPECT_EQ(readings[k].sensor, "A");
        EXPECT_DOUBLE_EQ(readings[k].value, static_cast<real_t>(k + 1));
        EXPECT_NEAR(readings[k].stamp, 0.01 * static_cast<real_t>(k), TOLERANCE);
    }
}

TEST(TestAppTasks, TheReadingsOfAJobAreGivenInTheOrderTheyArrived)
{
    // The job at 0.002 takes B's reading, which arrived at 0.001, before A's, which arrived at
    // 0.002, although the task lists /a first
    Fixture fixture;
    auto sim = StackSimulation::from_json(TWO_SENSORS, fixture.context, OPTIONS);
    sim.run(0.005);

    const auto &readings = fixture.app->readings;
    ASSERT_EQ(readings.size(), 2u);
    EXPECT_EQ(readings[0].sensor, "B");
    EXPECT_EQ(readings[1].sensor, "A");
}

TEST(TestAppTasks, EachSensorTaskTakesItsOwnTopics)
{
    // As TWO_SENSORS, with a sensor task for each topic: B's, released at 0.001, takes B's
    // reading, and A's, released at 0.002, takes A's
    Fixture fixture;
    auto stack = TWO_SENSORS;
    stack["tasks"][2]["subscribes"] = json{"/a"};
    stack["tasks"].push_back(json::parse(R"({"name": "app_b", "process": "p0",
      "type": "diff_drive_app_sensors", "app": "app", "subscribes": ["/b"], "triggers": ["/b"],
      "priority": 50})"));
    auto sim = StackSimulation::from_json(stack, fixture.context, OPTIONS);
    sim.run(0.005);

    const auto &readings = fixture.app->readings;
    ASSERT_EQ(readings.size(), 2u);
    EXPECT_EQ(readings[0].sensor, "B");
    EXPECT_NEAR(readings[0].stamp, 0.0, TOLERANCE);
    EXPECT_EQ(readings[1].sensor, "A");
}

TEST(TestAppTasks, AReadingOfASensorTheRobotDoesNotHaveIsAnError)
{
    // The driver reads A of the stack's robot; the application's robot has no A
    Fixture fixture;
    fixture.context.apps["app"] = std::make_shared<DiffDriveAppTasks>(
        fixture.app, std::make_shared<FakeRobot>(std::vector<std::string>{"B"}));
    auto sim = StackSimulation::from_json(LATE_READINGS, fixture.context, OPTIONS);
    EXPECT_THROW(sim.run(0.02), std::logic_error);
}

TEST(TestAppTasks, StepSeesTheOdometryThatArrivedAndCommandsOverTheTopic)
{
    // The odometry at 0, 0.01, 0.02, ... arrives 1 ms later. The step at 0.005 sees the pose of
    // 0, x = 0, and commands 1 m/s, which the motor driver applies at 0.006. The robot moves from
    // its last sync: x = 0.01 at 0.01 and 0.02 at 0.02, so the step at 0.025 sees 0.02, and the
    // step at 0.045 sees 0.04
    Fixture fixture;
    auto sim = StackSimulation::from_json(DRIVING, fixture.context, OPTIONS);
    sim.run(0.05);

    const auto &app = *fixture.app;
    EXPECT_EQ(app.n_setups, 1u);
    ASSERT_EQ(app.step_times.size(), 3u);
    for (uint_t k = 0; k < 3; ++k)
    {
        EXPECT_NEAR(app.step_times[k], 0.005 + 0.02 * static_cast<real_t>(k), TOLERANCE);
        EXPECT_NEAR(app.odometry[k], 0.02 * static_cast<real_t>(k), TOLERANCE);
    }
    EXPECT_EQ(fixture.robot->n_commands, 3u);
}

TEST(TestAppTasks, ADoneApplicationIsCalledNoMore)
{
    // Done once the step at 0.025 sees x = 0.02: the step at 0.045 is not called, and no command
    // follows the second
    Fixture fixture(0.02, 0.02);
    auto sim = StackSimulation::from_json(DRIVING, fixture.context, OPTIONS);
    sim.run(0.05);

    EXPECT_EQ(fixture.app->step_times.size(), 2u);
    EXPECT_TRUE(fixture.context.apps.at("app")->done());
    EXPECT_EQ(fixture.robot->n_commands, 2u);
}

TEST(TestAppTasks, TheRobotIsCommandedOnlyInAJob)
{
    Fixture fixture(0.01);
    fixture.context.apps["app"] =
        std::make_shared<DiffDriveAppTasks>(std::make_shared<EagerApp>(), fixture.robot);
    auto sim =
        StackSimulation::from_json(with_step_period(DRIVING, 0.01), fixture.context, OPTIONS);
    EXPECT_THROW(sim.run(0.01), std::logic_error);
}

TEST(TestAppTasks, RejectsWhatCannotBe)
{
    Fixture fixture;
    EXPECT_THROW(DiffDriveAppTasks(nullptr, fixture.robot), std::invalid_argument);
    EXPECT_THROW(DiffDriveAppTasks(fixture.app, nullptr), std::invalid_argument);

    DiffDriveAppTasks tasks(fixture.app, fixture.robot);
    EXPECT_THROW(tasks.sensor_task({}), std::invalid_argument);
    EXPECT_THROW(tasks.sensor_task({""}), std::invalid_argument);
    EXPECT_THROW(tasks.sensor_task({"/a", "/a"}), std::invalid_argument);
    EXPECT_THROW(tasks.step_task({"", "/cmd"}), std::invalid_argument);
    tasks.sensor_task({"/a"});
    tasks.step_task({"/odom", "/cmd"});
    // A second sensor task takes topics of its own
    EXPECT_THROW(tasks.sensor_task({"/a"}), std::invalid_argument);
    tasks.sensor_task({"/b"});
    EXPECT_THROW(tasks.step_task({"/odom", "/cmd"}), std::logic_error);
}

TEST(TestAppTasks, TheStackFileNeedsTheApplicationAndItsControlPeriod)
{
    Fixture fixture;
    auto no_app = fixture.context;
    no_app.apps.clear();
    EXPECT_THROW(StackSimulation::from_json(DRIVING, no_app, OPTIONS), std::invalid_argument);
    EXPECT_THROW(
        StackSimulation::from_json(with_step_period(DRIVING, 0.01), fixture.context, OPTIONS),
        std::invalid_argument);
}

} // namespace
