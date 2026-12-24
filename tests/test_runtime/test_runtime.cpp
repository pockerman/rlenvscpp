#include "bitsim/bitsim_config.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/clock/clock.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/robot_app.h"
#include "bitsim/runtime/runner.h"
#include "bitsim/sensors/sensor_base.h"
#include "bitsim/sensors/sensor_manager.h"

#ifdef BITSIM_MQTT
#include "bitsim/boards/dc_motor_board_base.h"
#include "bitsim/runtime/board_diff_drive_robot.h"
#include "bitsim/sensors/backends/mqtt_battery_monitor_backend.h"
#include "bitsim/sensors/backends/mqtt_gps_backend.h"
#include "bitsim/sensors/battery_monitor_sensor.h"
#include "bitsim/sensors/backends/mqtt_imu_backend.h"
#include "bitsim/sensors/backends/mqtt_magnetometer_backend.h"
#include "bitsim/sensors/gps_sensor.h"
#include "bitsim/sensors/magnetometer_sensor.h"
#include "bitsim/sensors/backends/mqtt_ultrasound_backend.h"
#include "bitsim/sensors/imu_sensor.h"
#include "bitsim/sensors/ultrasonic_sensor.h"
#endif

#ifdef BITSIM_OPENCV
#include "bitsim/sensors/backends/camera_backend_base.h"
#include "bitsim/sensors/downward_camera.h"
#endif

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::DiffDriveApp;
using bitsim::runtime::DiffDriveInterfaceBase;
using bitsim::runtime::DiffDriveRunner;
using bitsim::runtime::RealTimeClock;
using bitsim::runtime::SimulationClock;
using bitsim::runtime::StopReason;
using bitsim::sensors::SensorBase;
using bitsim::sensors::SensorManager;

// ---------------------------------------------------------------------------
// Clocks
// ---------------------------------------------------------------------------

TEST(TestSimulationClock, StepsToTheFirstStepAtOrAfterTheTime)
{
    std::vector<real_t> steps;
    SimulationClock clock(0.01, [&](real_t dt) { steps.push_back(dt); });

    EXPECT_DOUBLE_EQ(clock.now(), 0.0);
    clock.wait_until(0.05);
    EXPECT_EQ(clock.n_steps(), 5u);
    EXPECT_NEAR(clock.now(), 0.05, 1e-12);

    // Between two steps: up to the next one
    clock.wait_until(0.072);
    EXPECT_EQ(clock.n_steps(), 8u);

    // A time that has passed takes no step
    clock.wait_until(0.03);
    EXPECT_EQ(clock.n_steps(), 8u);

    ASSERT_EQ(steps.size(), 8u);
    for (const real_t dt : steps)
    {
        EXPECT_DOUBLE_EQ(dt, 0.01);
    }
}

TEST(TestSimulationClock, DoesNotDriftOverManySteps)
{
    SimulationClock clock(0.001, [](real_t) {});
    for (int k = 1; k <= 10000; ++k)
    {
        clock.wait_until(0.001 * k);
    }
    EXPECT_EQ(clock.n_steps(), 10000u);
    EXPECT_NEAR(clock.now(), 10.0, 1e-9);
}

TEST(TestSimulationClock, KeepsPaceWithTheWallClock)
{
    SimulationClock clock(
        0.01, [](real_t) {}, 2.0);
    const auto start = std::chrono::steady_clock::now();
    clock.wait_until(0.2); // 0.2 s of simulation at twice real time: 0.1 s
    const real_t wall =
        std::chrono::duration<real_t>(std::chrono::steady_clock::now() - start).count();
    EXPECT_GE(wall, 0.095);
    EXPECT_LT(wall, 0.5);
}

TEST(TestSimulationClock, RejectsBadSettings)
{
    EXPECT_THROW(SimulationClock(0.0, [](real_t) {}), std::invalid_argument);
    EXPECT_THROW(SimulationClock(0.01, nullptr), std::invalid_argument);
    EXPECT_THROW(SimulationClock(
                     0.01, [](real_t) {}, -1.0),
                 std::invalid_argument);
}

TEST(TestRealTimeClock, SleepsUntilTheTimeAndCountsOverruns)
{
    RealTimeClock clock;
    clock.wait_until(0.05);
    EXPECT_GE(clock.now(), 0.05);
    EXPECT_EQ(clock.n_overruns(), 0u);

    clock.wait_until(0.01); // already passed
    EXPECT_EQ(clock.n_overruns(), 1u);
    EXPECT_GT(clock.max_lateness(), 0.03);

    clock.restart();
    EXPECT_LT(clock.now(), 0.01);
    EXPECT_EQ(clock.n_overruns(), 0u);
}

// ---------------------------------------------------------------------------
// The runner
// ---------------------------------------------------------------------------

// A sensor that counts its reads
class CountingSensor : public SensorBase
{
  public:
    CountingSensor(const std::string &name, real_t rate) : SensorBase("CountingSensor", name)
    {
        set_update_rate(rate);
    }

    void init() override
    {
        values_.assign(1, 0.0);
        enable();
    }

    const std::vector<real_t> &read_values() override
    {
        ++n_reads;
        return values_;
    }

    std::string backend_type_str() const override { return "TEST"; }
    std::string sensor_units() const override { return "reads"; }

    uint_t n_reads{0};
};

// A robot that moves along x at the commanded speed, at every sync
class FakeRobot : public DiffDriveInterfaceBase
{
  public:
    SensorManager &sensors() override { return sensors_; }

    void set_velocity(real_t v, real_t omega) override
    {
        v_ = v;
        omega_ = omega;
        ++n_commands;
    }

    void sync(real_t t) override
    {
        pose_.x += v_ * (t - last_sync_);
        last_sync_ = t;
        sync_times.push_back(t);
    }

    Pose odometry() const override { return pose_; }

    real_t v() const { return v_; }

    SensorManager sensors_;
    std::vector<real_t> sync_times;
    uint_t n_commands{0};

  private:
    real_t v_{0.0};
    real_t omega_{0.0};
    real_t last_sync_{0.0};
    Pose pose_;
};

// Drives at 1 m/s until the odometry says it has gone a distance
class DriveApp : public DiffDriveApp
{
  public:
    DriveApp(real_t period, real_t distance) : period_(period), distance_(distance) {}

    real_t control_period() const override { return period_; }
    void setup(DiffDriveInterfaceBase &) override { ++n_setups; }

    void on_sensors(const std::vector<sensor_ptr> &read, real_t) override
    {
        n_sensor_reads += read.size();
    }

    void step(real_t t, DiffDriveInterfaceBase &io) override
    {
        step_times.push_back(t);
        x_ = io.odometry().x;
        io.set_velocity(1.0, 0.0);
    }

    bool done() const override { return x_ >= distance_; }

    std::vector<real_t> step_times;
    uint_t n_setups{0};
    uint_t n_sensor_reads{0};

  private:
    real_t period_;
    real_t distance_;
    real_t x_{0.0};
};

TEST(TestRunner, StepsAtTheControlRateAndReadsSensorsAtTheirs)
{
    FakeRobot robot;
    auto imu = std::make_shared<CountingSensor>("imu", 100.0);    // every 10 ms
    auto sonar = std::make_shared<CountingSensor>("sonar", 20.0); // every 50 ms
    imu->init();
    sonar->init();
    robot.sensors_.add(imu);
    robot.sensors_.add(sonar);

    SimulationClock clock(0.001, [](real_t) {});
    DiffDriveRunner runner(clock, robot);
    DriveApp app(0.05, 100.0); // never done

    DiffDriveRunner::Options options;
    options.duration = 1.0;
    EXPECT_DOUBLE_EQ(runner.tick_period(app, options), 0.01);

    const auto stats = runner.run(app, options);
    EXPECT_EQ(stats.reason, StopReason::DURATION);
    EXPECT_EQ(app.n_setups, 1u);
    EXPECT_NEAR(stats.end_time, 1.0, 1e-9);

    // Ticks at 0, 0.01, ..., 1.0; steps at 0, 0.05, ..., 1.0
    EXPECT_EQ(stats.n_ticks, 101u);
    EXPECT_EQ(stats.n_steps, 21u);
    ASSERT_EQ(app.step_times.size(), 21u);
    for (std::size_t k = 0; k < app.step_times.size(); ++k)
    {
        EXPECT_NEAR(app.step_times[k], 0.05 * k, 1e-9);
    }
    EXPECT_EQ(imu->n_reads, 101u);
    EXPECT_EQ(sonar->n_reads, 21u);
    EXPECT_EQ(app.n_sensor_reads, 122u);

    // The robot was synced at every tick, and once more after the teardown stopped it
    EXPECT_EQ(robot.sync_times.size(), 102u);
    EXPECT_DOUBLE_EQ(robot.v(), 0.0);
}

TEST(TestRunner, StopsWhenTheAppIsDone)
{
    FakeRobot robot;
    SimulationClock clock(0.01, [](real_t) {});
    DiffDriveRunner runner(clock, robot);
    DriveApp app(0.1, 0.45);

    const auto stats = runner.run(app);
    EXPECT_EQ(stats.reason, StopReason::DONE);
    // At 1 m/s the odometry passes 0.45 m at 0.5 s
    EXPECT_NEAR(stats.end_time, 0.5, 1e-9);
    EXPECT_DOUBLE_EQ(robot.v(), 0.0);
}

TEST(TestRunner, StopsWhenAnObserverSaysSo)
{
    FakeRobot robot;
    SimulationClock clock(0.01, [](real_t) {});
    DiffDriveRunner runner(clock, robot);
    std::vector<real_t> seen;
    runner.add_observer(
        [&](real_t t, DiffDriveInterfaceBase &)
        {
            seen.push_back(t);
            return t < 0.3 - 1e-9;
        });
    DriveApp app(0.1, 100.0);

    const auto stats = runner.run(app);
    EXPECT_EQ(stats.reason, StopReason::OBSERVER);
    ASSERT_EQ(seen.size(), 4u);
    EXPECT_NEAR(seen.back(), 0.3, 1e-9);
}

TEST(TestRunner, RejectsAControlPeriodThatIsNotPositive)
{
    FakeRobot robot;
    SimulationClock clock(0.01, [](real_t) {});
    DiffDriveRunner runner(clock, robot);
    DriveApp app(0.0, 1.0);
    EXPECT_THROW(runner.run(app), std::invalid_argument);
    EXPECT_EQ(app.n_setups, 0u);
}

TEST(TestRunner, RunsTheSameAppInRealTime)
{
    FakeRobot robot;
    RealTimeClock clock;
    DiffDriveRunner runner(clock, robot);
    DriveApp app(0.02, 0.1);

    const auto stats = runner.run(app);
    EXPECT_EQ(stats.reason, StopReason::DONE);
    EXPECT_GE(stats.end_time, 0.1);
    EXPECT_LT(stats.end_time, 0.5);
}

// ---------------------------------------------------------------------------
// A camera with a backend
// ---------------------------------------------------------------------------

#ifdef BITSIM_OPENCV
class FakeCameraBackend : public bitsim::sensors::backends::CameraBackendBase
{
  public:
    FakeCameraBackend() : CameraBackendBase("FAKE") {}
    void connect() override { connected = true; }
    void disconnect() override { connected = false; }
    std::optional<bitsim::sensors::backends::CameraFrame> latest_frame() const override
    {
        return frame;
    }
    bool is_alive() const override { return frame.has_value(); }

    std::optional<bitsim::sensors::backends::CameraFrame> frame;
    bool connected{false};
};

TEST(TestDownwardCameraBackend, TakesTheLatestFrameResized)
{
    using bitsim::sensors::DownwardCamera;

    DownwardCamera::Config config;
    config.image_width = 40;
    config.image_height = 30;
    DownwardCamera camera(config, "FrontCamera");
    auto backend = std::make_shared<FakeCameraBackend>();
    camera.set_backend(backend);
    camera.init();
    EXPECT_EQ(camera.backend_type_str(), "FAKE");

    // No frame yet: white
    const auto &white = camera.read_values();
    ASSERT_EQ(white.size(), 40u * 30u);
    EXPECT_DOUBLE_EQ(white.front(), 1.0);
    EXPECT_EQ(camera.frame_index(), 0u);

    // A frame twice the size, black on its left half: the left half of the image is black
    cv::Mat image(60, 80, CV_8UC3, cv::Scalar(255, 255, 255));
    image(cv::Rect(0, 0, 40, 60)).setTo(cv::Scalar(0, 0, 0));
    backend->frame = bitsim::sensors::backends::CameraFrame{image, 7, {}};
    const auto &values = camera.read_values();
    ASSERT_EQ(values.size(), 40u * 30u);
    EXPECT_EQ(camera.last_image().cols, 40);
    EXPECT_EQ(camera.last_image().rows, 30);
    EXPECT_EQ(camera.frame_index(), 7u);
    EXPECT_NEAR(values[15 * 40 + 5], 0.0, 1e-9);  // left
    EXPECT_NEAR(values[15 * 40 + 35], 1.0, 1e-9); // right

    // The line it sees is on the robot's left
    const auto points = camera.line_points(camera.last_image());
    ASSERT_FALSE(points.empty());
    EXPECT_GT(points.front()[1], 0.0);
}
#endif

// ---------------------------------------------------------------------------
// A robot on a board
// ---------------------------------------------------------------------------

#ifdef BITSIM_MQTT
// A board whose encoders report what the test says
class FakeBoard : public bitsim::boards::DCMotorBoardBase
{
  public:
    void connect() override { connected = true; }
    uint_t n_motors() const noexcept override { return 2; }
    void set_target_speed(uint_t channel, real_t speed) override { targets.at(channel) = speed; }
    void update() override {}
    std::optional<bitsim::boards::MotorChannelState> motor_state(uint_t channel) const override
    {
        return bitsim::boards::MotorChannelState{angles.at(channel), 0.0,
                                                 std::chrono::steady_clock::now()};
    }
    bool is_alive() const override { return true; }

    std::vector<real_t> targets{0.0, 0.0};
    std::vector<real_t> angles{0.0, 0.0};
    bool connected{false};
};

nlohmann::json board_robot(const std::string &motor_backend = "MQTT")
{
    return nlohmann::json{
        {"robot-data", {{"wheel_radius", 0.05}, {"axle_length", 0.2}, {"max_speed", 1.0}}},
        {"motors", {{"backend", motor_backend}}},
        {"sensors", {{"sensors", nlohmann::json::object()}}}};
}

TEST(TestBoardDiffDriveRobot, CommandsTheWheelsAndKeepsTheOdometry)
{
    using bitsim::runtime::BoardDiffDriveRobot;

    auto board = std::make_shared<FakeBoard>();
    BoardDiffDriveRobot robot(board);
    robot.load(board_robot());
    robot.connect();
    EXPECT_TRUE(board->connected);

    // 0.2 m/s turning left at 1 rad/s: the wheels at (0.2 -/+ 0.1) / 0.05 rad/s
    robot.set_velocity(0.2, 1.0);
    robot.sync(0.0);
    EXPECT_NEAR(board->targets[0], 2.0, 1e-9);
    EXPECT_NEAR(board->targets[1], 6.0, 1e-9);
    EXPECT_TRUE(robot.is_ready());

    // Both wheels turn 2 rad: 0.1 m straight ahead
    board->angles = {2.0, 2.0};
    robot.sync(0.1);
    const auto pose = robot.odometry();
    EXPECT_NEAR(pose.x, 0.1, 1e-9);
    EXPECT_NEAR(pose.y, 0.0, 1e-9);
    EXPECT_NEAR(pose.yaw, 0.0, 1e-9);

    robot.stop();
    robot.sync(0.2);
    EXPECT_DOUBLE_EQ(board->targets[0], 0.0);
    EXPECT_DOUBLE_EQ(board->targets[1], 0.0);
}

TEST(TestBoardDiffDriveRobot, RefusesSimulatedDevices)
{
    using bitsim::runtime::BoardDiffDriveRobot;

    BoardDiffDriveRobot robot(std::make_shared<FakeBoard>());
    EXPECT_THROW(robot.load(board_robot("SIMULATION")), std::logic_error);

    auto j = board_robot();
    j["sensors"]["sensors"]["front-sonar"] = {
        {"type", "ultrasonic-range"}, {"backend", "SIMULATION"}, {"name", "FrontSonar"}};
    EXPECT_THROW(robot.load(j), std::logic_error);
    EXPECT_THROW(robot.set_velocity(0.1, 0.0), std::logic_error);
}

TEST(TestBoardDiffDriveRobot, ReadsEachSensorOnTheTopicOfItsRobotAndKey)
{
    using bitsim::runtime::BoardDiffDriveRobot;
    using bitsim::sensors::backends::MQTT_IMUBackend;
    using bitsim::sensors::backends::MQTT_UltrasonicBackend;

    auto j = board_robot();
    j["mqtt"] = {{"robot", "odysseus"}, {"broker", "tcp://pi:1883"}};
    j["sensors"]["sensors"]["imu"] = {{"type", "imu"}, {"backend", "MQTT"}};
    j["sensors"]["sensors"]["front-sonar"] = {{"type", "ultrasonic-range"},
                                              {"backend", "MQTT"},
                                              {"name", "FrontSonar"},
                                              {"device", "sonar0"},
                                              {"broker", "tcp://other:1883"}};

    BoardDiffDriveRobot robot(std::make_shared<FakeBoard>());
    robot.load(j);

    const auto imu = robot.sensors().get<bitsim::sensors::IMUSensor>("imu");
    ASSERT_TRUE(imu);
    const auto imu_backend = std::dynamic_pointer_cast<MQTT_IMUBackend>(imu->imu_backend());
    ASSERT_TRUE(imu_backend);
    EXPECT_EQ(imu_backend->channel().topic(), "odysseus/imu/data");
    EXPECT_EQ(imu_backend->channel().config().broker, "tcp://pi:1883");

    // what the sensor's section sets itself stays
    const auto sonar = robot.sensors().get<bitsim::sensors::UltrasonicSensor>("FrontSonar");
    ASSERT_TRUE(sonar);
    const auto sonar_backend =
        std::dynamic_pointer_cast<MQTT_UltrasonicBackend>(sonar->range_backend());
    ASSERT_TRUE(sonar_backend);
    EXPECT_EQ(sonar_backend->channel().topic(), "odysseus/sonar0/data");
    EXPECT_EQ(sonar_backend->channel().config().broker, "tcp://other:1883");
}

TEST(TestBoardDiffDriveRobot, BuildsMagnetometersAndGPSReceiversOnTheBoard)
{
    using bitsim::runtime::BoardDiffDriveRobot;
    using bitsim::sensors::backends::MQTT_GPSBackend;
    using bitsim::sensors::backends::MQTT_MagnetometerBackend;

    auto j = board_robot();
    j["mqtt"] = {{"robot", "odysseus"}};
    j["sensors"]["sensors"]["compass"] = {{"type", "magnetometer"}, {"backend", "MQTT"}};
    j["sensors"]["sensors"]["gps"] = {{"type", "gps"}, {"backend", "MQTT"}, {"update_rate", 5.0}};

    BoardDiffDriveRobot robot(std::make_shared<FakeBoard>());
    robot.load(j);

    const auto compass = robot.sensors().get<bitsim::sensors::MagnetometerSensor>("compass");
    ASSERT_TRUE(compass);
    const auto compass_backend =
        std::dynamic_pointer_cast<MQTT_MagnetometerBackend>(compass->magnetometer_backend());
    ASSERT_TRUE(compass_backend);
    EXPECT_EQ(compass_backend->channel().topic(), "odysseus/compass/data");

    const auto gps = robot.sensors().get<bitsim::sensors::GPSSensor>("gps");
    ASSERT_TRUE(gps);
    const auto gps_backend = std::dynamic_pointer_cast<MQTT_GPSBackend>(gps->gps_backend());
    ASSERT_TRUE(gps_backend);
    EXPECT_EQ(gps_backend->channel().topic(), "odysseus/gps/data");
    EXPECT_DOUBLE_EQ(gps_backend->sampling_period(), 0.2);

    // a battery monitor, such as an INA219 on the board
    j["sensors"]["sensors"]["battery"] = {{"type", "battery-monitor"}, {"backend", "MQTT"}};
    robot.load(j);
    const auto battery = robot.sensors().get<bitsim::sensors::BatteryMonitorSensor>("battery");
    ASSERT_TRUE(battery);
    const auto battery_backend =
        std::dynamic_pointer_cast<bitsim::sensors::backends::MQTT_BatteryMonitorBackend>(
            battery->battery_monitor_backend());
    ASSERT_TRUE(battery_backend);
    EXPECT_EQ(battery_backend->channel().topic(), "odysseus/battery/data");

    // a board has no simulation to read a magnetometer from
    j["sensors"]["sensors"]["compass"]["backend"] = "SIMULATION";
    EXPECT_THROW(robot.load(j), std::logic_error);
}
#endif

} // namespace
