// Sensors at different rates, feeding an estimator, on the robot.
//
// The software stack of the earlier examples now drives the Chrono robot: its tasks read the
// robot's sensors and command its wheels, and the StackSimulation steps the robot between them.
// The robot drives a square of 1 m sides by its estimated pose:
//
// - imu_driver reads the IMU every 5 ms (200 Hz) and publishes on /imu;
// - odometry reads the wheel encoders every 20 ms (50 Hz) and publishes on /odom;
// - sonar_driver reads the front sonar every 100 ms (10 Hz) and publishes on /sonar;
// - estimator turns the gyroscope into a heading and the odometry's distance into a position,
//   and publishes the pose on /pose;
// - controller, every 20 ms, drives the square from the latest pose, stops if the sonar hears
//   something close ahead, and publishes the command on /cmd_vel;
// - motor_driver, released by each command, applies it to the wheels.
//
// Two runs: the estimator released by each IMU sample, and then every 20 ms, taking the samples
// queued since its last job. Each run says how old the data behind each input was, and how far the
// estimate ended from where the robot really is.
//
// Usage: multi_rate_sensors

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/control/diff_drive_velocity_cmd.h"
#include "bitsim/estimation/gyro_heading.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/geometry/rotations.h"
#include "bitsim/maths/math_utils.h"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/runtime/chrono_diff_drive_plant.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/diff_drive_tasks.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/sensor_task.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/sensors/messages/sensor_reading.h"

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::control::DiffDriveVelocityCmd;
using bitsim::geometry::Pose;
using bitsim::maths::wrap_angle;
using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;
using bitsim::runtime::CHRONO_DiffDrivePlant;
using bitsim::runtime::ConstantExecutionTime;
using bitsim::runtime::DiffDriveCommandTask;
using bitsim::runtime::DiffDriveInterfaceBase;
using bitsim::runtime::DiffDriveOdometryTask;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::Publisher;
using bitsim::runtime::SchedulingPolicy;
using bitsim::runtime::SensorTask;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::Subscription;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskConfig;
using bitsim::runtime::TaskContextBase;
using bitsim::sensors::SensorReading;

const std::string ROBOT_FILE = bitsim::consts::ROBOTS_DIR + "/bitsim_diff_drive_robot.json";

const real_t PLANT_STEP = 0.005;  // [s] of Chrono, as in first_robot_app
const real_t RUN_STEP = 0.1;      // [s] between two checks of whether the square is done
const real_t MAX_RUN_TIME = 40.0; // [s]
const real_t CHART_FROM = 2.000;  // [s]
const real_t CHART_TO = 2.008;    // [s]
const real_t CHART_STEP = 0.0001; // [s] a column of the chart

// The rates and the execution times of the tasks
const real_t IMU_PERIOD = 0.005;       // [s]
const real_t ODOMETRY_PERIOD = 0.020;  // [s]
const real_t SONAR_PERIOD = 0.100;     // [s]
const real_t CONTROL_PERIOD = 0.020;   // [s]
const real_t ESTIMATOR_PERIOD = 0.020; // [s] in the second run

// The square, and how the controller drives it
const real_t SIDE = 1.0;               // [m]
const real_t SPEED = 0.3;              // [m/s] along a side
const real_t HEADING_GAIN = 3.0;       // [1/s] holding the heading of a side
const real_t TURN_GAIN = 2.5;          // [1/s] turning on the spot
const real_t MAX_TURN_RATE = 1.0;      // [rad/s]
const real_t HEADING_TOLERANCE = 0.01; // [rad] when a turn is done
const real_t STOP_DISTANCE = 0.25;     // [m] the sonar stops the robot closer than this

// The positions of the gyroscope's vertical axis and of the range in a SensorReading
const uint_t GYRO_Z = 5;
const uint_t RANGE = 0;

const real_t PI = bitsim::consts::maths::PI;

// Stand still: no speed, no turn
const DiffDriveVelocityCmd STOP{0.0, 0.0};

// Turns the gyroscope into a heading and the odometry's distance into a position. It integrates
// each sample over the time since the one before, by their stamps
class EstimatorTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    Pose pose() const { return Pose::planar(x_, y_, heading_.heading()); }

  private:
    Subscription<SensorReading> imu_;
    Subscription<DiffDriveInterfaceBase::Pose> odometry_;
    Publisher<Pose> pose_;
    bitsim::estimation::GyroHeading heading_{0.0, 0.0};
    std::optional<real_t> last_stamp_;
    std::optional<DiffDriveInterfaceBase::Pose> last_odometry_;
    real_t x_{0.0};
    real_t y_{0.0};
};

void EstimatorTask::setup(TaskContextBase &context)
{
    imu_ = context.subscribe<SensorReading>("/imu");
    odometry_ = context.subscribe<DiffDriveInterfaceBase::Pose>("/odom");
    pose_ = context.advertise<Pose>("/pose");
}

void EstimatorTask::run(TaskContextBase &context)
{
    for (const auto &sample : context.take(imu_))
    {
        if (last_stamp_)
        {
            heading_.update(sample.value().values.at(GYRO_Z), sample.stamp - *last_stamp_);
        }
        last_stamp_ = sample.stamp;
    }
    if (const auto odometry = context.latest(odometry_))
    {
        // The distance driven since the last odometry, along the odometry's heading, goes along
        // the gyroscope's
        const auto &now = odometry->value();
        if (last_odometry_)
        {
            const auto distance = (now.x - last_odometry_->x) * std::cos(now.yaw) +
                                  (now.y - last_odometry_->y) * std::sin(now.yaw);
            x_ += distance * std::cos(heading_.heading());
            y_ += distance * std::sin(heading_.heading());
        }
        last_odometry_ = now;
    }
    context.publish(pose_, pose());
}

// Drives the square from the latest pose: a side, holding its heading, until it has gone SIDE,
// then a quarter turn on the spot, four times. It stops if the sonar hears something too close
class ControllerTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    bool done() const noexcept { return stopped_ || (n_sides_ == 4 && !turning_); }
    bool stopped() const noexcept { return stopped_; }

    // When the controller found the square done [s, by its clock]
    real_t done_time() const noexcept { return done_time_; }

  private:
    DiffDriveVelocityCmd decide_(const Pose &pose);

    Subscription<Pose> pose_;
    Subscription<SensorReading> sonar_;
    Publisher<DiffDriveVelocityCmd> command_;
    real_t heading_{0.0};
    real_t start_x_{0.0};
    real_t start_y_{0.0};
    bool turning_{false};
    uint_t n_sides_{0};
    bool stopped_{false};
    real_t done_time_{0.0};
};

void ControllerTask::setup(TaskContextBase &context)
{
    pose_ = context.subscribe<Pose>("/pose");
    sonar_ = context.subscribe<SensorReading>("/sonar");
    command_ = context.advertise<DiffDriveVelocityCmd>("/cmd_vel");
}

void ControllerTask::run(TaskContextBase &context)
{
    if (done())
    {
        return;
    }
    if (const auto sonar = context.latest(sonar_))
    {
        stopped_ = sonar->value().values.at(RANGE) < STOP_DISTANCE;
    }
    const auto pose = context.latest(pose_);
    const auto command = stopped_ || !pose ? STOP : decide_(pose->value());
    context.publish(command_, command);
    if (done())
    {
        done_time_ = context.now();
    }
}

DiffDriveVelocityCmd ControllerTask::decide_(const Pose &pose)
{
    const auto yaw = bitsim::geometry::to_yaw_pitch_roll(pose.rotation).yaw;
    if (turning_)
    {
        // The heading still to turn, the short way round: wrap_angle brings it into (-pi, pi]
        const auto error = wrap_angle(heading_ - yaw);
        if (std::abs(error) >= HEADING_TOLERANCE)
        {
            return {0.0, std::clamp(TURN_GAIN * error, -MAX_TURN_RATE, MAX_TURN_RATE)};
        }
        turning_ = false;
        start_x_ = pose.position.x();
        start_y_ = pose.position.y();
        if (done())
        {
            return STOP;
        }
    }
    if (std::hypot(pose.position.x() - start_x_, pose.position.y() - start_y_) >= SIDE)
    {
        ++n_sides_;
        heading_ = wrap_angle(heading_ + PI / 2.0);
        turning_ = true;
        return STOP;
    }
    return {SPEED, HEADING_GAIN * wrap_angle(heading_ - yaw)};
}

TaskConfig build_task_config(const std::string &name, real_t period, real_t execution,
                             bitsim::int_t priority, const std::vector<std::string> &triggers = {})
{
    TaskConfig config;
    config.name = name;
    config.process = "robot";
    config.period = period;
    config.triggers = triggers;
    config.priority = priority;
    config.execution = std::make_shared<ConstantExecutionTime>(execution);
    return config;
}

// The Chrono system, with a floor, and the robot on it at the origin, heading along x
struct World
{
    World();

    chrono::ChSystemNSC system;
    std::shared_ptr<CHRONO_DiffDriveRobot> robot{std::make_shared<CHRONO_DiffDriveRobot>()};
};

World::World()
{
    system.SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, -bitsim::consts::maths::G));
    system.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
    auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    material->SetFriction(0.8f);
    auto ground = chrono_types::make_shared<chrono::ChBodyEasyBox>(20.0, 20.0, 0.1, 1000.0, true,
                                                                   true, material);
    ground->SetPos(chrono::ChVector3d(0.0, 0.0, -0.05));
    ground->SetFixed(true);
    system.Add(ground);

    robot->load(std::filesystem::path(ROBOT_FILE));
    robot->set_world_pose(0.0, 0.0, 0.0);
    robot->add_to_sys(system);
    robot->set_floor([](real_t, real_t) { return 0.9; });
}

// What a run gives
struct RunResult
{
    StackReport report;
    Pose estimate;
    Pose truth;
    real_t done_time;
    bool stopped;
};

// One process, its threads FIFO by rate: the motor driver first, then the drivers, the estimator
// and the controller
RunResult run(bool estimator_on_imu)
{
    World world;
    auto estimator = std::make_shared<EstimatorTask>();
    auto controller = std::make_shared<ControllerTask>();
    auto plant = std::make_shared<CHRONO_DiffDrivePlant>(world.system, world.robot);

    StackSimulation sim;
    ProcessConfig robot_process;
    robot_process.name = "robot";
    robot_process.core = "core0";
    robot_process.policy = SchedulingPolicy::FIFO;
    robot_process.priority = 50;
    sim.add_core({"core0"}).add_process(robot_process).set_plant(plant, PLANT_STEP);

    const auto sensor = [&](const std::string &name) { return world.robot->sensors().get(name); };
    sim.add_task(build_task_config("motor_driver", 0.0, 0.0001, 95, {"/cmd_vel"}),
                 std::make_shared<DiffDriveCommandTask>(world.robot, "/cmd_vel"))
        .add_task(build_task_config("imu_driver", IMU_PERIOD, 0.0002, 90),
                  std::make_shared<SensorTask>(sensor("IMU"), "/imu"))
        .add_task(build_task_config("odometry", ODOMETRY_PERIOD, 0.0003, 85),
                  std::make_shared<DiffDriveOdometryTask>(world.robot, "/odom"))
        .add_task(build_task_config("sonar_driver", SONAR_PERIOD, 0.0005, 80),
                  std::make_shared<SensorTask>(sensor("FrontSonar"), "/sonar"))
        .add_task(estimator_on_imu ? build_task_config("estimator", 0.0, 0.001, 75, {"/imu"})
                                   : build_task_config("estimator", ESTIMATOR_PERIOD, 0.001, 75),
                  estimator)
        .add_task(build_task_config("controller", CONTROL_PERIOD, 0.002, 70), controller);

    while (!controller->done() && sim.now() < MAX_RUN_TIME)
    {
        sim.run_until(sim.now() + RUN_STEP);
    }
    const auto centre = world.robot->axle_center();
    return {sim.report(), estimator->pose(),
            Pose::planar(centre.x(), centre.y(), world.robot->heading()), controller->done_time(),
            controller->stopped()};
}

real_t yaw_of(const Pose &pose) { return bitsim::geometry::to_yaw_pitch_roll(pose.rotation).yaw; }

void show(const std::string &title, bool estimator_on_imu)
{
    const auto result = run(estimator_on_imu);
    const auto &report = result.report;
    const auto age = [&](const std::string &task, const std::string &topic)
    {
        std::ostringstream text;
        text << std::fixed << std::setprecision(2) << "mean " << std::setw(6)
             << 1000.0 * report.task(task).mean_input_age(topic) << "   max " << std::setw(6)
             << 1000.0 * report.task(task).max_input_age(topic);
        return text.str();
    };
    std::cout << title << "\n\n"
              << report.chart({"motor_driver", "imu_driver", "odometry", "sonar_driver",
                               "estimator", "controller"},
                              CHART_FROM, CHART_TO, CHART_STEP)
              << '\n'
              << report.summary() << '\n'
              << "How old the data behind each input was when it was used [ms]:\n"
              << "  estimator   /imu     " << age("estimator", "/imu") << '\n'
              << "  estimator   /odom    " << age("estimator", "/odom") << '\n'
              << "  controller  /pose    " << age("controller", "/pose") << '\n'
              << "  controller  /sonar   " << age("controller", "/sonar") << "\n\n"
              << std::fixed << std::setprecision(2) << "The square "
              << (result.stopped ? "was cut short by the sonar" : "was done") << " at "
              << result.done_time << " s. Where the robot ended:\n"
              << std::setprecision(3) << "  truth      x = " << std::setw(7)
              << result.truth.position.x() << " m   y = " << std::setw(7)
              << result.truth.position.y() << " m   yaw = " << std::setw(7) << std::setprecision(2)
              << yaw_of(result.truth) * 180.0 / PI << " deg\n"
              << std::setprecision(3) << "  estimate   x = " << std::setw(7)
              << result.estimate.position.x() << " m   y = " << std::setw(7)
              << result.estimate.position.y() << " m   yaw = " << std::setw(7)
              << std::setprecision(2) << yaw_of(result.estimate) * 180.0 / PI << " deg\n"
              << "The estimate is " << std::setprecision(1)
              << 1000.0 * (result.estimate.position - result.truth.position).head<2>().norm()
              << " mm and " << std::setprecision(2)
              << wrap_angle(yaw_of(result.estimate) - yaw_of(result.truth)) * 180.0 / PI
              << " deg from the truth\n\n";
}

} // namespace

int main()
{
    show("1. The estimator released by each IMU sample, at 200 Hz", true);
    show("2. The estimator every 20 ms, taking the samples queued since its last job", false);
    return 0;
}
