// A first robot application: drive a square, seeing the robot only through its interface.
//
// The application, SquareApp, is the robot's software. It sees the robot only through a
// DiffDriveInterfaceBase: it commands a speed and a rate of turn, reads its odometry, the pose its
// wheel encoders give, and is handed its sensors' readings as they come. It never knows where the
// robot really is. A Runner runs it on the Chrono robot, with a SimulationClock whose waiting steps
// the motors and the Chrono system.
//
// What only the simulation knows, where the robot really is, goes in an observer, which the runner
// calls after every tick and which is not part of the application. It logs the true pose next to
// the odometry, so the run shows how far the odometry drifts from the truth.
//
// Usage: first_robot_app [--side <m>] [--csv <file>]

#include "bitsim/bitsim_config.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/maths/math_utils.h"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/runtime/clock.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/robot_app.h"
#include "bitsim/runtime/runner.h"
#include "bitsim/sensors/imu_sensor.h"
#include "bitsim/sensors/ultrasonic_sensor.h"

#ifdef BITSIM_OPENCV
#include "bitsim/sensors/downward_camera.h"
#endif

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::maths::wrap_angle;
using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;
using bitsim::runtime::DiffDriveApp;
using bitsim::runtime::DiffDriveInterfaceBase;
using Pose = DiffDriveInterfaceBase::Pose;

const real_t PI = bitsim::consts::maths::PI;

// The robot, from the robots directory
const std::string ROBOT_FILE = bitsim::consts::ROBOTS_DIR + "/bitsim_diff_drive_robot.json";

// The simulation
const real_t STEP_SIZE = 0.005;   // [s] of Chrono
const real_t MAX_RUN_TIME = 60.0; // [s] of simulation, at most
const uint_t LOG_EVERY = 5;       // ticks between two rows of the log

// The application
const real_t CONTROL_PERIOD = 0.02;    // [s] between two calls of step()
const real_t SPEED = 0.3;              // [m/s] along a side
const real_t HEADING_GAIN = 3.0;       // [1/s] holding the heading of a side
const real_t TURN_GAIN = 2.5;          // [1/s] turning on the spot
const real_t MAX_TURN_RATE = 1.0;      // [rad/s]
const real_t HEADING_TOLERANCE = 0.01; // [rad] when a turn is done
const real_t STOP_DISTANCE = 0.25;     // [m] the sonar stops the robot closer than this

///
/// The robot's software: four sides of a square, driven by the odometry. It drives a side, holding
/// its heading, until the odometry says it has gone far enough, turns on the spot until the
/// odometry says it has turned a quarter, and does that four times. It stops early if the sonar
/// hears something too close ahead.
///
/// on_sensors() takes the readings as the runner reads them, each sensor at its own rate: the IMU,
/// whose gyroscope it integrates into a heading of its own, to compare with the odometry's, and the
/// sonar. step() decides and commands, every CONTROL_PERIOD.
///
class SquareApp final : public DiffDriveApp
{
  public:
    explicit SquareApp(real_t side) : side_(side) {}

    real_t control_period() const override { return CONTROL_PERIOD; }
    void setup(DiffDriveInterfaceBase &robot) override;
    void on_sensors(const std::vector<sensor_ptr> &read, real_t t) override;
    void step(real_t t, DiffDriveInterfaceBase &robot) override;
    bool done() const override { return stopped_early_ || (n_sides_ == 4 && !turning_); }

    real_t gyro_heading() const noexcept { return gyro_heading_; }
    bool stopped_early() const noexcept { return stopped_early_; }

  private:
    void turn_(const Pose &pose, DiffDriveInterfaceBase &robot);
    void drive_(const Pose &pose, DiffDriveInterfaceBase &robot);

    real_t side_;
    std::shared_ptr<bitsim::sensors::IMUSensor> imu_;
    std::shared_ptr<bitsim::sensors::UltrasonicSensor> sonar_;
    Pose start_;
    real_t heading_{0.0};
    bool turning_{false};
    uint_t n_sides_{0};
    real_t gyro_heading_{0.0};
    real_t last_imu_time_{-1.0};
    bool too_close_{false};
    bool stopped_early_{false};
};

void SquareApp::setup(DiffDriveInterfaceBase &robot)
{
    imu_ = robot.sensors().get<bitsim::sensors::IMUSensor>("IMU");
    sonar_ = robot.sensors().get<bitsim::sensors::UltrasonicSensor>("FrontSonar");
    start_ = robot.odometry();
}

void SquareApp::on_sensors(const std::vector<sensor_ptr> &read, real_t t)
{
    for (const auto &sensor : read)
    {
        if (sensor == imu_)
        {
            if (last_imu_time_ >= 0.0)
            {
                gyro_heading_ += imu_->angular_velocity()[2] * (t - last_imu_time_);
            }
            last_imu_time_ = t;
        }
        else if (sensor == sonar_)
        {
            too_close_ = sonar_->distance() < STOP_DISTANCE;
        }
    }
}

void SquareApp::step(real_t, DiffDriveInterfaceBase &robot)
{
    if (too_close_)
    {
        robot.stop();
        stopped_early_ = true;
        return;
    }
    const auto pose = robot.odometry();
    if (turning_)
    {
        turn_(pose, robot);
    }
    else
    {
        drive_(pose, robot);
    }
}

void SquareApp::turn_(const Pose &pose, DiffDriveInterfaceBase &robot)
{
    const auto error = wrap_angle(heading_ - pose.yaw);
    if (std::abs(error) < HEADING_TOLERANCE)
    {
        turning_ = false;
        start_ = pose;
        return;
    }
    robot.set_velocity(0.0, std::clamp(TURN_GAIN * error, -MAX_TURN_RATE, MAX_TURN_RATE));
}

void SquareApp::drive_(const Pose &pose, DiffDriveInterfaceBase &robot)
{
    if (std::hypot(pose.x - start_.x, pose.y - start_.y) >= side_)
    {
        ++n_sides_;
        heading_ = wrap_angle(heading_ + PI / 2.0);
        turning_ = true;
        robot.set_velocity(0.0, 0.0);
        return;
    }
    robot.set_velocity(SPEED, HEADING_GAIN * wrap_angle(heading_ - pose.yaw));
}

// Where the robot really is, as a pose in the plane
Pose true_pose(const CHRONO_DiffDriveRobot &robot)
{
    const auto centre = robot.axle_center();
    return {centre.x(), centre.y(), robot.heading()};
}

} // namespace

int main(int argc, char **argv)
{
    real_t side = 1.0;
    std::string csv = "first_robot_app.csv";
    for (int i = 1; i + 1 < argc; i += 2)
    {
        const std::string option = argv[i];
        if (option == "--side")
        {
            side = std::atof(argv[i + 1]);
        }
        else if (option == "--csv")
        {
            csv = argv[i + 1];
        }
        else
        {
            std::cerr << "Usage: first_robot_app [--side <m>] [--csv <file>]\n";
            return 1;
        }
    }

    // The Chrono system and a floor
    chrono::ChSystemNSC system;
    system.SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, -bitsim::consts::maths::G));
    system.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
    auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    material->SetFriction(0.8f);
    auto ground = chrono_types::make_shared<chrono::ChBodyEasyBox>(20.0, 20.0, 0.1, 1000.0, false,
                                                                   true, material);
    ground->SetPos(chrono::ChVector3d(0.0, 0.0, -0.05));
    ground->SetFixed(true);
    system.Add(ground);

    // The robot, at the origin heading along x, on a white floor
    CHRONO_DiffDriveRobot robot;
    robot.load(std::filesystem::path(ROBOT_FILE));
    robot.set_world_pose(0.0, 0.0, 0.0);
    robot.add_to_sys(system);
    robot.set_floor([](real_t, real_t) { return 0.9; });
#ifdef BITSIM_OPENCV
    robot.get_camera()->set_floor(std::make_shared<bitsim::sensors::FloorImage>(
        bitsim::sensors::FloorImage::draw(4.0, 4.0, 0.01, [](real_t, real_t) { return false; })));
#endif

    // Waiting for the next tick steps the motors and Chrono
    bitsim::runtime::SimulationClock clock(STEP_SIZE,
                                           [&](real_t dt)
                                           {
                                               robot.update(dt);
                                               system.DoStepDynamics(dt);
                                           });
    bitsim::runtime::DiffDriveRunner runner(clock, robot);

    // The observer: what only the simulation knows, logged every LOG_EVERY ticks
    std::ofstream log(csv);
    log << "t,x,y,yaw,odometry_x,odometry_y,odometry_yaw\n";
    uint_t n_ticks = 0;
    runner.add_observer(
        [&](real_t t, DiffDriveInterfaceBase &robot_interface)
        {
            if (n_ticks++ % LOG_EVERY == 0)
            {
                const auto truth = true_pose(robot);
                const auto odometry = robot_interface.odometry();
                log << t << ',' << truth.x << ',' << truth.y << ',' << truth.yaw << ','
                    << odometry.x << ',' << odometry.y << ',' << odometry.yaw << '\n';
            }
            return true;
        });

    SquareApp app(side);
    bitsim::runtime::DiffDriveRunner::Options options;
    options.duration = MAX_RUN_TIME;
    const auto stats = runner.run(app, options);

    const auto truth = true_pose(robot);
    const auto odometry = robot.odometry();
    const bool done = stats.reason == bitsim::runtime::StopReason::DONE;
    std::cout << "A square of " << side << " m sides, driven by the odometry\n\n"
              << "The run\n"
              << "  ended by    " << (done ? "the application" : "the time limit")
              << (app.stopped_early() ? ", which stopped early: something was too close ahead" : "")
              << "\n"
              << "  time        " << std::setprecision(3) << stats.end_time << " s\n"
              << "  ticks       " << stats.n_ticks << ", of which " << stats.n_steps
              << " called step(), every " << app.control_period() << " s\n\n"
              << "Where the robot ended\n"
              << "  truth       " << truth << "\n"
              << "  odometry    " << odometry << "\n"
              << "  gyroscope   yaw = " << std::fixed << std::setprecision(4) << std::setw(8)
              << wrap_angle(app.gyro_heading()) * 180.0 / PI << " deg\n\n"
              << "The odometry is " << std::setprecision(1)
              << 1000.0 * std::hypot(odometry.x - truth.x, odometry.y - truth.y)
              << " mm from the truth, and its heading " << std::setprecision(2)
              << wrap_angle(odometry.yaw - truth.yaw) * 180.0 / PI << " deg off\n"
              << "The trajectory is in " << csv << "\n";
    return 0;
}
