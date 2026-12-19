// The same line following application in the simulation and on the board. The application,
// LineFollowerApp in line_follower_app.h, sees the robot only through
// bitsim::runtime::DiffDriveInterfaceBase and time only through a bitsim::runtime::Runner, so the
// same code runs on both:
//
// - in the simulation, the robot is a CHRONO_DiffDriveRobot whose camera looks at a drawn track,
//   and the clock is a SimulationClock: waiting for the next tick steps Chrono;
// - on the board, a Raspberry Pi on the robot, the robot is a BoardDiffDriveRobot: its motors are
//   on an Arduino that it talks to over MQTT, and its camera is the Pi camera, read from the Pi's
//   MJPEG stream. The clock is a RealTimeClock: waiting sleeps.
//
// Usage:
//   sim_to_board_line_following [--real-time] [--time-limit s]
//   sim_to_board_line_following --board [--broker url] [--camera-url url] [--robot file]
//                               [--time-limit s]

#include "bitsim/bitsim_config.h"

#if defined(BITSIM_OPENCV) && (defined(BITSIM_CHRONO) || defined(BITSIM_MQTT))

#include "line_follower_app.h"

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/clock.h"
#include "bitsim/runtime/runner.h"
#include "bitsim/sensors/downward_camera.h"
#include "bitsim/utils/io/print_utils.h"

#ifdef BITSIM_CHRONO
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>
#endif

#ifdef BITSIM_MQTT
#include "bitsim/boards/arduino/dc_arduino_board_impl.h"
#include "bitsim/network/messages.h"
#include "bitsim/runtime/board_diff_drive_robot.h"

#include <atomic>
#include <csignal>
#include <thread>
#endif

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace sim_to_board
{

using bitsim::runtime::DiffDriveInterfaceBase;
using bitsim::runtime::DiffDriveRunner;
using bitsim::runtime::StopReason;

const real_t PI = bitsim::consts::maths::PI;
const real_t PRINT_PERIOD = 1.0; // [s]

struct Options
{
    bool board{false};
    bool real_time{false};
    real_t time_limit{120.0}; // [s]
    std::string broker{"tcp://localhost:1883"};
    std::string camera_url; // empty: the url of the robot file
    std::string robot_file{"board_robot.json"};
};

const char *stop_reason(StopReason reason)
{
    switch (reason)
    {
    case StopReason::DONE:
        return "the robot gave up: no line";
    case StopReason::DURATION:
        return "the time limit";
    case StopReason::OBSERVER:
        return "stopped";
    }
    return "";
}

void print_header()
{
    std::cout << "   t [s]   odometry x [m]   y [m]   yaw [deg]   line left [m]   v [m/s]   "
                 "omega [rad/s]";
}

void print_row(real_t t, const DiffDriveInterfaceBase::Pose &odometry, const LineFollowerApp &app)
{
    std::cout << std::fixed << std::setprecision(2) << std::setw(8) << t << std::setprecision(3)
              << std::setw(17) << odometry.x << std::setw(8) << odometry.y << std::setprecision(1)
              << std::setw(12) << odometry.yaw * 180.0 / PI << std::setprecision(3) << std::setw(16)
              << (app.line().found ? std::to_string(app.line().left).substr(0, 6) : "lost")
              << std::setw(10) << app.v() << std::setw(16) << app.omega();
}

// ---------------------------------------------------------------------------
// In the simulation
// ---------------------------------------------------------------------------

#ifdef BITSIM_CHRONO

using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;
using bitsim::sensors::FloorImage;

const std::string SIM_ROBOT_FILE = bitsim::consts::ROBOTS_DIR + "/bitsim_diff_drive_robot.json";
const real_t STEP_SIZE = 0.01; // [s] of Chrono

// The track: a dark line around a stadium, two straights of 2 m joined by half circles of radius
// 0.8 m, centred on the origin. The robot drives it counterclockwise
class Track
{
  public:
    static constexpr real_t HALF_STRAIGHT = 1.0; // [m]
    static constexpr real_t RADIUS = 0.8;        // [m]
    static constexpr real_t LINE_WIDTH = 0.025;  // [m]
    static constexpr real_t PIXEL = 0.005;       // [m]

    // How far a point is from the middle of the line [m]
    static real_t distance(real_t x, real_t y)
    {
        if (std::abs(x) <= HALF_STRAIGHT)
        {
            return std::abs(std::abs(y) - RADIUS);
        }
        const real_t cx = x > 0.0 ? HALF_STRAIGHT : -HALF_STRAIGHT;
        return std::abs(std::hypot(x - cx, y) - RADIUS);
    }

    static real_t length() { return 4.0 * HALF_STRAIGHT + 2.0 * PI * RADIUS; }

    static std::shared_ptr<FloorImage> floor()
    {
        return std::make_shared<FloorImage>(
            FloorImage::draw(2.0 * (HALF_STRAIGHT + RADIUS) + 1.0, 2.0 * RADIUS + 1.0, PIXEL,
                             [](real_t x, real_t y) { return distance(x, y) < 0.5 * LINE_WIDTH; }));
    }
};

int run_simulation(const Options &options)
{
    chrono::ChSystemNSC system;
    system.SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, -bitsim::consts::maths::G));
    system.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
    system.SetSolverType(chrono::ChSolver::Type::BARZILAIBORWEIN);
    system.GetSolver()->AsIterative()->SetMaxIterations(40);

    auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    material->SetFriction(0.8f);
    material->SetRestitution(0.1f);
    auto ground = chrono_types::make_shared<chrono::ChBodyEasyBox>(20.0, 20.0, 0.1, 1000.0, false,
                                                                   true, material);
    ground->SetPos(chrono::ChVector3d(0.0, 0.0, -0.05));
    ground->SetFixed(true);
    system.Add(ground);

    // On the bottom straight, heading along it: counterclockwise
    const real_t x0 = -0.5;
    const real_t y0 = -Track::RADIUS;
    CHRONO_DiffDriveRobot robot;
    robot.load(std::filesystem::path(SIM_ROBOT_FILE));
    robot.set_world_pose(x0, y0, 0.0);
    robot.add_to_sys(system);

    const auto floor = Track::floor();
    robot.get_camera()->set_floor(floor);
    robot.set_floor([floor](real_t x, real_t y) { return floor->reflectance(x, y); });

    // Waiting for the next tick steps the motors and Chrono
    bitsim::runtime::SimulationClock clock(
        STEP_SIZE,
        [&](real_t dt)
        {
            robot.update(dt);
            system.DoStepDynamics(dt);
        },
        options.real_time ? 1.0 : 0.0);

    LineFollowerApp app;
    DiffDriveRunner runner(clock, robot);

    // What only the simulation knows: where the robot really is. The application never sees it
    real_t error_sum = 0.0;
    real_t max_error = 0.0;
    uint_t n_errors = 0;
    real_t travelled_angle = 0.0;
    real_t last_angle = std::atan2(y0, x0);
    real_t next_print = 0.0;
    bool lap = false;
    runner.add_observer(
        [&](real_t t, DiffDriveInterfaceBase &io)
        {
            const auto centre = robot.axle_center();
            const real_t error = Track::distance(centre.x(), centre.y());
            error_sum += error;
            max_error = std::max(max_error, error);
            ++n_errors;

            const real_t angle = std::atan2(centre.y(), centre.x());
            travelled_angle += std::remainder(angle - last_angle, 2.0 * PI);
            last_angle = angle;

            if (t + 1e-9 >= next_print)
            {
                next_print += PRINT_PERIOD;
                print_row(t, io.odometry(), app);
                std::cout << std::setw(14) << error << "\n";
            }
            lap = travelled_angle >= 2.0 * PI;
            return !lap;
        });

    bitsim::utils::io::print_title("The line follower in the simulation");
    std::cout << "A track of " << std::setprecision(2) << Track::length()
              << " m; the robot starts on it at (" << x0 << ", " << y0 << ")\n\n";
    print_header();
    std::cout << "   off line [m]\n";

    DiffDriveRunner::Options run;
    run.duration = options.time_limit;
    const auto stats = runner.run(app, run);

    // How far the odometry has drifted from where the robot really is
    const auto odometry = robot.odometry();
    const real_t odometry_x = x0 + odometry.x;
    const real_t odometry_y = y0 + odometry.y;
    const auto centre = robot.axle_center();

    std::cout << std::setprecision(3) << "\n"
              << (lap ? "The robot went once around the track in "
                      : "The robot did not finish a lap; it stopped at ")
              << stats.end_time << " s of simulation"
              << (lap ? std::string() : std::string(" (") + stop_reason(stats.reason) + ")") << "\n"
              << "  " << stats.n_steps << " steps of the application, " << app.n_images()
              << " camera images, " << app.n_lost_images() << " without the line\n"
              << "  off the line: mean " << error_sum / std::max<uint_t>(n_errors, 1) << " m, max "
              << max_error << " m\n"
              << "  the odometry is "
              << std::hypot(centre.x() - odometry_x, centre.y() - odometry_y)
              << " m from where the robot really is" << std::endl;
    return lap ? 0 : 1;
}

#endif // BITSIM_CHRONO

// ---------------------------------------------------------------------------
// On the board
// ---------------------------------------------------------------------------

#ifdef BITSIM_MQTT

using bitsim::runtime::BoardDiffDriveRobot;

std::atomic<bool> interrupted{false};

void on_interrupt(int) { interrupted = true; }

int run_board(const Options &options)
{
    std::ifstream file(options.robot_file);
    if (!file)
    {
        std::cerr << "Cannot open the robot file " << options.robot_file << std::endl;
        return 1;
    }
    auto robot_file = nlohmann::json::parse(file);
    if (!options.camera_url.empty())
    {
        robot_file.at("sensors").at("sensors").at("front-camera")["url"] = options.camera_url;
    }

    // The Arduino that drives the motors, as in the real_dc_motors example: the robot's name comes
    // from the mqtt section of the robot file, so it talks on odysseus/motors/command and /state
    robot_file["mqtt"]["broker"] = options.broker;
    bitsim::boards::arduino::DCArduinoBoardImpl::Config config;
    config.read(
        bitsim::network::device_section(robot_file.at("motors"), "motors", robot_file.at("mqtt")));
    auto board = std::make_shared<bitsim::boards::arduino::DCArduinoBoardImpl>(config);

    BoardDiffDriveRobot robot(board);
    robot.load(robot_file);
    robot.connect();

    bitsim::utils::io::print_title("The line follower on the board");
    std::cout << "Motors on a board at " << options.broker << ", camera at "
              << robot_file["sensors"]["sensors"]["front-camera"]["url"].get<std::string>()
              << "\nWaiting for the board and the camera..." << std::flush;

    // Wait until the board reports on the motors and the camera sends frames
    bitsim::runtime::RealTimeClock waiting;
    while (!robot.is_ready() && waiting.now() < 10.0 && !interrupted)
    {
        robot.sync(waiting.now());
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (!robot.is_ready())
    {
        std::cerr << "\nNot ready after 10 s: is the board connected to the broker, and is the "
                     "camera server running?"
                  << std::endl;
        return 1;
    }
    std::cout << " ready. Ctrl+C stops the robot\n\n";

    LineFollowerApp app;
    bitsim::runtime::RealTimeClock clock;
    DiffDriveRunner runner(clock, robot);
    real_t next_print = 0.0;
    runner.add_observer(
        [&](real_t t, DiffDriveInterfaceBase &io)
        {
            if (t + 1e-9 >= next_print)
            {
                next_print += PRINT_PERIOD;
                print_row(t, io.odometry(), app);
                std::cout << "\n";
            }
            return !interrupted && robot.is_ready();
        });

    print_header();
    std::cout << "\n";
    DiffDriveRunner::Options run;
    run.duration = options.time_limit;
    const auto stats = runner.run(app, run);

    std::cout << std::setprecision(3) << "\nStopped after " << stats.end_time << " s ("
              << (stats.reason == StopReason::OBSERVER && !interrupted ? "the board or camera "
                                                                         "went quiet"
                                                                       : stop_reason(stats.reason))
              << ")\n"
              << "  " << stats.n_steps << " steps of the application, " << app.n_images()
              << " camera images, " << app.n_lost_images() << " without the line\n"
              << "  " << clock.n_overruns() << " late ticks, the latest "
              << 1000.0 * clock.max_lateness() << " ms late; " << stats.n_skips
              << " times ticks were skipped" << std::endl;
    return 0;
}

#endif // BITSIM_MQTT

} // namespace sim_to_board

int main(int argc, char **argv)
{
    using namespace sim_to_board;

    Options options;
    try
    {
        for (int i = 1; i < argc; ++i)
        {
            const std::string arg = argv[i];
            auto value = [&]() -> std::string
            {
                if (i + 1 >= argc)
                {
                    throw std::invalid_argument(arg + " needs a value");
                }
                return argv[++i];
            };
            if (arg == "--board")
            {
                options.board = true;
            }
            else if (arg == "--real-time")
            {
                options.real_time = true;
            }
            else if (arg == "--time-limit")
            {
                options.time_limit = std::stod(value());
            }
            else if (arg == "--broker")
            {
                options.broker = value();
            }
            else if (arg == "--camera-url")
            {
                options.camera_url = value();
            }
            else if (arg == "--robot")
            {
                options.robot_file = value();
            }
            else
            {
                throw std::invalid_argument("unknown argument " + arg);
            }
        }

        if (options.board)
        {
#ifdef BITSIM_MQTT
            std::signal(SIGINT, on_interrupt);
            return run_board(options);
#else
            std::cerr << "The board needs bitsim built with ENABLE_MQTT=ON" << std::endl;
            return 1;
#endif
        }
#ifdef BITSIM_CHRONO
        return run_simulation(options);
#else
        std::cerr << "The simulation needs bitsim built with ENABLE_CHRONO=ON; on the board, run "
                     "it with --board"
                  << std::endl;
        return 1;
#endif
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error: " << e.what() << "\n\nUsage:\n"
                  << "  " << argv[0] << " [--real-time] [--time-limit s]\n"
                  << "  " << argv[0]
                  << " --board [--broker url] [--camera-url url] [--robot file] [--time-limit s]"
                  << std::endl;
        return 1;
    }
}

#else
#include <iostream>
int main()
{
    std::cerr << "You need bitsim built with OpenCV, and with Chrono for the simulation or MQTT "
                 "for the board: ENABLE_OPENCV=ON and ENABLE_CHRONO=ON or ENABLE_MQTT=ON"
              << std::endl;
    return 1;
}
#endif
