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
// While it runs, the application prints what it decides, when it decides it, and the observer
// prints every second where the robot is, where its odometry thinks it is, the tick and the
// wall-clock time.
//
// Usage: first_robot_app [--side <m>] [--csv <file>] [--render] [--record <dir>] [--trace]
//
// --render shows the run in a window, in real time: the square the application means to drive,
// the path the robot really takes, the path its odometry thinks it takes, and the sonar's beam.
// --record <dir> also writes the window to <dir>, RECORD_RATE pictures a second of simulation.
// --trace prints every tick: the clocks, the sensors read and, when step() ran, what it decided
// and how long it took. The window shows the same in its top left corner.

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

#ifdef BITSIM_IRRLICHT
#include "bitsim/sensors/backends/sim_ultrasound_backend.h"
#include "bitsim/utils/render/irrlicht_scene.h"
#include "bitsim/utils/render/irrlicht_utils.h"
#include <chrono_irrlicht/ChIrrTools.h>
#include <chrono_irrlicht/ChVisualSystemIrrlicht.h>
#endif

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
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
const real_t PRINT_PERIOD = 1.0;  // [s] of simulation between two lines of where the robot is
const real_t RENDER_RATE = 50.0;  // [frames/s] of simulation shown by --render
const real_t RECORD_RATE = 10.0;  // [frames/s] of simulation written by --record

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
/// It also keeps a record of itself, as a robot's software would to be debugged: which sensors it
/// was handed last, and, for its last decision, what it decided from, what it commanded and how
/// long that took on the wall clock.
///
class SquareApp final : public DiffDriveApp
{
  public:
    /// @brief What step() sends to the robot; none keeps the last command
    struct Command
    {
        real_t v{0.0};
        real_t omega{0.0};
        bool stop{false};
    };

    /// @brief The last decision: when, from what, what it commanded and how long it took
    struct Decision
    {
        uint_t n{0};
        real_t t{-1.0};
        Pose odometry;
        real_t sonar_distance{0.0};
        real_t sonar_time{-1.0};
        std::optional<Command> command;
        real_t duration{0.0}; // [s] on the wall clock
    };

    explicit SquareApp(real_t side) : side_(side) {}

    real_t control_period() const override { return CONTROL_PERIOD; }
    void setup(DiffDriveInterfaceBase &robot) override;
    void on_sensors(const std::vector<sensor_ptr> &read, real_t t) override;
    void step(real_t t, DiffDriveInterfaceBase &robot) override;
    bool done() const override { return stopped_early_ || (n_sides_ == 4 && !turning_); }

    real_t gyro_heading() const noexcept { return gyro_heading_; }
    real_t sonar_distance() const noexcept { return sonar_distance_; }
    bool stopped_early() const noexcept { return stopped_early_; }

    /// @return What the application is doing, in words
    std::string state() const;

    /// @return The names of the sensors last handed to on_sensors(), and when
    const std::vector<std::string> &last_read() const noexcept { return last_read_; }
    real_t last_read_time() const noexcept { return last_read_time_; }

    const Decision &last_decision() const noexcept { return decision_; }

  private:
    std::optional<Command> decide_(real_t t, const Pose &pose);
    std::optional<Command> turn_(real_t t, const Pose &pose);
    Command drive_(real_t t, const Pose &pose);

    real_t side_;
    std::shared_ptr<bitsim::sensors::IMUSensor> imu_;
    std::shared_ptr<bitsim::sensors::UltrasonicSensor> sonar_;
    Pose start_;
    real_t heading_{0.0};
    bool turning_{false};
    uint_t n_sides_{0};
    real_t gyro_heading_{0.0};
    real_t last_imu_time_{-1.0};
    real_t sonar_distance_{0.0};
    real_t sonar_time_{-1.0};
    bool too_close_{false};
    bool stopped_early_{false};
    std::vector<std::string> last_read_;
    real_t last_read_time_{-1.0};
    Decision decision_;
};

// What the application decides, as it decides it
void say(real_t t, const std::string &what)
{
    std::cout << "[app]  t = " << std::fixed << std::setprecision(2) << std::setw(5) << t << " s  "
              << what << std::endl;
}

std::string degrees(real_t angle)
{
    std::ostringstream text;
    // + 0.0 turns -0 into 0
    text << std::fixed << std::setprecision(0) << std::round(angle * 180.0 / PI) + 0.0 << " deg";
    return text.str();
}

void SquareApp::setup(DiffDriveInterfaceBase &robot)
{
    imu_ = robot.sensors().get<bitsim::sensors::IMUSensor>("IMU");
    sonar_ = robot.sensors().get<bitsim::sensors::UltrasonicSensor>("FrontSonar");
    start_ = robot.odometry();
    say(0.0, "side 1 of 4: driving " + degrees(heading_));
}

std::string SquareApp::state() const
{
    if (stopped_early_)
    {
        return "stopped: something too close ahead";
    }
    if (done())
    {
        return "done";
    }
    if (turning_)
    {
        return "turning to " + degrees(heading_);
    }
    return "side " + std::to_string(n_sides_ + 1) + " of 4: driving " + degrees(heading_);
}

void SquareApp::on_sensors(const std::vector<sensor_ptr> &read, real_t t)
{
    last_read_.clear();
    last_read_time_ = t;
    for (const auto &sensor : read)
    {
        last_read_.push_back(sensor->sensor_name());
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
            sonar_distance_ = sonar_->distance();
            sonar_time_ = t;
            too_close_ = sonar_distance_ < STOP_DISTANCE;
        }
    }
}

void SquareApp::step(real_t t, DiffDriveInterfaceBase &robot)
{
    const auto start = std::chrono::steady_clock::now();
    const auto pose = robot.odometry();
    const auto command = decide_(t, pose);
    if (command && command->stop)
    {
        robot.stop();
    }
    else if (command)
    {
        robot.set_velocity(command->v, command->omega);
    }
    const auto duration =
        std::chrono::duration<real_t>(std::chrono::steady_clock::now() - start).count();
    decision_ = {decision_.n + 1, t, pose, sonar_distance_, sonar_time_, command, duration};
}

std::optional<SquareApp::Command> SquareApp::decide_(real_t t, const Pose &pose)
{
    if (too_close_)
    {
        stopped_early_ = true;
        std::ostringstream what;
        what << "the sonar hears something " << std::setprecision(2) << sonar_distance_
             << " m ahead: stopping";
        say(t, what.str());
        return Command{0.0, 0.0, true};
    }
    if (turning_)
    {
        return turn_(t, pose);
    }
    return drive_(t, pose);
}

std::optional<SquareApp::Command> SquareApp::turn_(real_t t, const Pose &pose)
{
    const auto error = wrap_angle(heading_ - pose.yaw);
    if (std::abs(error) < HEADING_TOLERANCE)
    {
        turning_ = false;
        start_ = pose;
        say(t, done() ? std::string("the odometry says the turn is done; the square is done")
                      : "the odometry says the turn is done; side " + std::to_string(n_sides_ + 1) +
                            " of 4: driving " + degrees(heading_));
        return std::nullopt;
    }
    return Command{0.0, std::clamp(TURN_GAIN * error, -MAX_TURN_RATE, MAX_TURN_RATE)};
}

SquareApp::Command SquareApp::drive_(real_t t, const Pose &pose)
{
    if (std::hypot(pose.x - start_.x, pose.y - start_.y) >= side_)
    {
        ++n_sides_;
        heading_ = wrap_angle(heading_ + PI / 2.0);
        turning_ = true;
        say(t, "the odometry says side " + std::to_string(n_sides_) + " is done; turning to " +
                   degrees(heading_));
        return Command{0.0, 0.0};
    }
    return Command{SPEED, HEADING_GAIN * wrap_angle(heading_ - pose.yaw)};
}

/// @brief What the observer knows of the run besides the robot: the tick, the simulation time,
/// and how much wall-clock and CPU time the run has taken so far [s]
struct TickInfo
{
    uint_t n{0};
    real_t t{0.0};
    real_t wall{0.0};
    real_t cpu{0.0};
};

bool same_time(real_t a, real_t b) { return std::abs(a - b) < 1.0e-9; }

// The sensors the application was handed at the time t, by name
std::string read_at(const SquareApp &app, real_t t)
{
    if (!same_time(app.last_read_time(), t) || app.last_read().empty())
    {
        return "nothing";
    }
    std::string names;
    for (const auto &name : app.last_read())
    {
        names += (names.empty() ? "" : ", ") + name;
    }
    return names;
}

std::string command_text(const std::optional<SquareApp::Command> &command)
{
    if (!command)
    {
        return "nothing new, the last command stands";
    }
    if (command->stop)
    {
        return "stop";
    }
    std::ostringstream text;
    text << std::fixed << std::setprecision(2) << "v = " << command->v
         << " m/s, omega = " << command->omega << " rad/s";
    return text.str();
}

#ifdef BITSIM_IRRLICHT
// The tick, the clocks, the sensors read and the last decision, a line each
std::vector<std::string> describe(const TickInfo &tick, const SquareApp &app)
{
    std::vector<std::string> lines;
    std::ostringstream line;
    line << std::fixed << std::setprecision(2) << "tick " << tick.n << "   simulation " << tick.t
         << " s   wall clock " << tick.wall << " s   CPU " << tick.cpu << " s   ("
         << (tick.wall > 0.0 ? tick.t / tick.wall : 0.0) << " x real time)";
    lines.push_back(line.str());
    lines.push_back("read at this tick: " + read_at(app, tick.t));

    const auto &decision = app.last_decision();
    if (decision.t < 0.0)
    {
        lines.emplace_back("no step() yet");
        return lines;
    }
    line.str("");
    line << std::fixed << std::setprecision(2) << "last step(): #" << decision.n << " at "
         << decision.t << " s, " << std::setprecision(0) << 1000.0 * (tick.t - decision.t)
         << " ms ago, took " << std::setprecision(1) << 1.0e6 * decision.duration
         << " us on the wall clock";
    lines.push_back(line.str());
    line.str("");
    line << std::fixed << std::setprecision(3) << "  decided from: odometry ("
         << decision.odometry.x << ", " << decision.odometry.y << ") m, "
         << degrees(decision.odometry.yaw);
    if (decision.sonar_time >= 0.0)
    {
        line << std::setprecision(2) << "; FrontSonar " << decision.sonar_distance << " m, read "
             << std::setprecision(0) << 1000.0 * (decision.t - decision.sonar_time) << " ms before";
    }
    lines.push_back(line.str());
    lines.push_back("  commanded: " + command_text(decision.command));
    lines.push_back("  now: " + app.state());
    lines.emplace_back("  not used to decide: the IMU (its gyroscope is integrated, to compare), "
                       "LineSensor, RearSonar, FrontCamera");
    return lines;
}
#endif

// Where the robot is and where its odometry thinks it is, once a second
void print_where(const TickInfo &tick, const Pose &truth, const Pose &odometry)
{
    std::cout << "[sim]  t = " << std::fixed << std::setprecision(2) << std::setw(5) << tick.t
              << " s  tick " << std::setw(4) << tick.n << "  wall " << std::setw(5) << tick.wall
              << " s  truth (" << std::setprecision(3) << std::setw(6) << truth.x << ", "
              << std::setw(6) << truth.y << ") m " << std::setprecision(1) << std::setw(6)
              << truth.yaw * 180.0 / PI << " deg   odometry (" << std::setprecision(3)
              << std::setw(6) << odometry.x << ", " << std::setw(6) << odometry.y << ") m "
              << std::setprecision(1) << std::setw(6) << odometry.yaw * 180.0 / PI
              << " deg   off by " << std::setprecision(0) << std::setw(3)
              << 1000.0 * std::hypot(odometry.x - truth.x, odometry.y - truth.y) << " mm"
              << std::endl;
}

// One tick: the clocks, the sensors read and, if step() ran, the decision
void print_trace(const TickInfo &tick, const SquareApp &app)
{
    std::cout << "[tick] " << std::setw(5) << tick.n << "  t = " << std::fixed
              << std::setprecision(3) << std::setw(6) << tick.t << " s  wall " << std::setw(6)
              << tick.wall << " s  cpu " << std::setw(6) << tick.cpu << " s  read "
              << read_at(app, tick.t);
    const auto &decision = app.last_decision();
    if (same_time(decision.t, tick.t))
    {
        std::cout << "  | step #" << decision.n << " took " << std::setprecision(1)
                  << 1.0e6 * decision.duration << " us: " << command_text(decision.command);
    }
    std::cout << '\n';
}

// Where the robot really is, as a pose in the plane
Pose true_pose(const CHRONO_DiffDriveRobot &robot)
{
    const auto centre = robot.axle_center();
    return {centre.x(), centre.y(), robot.heading()};
}

#ifdef BITSIM_IRRLICHT
///
/// The window: the robot from above the square, with the square the application means to drive
/// (grey), the path the robot really takes (yellow), the path its odometry thinks it takes
/// (magenta), and the sonar's beam. Only the simulation can draw this: the application knows the
/// odometry's path but never the true one.
///
class Display
{
  public:
    Display(chrono::ChSystem &system, const CHRONO_DiffDriveRobot &robot, real_t side,
            const std::string &record);

    /// @brief Show the robot at a tick; false once the window is closed
    bool show(const TickInfo &tick, const SquareApp &app, const Pose &truth, const Pose &odometry);

  private:
    void draw_square_();
    void draw_panel_(const std::vector<std::string> &lines);
    void draw_sonar_(real_t distance);

    const CHRONO_DiffDriveRobot &robot_;
    real_t side_;
    chrono::irrlicht::ChVisualSystemIrrlicht vis_;
    bitsim::utils::render::FrameRecorder recorder_;
    bitsim::utils::render::Trail true_trail_{0.01, 0.011};
    bitsim::utils::render::Trail odometry_trail_{0.01, 0.012};
};

Display::Display(chrono::ChSystem &system, const CHRONO_DiffDriveRobot &robot, real_t side,
                 const std::string &record)
    : robot_(robot), side_(side), recorder_(record, RECORD_RATE)
{
    vis_.AttachSystem(&system);
    vis_.SetWindowSize(1280, 720);
    vis_.SetWindowTitle("A first robot application: a square driven by the odometry");
    vis_.SetCameraVertical(chrono::CameraVerticalDir::Z);
    vis_.Initialize();
    // Above and behind the square's start, looking at its centre
    vis_.AddCamera({0.5 * side, -0.55 * side - 0.3, 0.9 * side + 0.5},
                   {0.5 * side, 0.4 * side, 0.0});
    // A soft light: the typical lights wash the colours out
    vis_.AddLightDirectional(60.0, 60.0, chrono::ChColor(0.45f, 0.45f, 0.45f),
                             chrono::ChColor(0.05f, 0.05f, 0.05f),
                             chrono::ChColor(0.55f, 0.55f, 0.55f));
}

bool Display::show(const TickInfo &tick, const SquareApp &app, const Pose &truth,
                   const Pose &odometry)
{
    const real_t t = tick.t;
    if (!vis_.Run())
    {
        return false;
    }
    true_trail_.add(truth.x, truth.y);
    odometry_trail_.add(odometry.x, odometry.y);

    vis_.BeginScene();
    vis_.Render();
    // A grid of 25 cm squares, for scale
    chrono::irrlicht::tools::drawGrid(&vis_, 0.25, 0.25, 24, 24,
                                      chrono::ChCoordsysd(chrono::ChVector3d(0.0, 0.0, 0.002)),
                                      chrono::ChColor(0.6f, 0.6f, 0.6f));
    draw_square_();
    true_trail_.draw(vis_, chrono::ChColor(1.0f, 0.8f, 0.0f), 3.0);
    odometry_trail_.draw(vis_, chrono::ChColor(0.9f, 0.1f, 0.9f), 2.0);
    draw_sonar_(app.sonar_distance());
    draw_panel_(describe(tick, app));

    std::ostringstream text;
    text << std::fixed << std::setprecision(1) << "t = " << t << " s   " << app.state()
         << "   odometry off by " << std::setprecision(0)
         << 1000.0 * std::hypot(odometry.x - truth.x, odometry.y - truth.y)
         << " mm   heading: true " << std::setprecision(1) << truth.yaw * 180.0 / PI
         << ", odometry " << odometry.yaw * 180.0 / PI << ", gyro "
         << wrap_angle(app.gyro_heading()) * 180.0 / PI << " deg   sonar " << std::setprecision(2)
         << app.sonar_distance() << " m   yellow: truth, magenta: odometry";
    bitsim::utils::render::draw_status_bar(vis_, text.str());
    vis_.EndScene();

    recorder_.record(vis_, t);
    return true;
}

void Display::draw_square_()
{
    const std::vector<chrono::ChVector3d> corners{
        {0.0, 0.0, 0.005}, {side_, 0.0, 0.005}, {side_, side_, 0.005}, {0.0, side_, 0.005}};
    for (std::size_t i = 0; i < corners.size(); ++i)
    {
        bitsim::utils::render::irr_draw_line(vis_, corners[i], corners[(i + 1) % corners.size()],
                                             chrono::ChColor(0.35f, 0.35f, 0.35f), 2.0);
    }
}

// The lines on a light panel in the top left corner
void Display::draw_panel_(const std::vector<std::string> &lines)
{
    auto *driver = vis_.GetVideoDriver();
    auto *font = vis_.GetGUIEnvironment()->getSkin()->getFont();
    const int line_height = static_cast<int>(font->getDimension(L"Ag").Height) + 4;
    int width = 0;
    for (const auto &line : lines)
    {
        const std::wstring text(line.begin(), line.end());
        width = std::max(width, static_cast<int>(font->getDimension(text.c_str()).Width));
    }
    driver->draw2DRectangle(
        irr::video::SColor(200, 250, 250, 250),
        irr::core::rect<irr::s32>(0, 0, width + 20,
                                  line_height * static_cast<int>(lines.size()) + 12));
    int y = 8;
    for (const auto &line : lines)
    {
        const std::wstring text(line.begin(), line.end());
        font->draw(text.c_str(), irr::core::rect<irr::s32>(10, y, width + 20, y + line_height),
                   irr::video::SColor(255, 20, 20, 20));
        y += line_height;
    }
}

void Display::draw_sonar_(real_t distance)
{
    const auto backend =
        std::dynamic_pointer_cast<bitsim::sensors::backends::SIM_UltrasonicBackend>(
            robot_.get_sonar()->range_backend());
    if (!backend)
    {
        return;
    }
    const auto &frame = robot_.get_chassis()->GetFrameRefToAbs();
    const auto &position = backend->position();
    const chrono::ChVector3d start =
        frame.TransformPointLocalToParent({position[0], position[1], position[2]});
    const chrono::ChVector3d direction = frame.TransformDirectionLocalToParent({1.0, 0.0, 0.0});
    const auto colour = distance < STOP_DISTANCE ? chrono::ChColor(1.0f, 0.1f, 0.1f)
                                                 : chrono::ChColor(0.2f, 0.8f, 0.2f);
    bitsim::utils::render::irr_draw_line(vis_, start, start + direction * distance, colour);
}
#endif

} // namespace

int main(int argc, char **argv)
{
    real_t side = 1.0;
    std::string csv = "first_robot_app.csv";
    bool render = false;
    bool trace = false;
    std::string record;
    for (int i = 1; i < argc; ++i)
    {
        const std::string option = argv[i];
        if (option == "--side" && i + 1 < argc)
        {
            side = std::atof(argv[++i]);
        }
        else if (option == "--csv" && i + 1 < argc)
        {
            csv = argv[++i];
        }
        else if (option == "--render")
        {
            render = true;
        }
        else if (option == "--trace")
        {
            trace = true;
        }
        else if (option == "--record" && i + 1 < argc)
        {
            render = true;
            record = argv[++i];
        }
        else
        {
            std::cerr << "Usage: first_robot_app [--side <m>] [--csv <file>] [--render] "
                         "[--record <dir>] [--trace]\n";
            return 1;
        }
    }
#ifndef BITSIM_IRRLICHT
    if (render)
    {
        std::cerr << "--render and --record need bitsim configured with BITSIM_IRRLICHT=ON\n";
        return 1;
    }
#endif

    // The Chrono system and a floor
    chrono::ChSystemNSC system;
    system.SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, -bitsim::consts::maths::G));
    system.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
    auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    material->SetFriction(0.8f);
    auto ground = chrono_types::make_shared<chrono::ChBodyEasyBox>(20.0, 20.0, 0.1, 1000.0, true,
                                                                   true, material);
    ground->GetVisualShape(0)->SetColor(chrono::ChColor(0.95f, 0.95f, 0.92f));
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

    // Waiting for the next tick steps the motors and Chrono: as fast as it can, or, in a window,
    // as fast as the wall clock
    bitsim::runtime::SimulationClock clock(
        STEP_SIZE,
        [&](real_t dt)
        {
            robot.update(dt);
            system.DoStepDynamics(dt);
        },
        render ? 1.0 : 0.0);
    bitsim::runtime::DiffDriveRunner runner(clock, robot);
    SquareApp app(side);

#ifdef BITSIM_IRRLICHT
    std::optional<Display> display;
    if (render)
    {
        display.emplace(system, robot, side, record);
    }
#endif

    std::cout << "A square of " << side << " m sides, driven by the odometry"
              << (render ? ", in a window, in real time" : "") << "\n\n";

    // The observer: what only the simulation knows. It counts the ticks and times the run, logs the
    // truth next to the odometry every LOG_EVERY ticks, prints it every PRINT_PERIOD, with --trace
    // prints every tick and, with --render, shows it all
    std::ofstream log(csv);
    log << "t,x,y,yaw,odometry_x,odometry_y,odometry_yaw\n";
    TickInfo tick;
    real_t next_print = PRINT_PERIOD;
    real_t next_frame = 0.0;
    const auto wall_start = std::chrono::steady_clock::now();
    const auto cpu_start = std::clock();
    runner.add_observer(
        [&](real_t t, DiffDriveInterfaceBase &robot_interface)
        {
            ++tick.n;
            tick.t = t;
            tick.wall = std::chrono::duration<real_t>(std::chrono::steady_clock::now() - wall_start)
                            .count();
            tick.cpu = static_cast<real_t>(std::clock() - cpu_start) / CLOCKS_PER_SEC;

            const auto truth = true_pose(robot);
            const auto odometry = robot_interface.odometry();
            if ((tick.n - 1) % LOG_EVERY == 0)
            {
                log << t << ',' << truth.x << ',' << truth.y << ',' << truth.yaw << ','
                    << odometry.x << ',' << odometry.y << ',' << odometry.yaw << '\n';
            }
            if (trace)
            {
                print_trace(tick, app);
            }
            if (t + 1.0e-9 >= next_print)
            {
                next_print += PRINT_PERIOD;
                print_where(tick, truth, odometry);
            }
#ifdef BITSIM_IRRLICHT
            if (display && t + 1.0e-9 >= next_frame)
            {
                next_frame += 1.0 / RENDER_RATE;
                return display->show(tick, app, truth, odometry);
            }
#else
            (void)next_frame;
#endif
            return true;
        });

    bitsim::runtime::DiffDriveRunner::Options options;
    options.duration = MAX_RUN_TIME;
    const auto stats = runner.run(app, options);

    const auto truth = true_pose(robot);
    const auto odometry = robot.odometry();
    const bool done = stats.reason == bitsim::runtime::StopReason::DONE;
    const bool closed = stats.reason == bitsim::runtime::StopReason::OBSERVER;
    std::cout << std::defaultfloat << "\nThe run\n"
              << "  ended by    "
              << (done     ? "the application"
                  : closed ? "closing the window"
                           : "the time limit")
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
