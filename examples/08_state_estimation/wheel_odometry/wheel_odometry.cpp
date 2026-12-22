// Odometry from the wheel encoders
//
// The imu_heading example again: the differential drive robot follows a line with three
// infrared elements, drives around the boxes on it that its ultrasonic sensor
// finds, and turns by the heading its gyroscope gives. One thing it still took
// from the simulator: how far it drove after crossing the line on its way
// back. Here it works that out from the encoders on its wheels, so the robot
// drives only by its own sensors.
//
// The encoders also give odometry: where the robot is, from how far each wheel
// has turned. The robot keeps two estimates of its pose, both from the
// encoders. One takes its heading from the wheels as well, the other from the
// gyroscope. At the end the example says how far each drifted from the true
// pose over the lap.
//
// Usage: wheel_odometry [--render] [--record DIR] [--no-calibration] [--axle-error PERCENT]
//
// --render shows the simulation in a window, in real time, with the true path
// of the robot and the path its odometry thinks it took. --record DIR also
// writes the window to DIR as frame_00000.png, frame_00001.png, ..., ten a
// second of simulation. --no-calibration skips measuring the gyro's bias.
// --axle-error makes odometry take the wheels to be PERCENT further apart than
// they are, as a robot whose axle length is measured a little wrong would.

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/control/line_detour_driver.h"
#include "bitsim/estimation/diff_drive_odometry.h"
#include "bitsim/estimation/gyro_heading.h"
#include "bitsim/sensors/backends/sim_imu_backend.h"
#include "bitsim/sensors/backends/sim_ultrasound_backend.h"
#include "bitsim/sensors/imu_sensor.h"
#include "bitsim/sensors/infrared_sensor.h"
#include "bitsim/sensors/ultrasonic_sensor.h"
#include "bitsim/utils/render/irrlicht_scene.h"
#include "bitsim/utils/render/irrlicht_utils.h"
#include "bitsim/worlds/chrono_line_following_world.h"

#include <chrono_irrlicht/ChVisualSystemIrrlicht.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace wheel_odometry
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::control::LineDetourDriver;
using bitsim::estimation::DiffDriveOdometry;
using bitsim::estimation::GyroHeading;
using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;
using bitsim::sensors::IMUSensor;
using bitsim::sensors::InfraredSensor;
using bitsim::sensors::UltrasonicSensor;
using bitsim::utils::render::FrameRecorder;
using bitsim::utils::render::InsetCamera;
using bitsim::utils::render::Trail;
using Command = bitsim::control::cmds::DiffDriveVelocityCmd;
using Point = std::array<real_t, 2>;

// The track, the boxes on it and the robot of the line following example
using World = bitsim::worlds::CHRONO_LineFollowingWorld;

const std::string WINDOW_TITLE = "Odometry from the wheel encoders";

const real_t PI = bitsim::consts::maths::PI;
const real_t TIME_LIMIT = 150.0; // [s]
const real_t PRINT_PERIOD = 1.0; // [s]
const real_t RENDER_RATE = 30.0; // [frames/s] of simulation in the window
const real_t RECORD_RATE = 10.0; // [frames/s] of simulation written by --record

// Working out the heading
const real_t CALIBRATION_TIME = 1.0; // [s] standing still to measure the gyro's bias
const real_t TRAIL_STEP = 0.02;      // [m] between the points of the paths in the window

// The camera that looks ahead: where it sits on the chassis, and how it looks
const chrono::ChVector3d CAMERA_POSITION{0.26, 0.0, 0.07}; // from the centre of the chassis
const real_t CAMERA_TILT = 8.0 * PI / 180;                 // [rad] down from the horizon
const real_t CAMERA_FOV = 60.0 * PI / 180;                 // [rad] vertical
const int CAMERA_WIDTH = 384;                              // [pixels] in the window
const int CAMERA_HEIGHT = 216;

// ---------------------------------------------------------------------------
// The heading from the gyroscope
// ---------------------------------------------------------------------------

// The robot's own idea of which way it faces. The gyroscope measures how fast
// the robot turns about the vertical, the z axis of the chassis; adding up
// rate x dt from a known start gives the heading:
//
//     heading(t + dt) = heading(t) + (gyro_z - bias) dt
//
// An error in the rate never goes away: it adds up, and the heading drifts.
// To keep the drift small the robot first stands still for CALIBRATION_TIME.
// It is not turning, so the mean of what the gyroscope reads is its bias.
// bitsim's GyroHeading does both

// ---------------------------------------------------------------------------
// The window
// ---------------------------------------------------------------------------

// The world from above the track, with what the robot's camera sees in the
// top left corner. The camera only shows; the robot does not use it
class Display
{
  public:
    Display(World &world, const std::string &record) : world_(world), recorder_(record, RECORD_RATE)
    {
        // The paper on the ground, as a texture. The visual system takes the
        // shapes of the bodies when it starts, so it goes on first.
        // Irrlicht reads colour pictures more reliably than grey ones
        texture_ =
            (std::filesystem::temp_directory_path() / "bitsim_wheel_odometry_floor.png").string();
        world_.floor().write_texture(texture_);
        // just above the centre of the ground, which is 0.1 thick
        bitsim::utils::render::add_floor_texture(*world_.ground(), world_.config().floor_width,
                                                 world_.config().floor_height, 0.051, texture_);

        vis_.AttachSystem(&world_.system());
        vis_.SetWindowSize(1280, 720);
        vis_.SetWindowTitle(WINDOW_TITLE);
        vis_.SetCameraVertical(chrono::CameraVerticalDir::Z);
        vis_.Initialize();
        vis_.AddCamera({0.0, -3.4, 3.0}, {0.0, -0.1, 0.0});
        // A soft light: the typical lights wash the white paper out
        vis_.AddLightDirectional(60.0, 60.0, chrono::ChColor(0.45f, 0.45f, 0.45f),
                                 chrono::ChColor(0.05f, 0.05f, 0.05f),
                                 chrono::ChColor(0.55f, 0.55f, 0.55f));

        // The robot's camera, in the top left corner. The mouse moves the main
        // camera only
        robot_camera_.emplace(vis_, CAMERA_FOV, CAMERA_WIDTH, CAMERA_HEIGHT);
    }

    // Returns false once the window is closed
    bool show(const InfraredSensor &ir, real_t sonar, const GyroHeading &heading, real_t gyro_z,
              const DiffDriveOdometry &odometry, const DiffDriveOdometry &wheels_only,
              const LineDetourDriver &driver, const Command &command, real_t lap)
    {
        if (!vis_.Run())
        {
            return false;
        }

        vis_.BeginScene();
        vis_.Render();
        wheels_only_trail_.draw(vis_, chrono::ChColor(0.0f, 0.8f, 0.9f), 2.0);
        odometry_trail_.draw(vis_, chrono::ChColor(0.9f, 0.1f, 0.9f), 2.0);
        true_trail_.draw(vis_, chrono::ChColor(1.0f, 0.8f, 0.0f), 1.0);
        draw_sonar_(sonar);
        draw_robot_view_();
        draw_text_(ir, sonar, heading, gyro_z, odometry, wheels_only, driver, command, lap);
        vis_.EndScene();

        recorder_.record(vis_, world_.time());
        return true;
    }

    // Remember where the robot is, and where its two odometries think it is,
    // for the paths in the window
    void add_to_trails(const Point &truth, const Point &odometry, const Point &wheels_only)
    {
        true_trail_.add(truth[0], truth[1]);
        odometry_trail_.add(odometry[0], odometry[1]);
        wheels_only_trail_.add(wheels_only[0], wheels_only[1]);
    }

  private:
    // The sonar's beam, as far as the echo came from
    void draw_sonar_(real_t sonar)
    {
        const auto chassis = world_.robot().get_chassis();
        const auto &frame = chassis->GetFrameRefToAbs();
        const auto sonar_backend =
            std::dynamic_pointer_cast<bitsim::sensors::backends::SIM_UltrasonicBackend>(
                world_.robot().get_sonar()->range_backend());
        const chrono::ChVector3d start = frame.TransformPointLocalToParent(
            sonar_backend
                ? chrono::ChVector3d(sonar_backend->position()[0], sonar_backend->position()[1],
                                     sonar_backend->position()[2])
                : chrono::ChVector3d(0.27, 0, 0.05));
        const chrono::ChVector3d dir = frame.TransformDirectionLocalToParent({1.0, 0.0, 0.0});
        const auto colour = sonar < stop_distance_ ? chrono::ChColor(1.0f, 0.1f, 0.1f)
                                                   : chrono::ChColor(0.2f, 0.8f, 0.2f);
        bitsim::utils::render::irr_draw_line(vis_, start, start + dir * sonar, colour);
    }

    // Render the scene again, into the corner, from the robot's camera
    void draw_robot_view_()
    {
        const auto &frame = world_.robot().get_chassis()->GetFrameRefToAbs();
        const chrono::ChVector3d eye = frame.TransformPointLocalToParent(CAMERA_POSITION);
        const chrono::ChVector3d look = frame.TransformDirectionLocalToParent(
            {std::cos(CAMERA_TILT), 0.0, -std::sin(CAMERA_TILT)});
        const chrono::ChVector3d target = eye + look;
        robot_camera_->draw(eye, target);
    }

    void draw_text_(const InfraredSensor &ir, real_t sonar, const GyroHeading &heading,
                    real_t gyro_z, const DiffDriveOdometry &odometry,
                    const DiffDriveOdometry &wheels_only, const LineDetourDriver &driver,
                    const Command &command, real_t lap)
    {
        (void)command;
        (void)gyro_z;
        const Point p = world_.position();
        std::ostringstream text;
        text << std::fixed << std::setprecision(1) << "t " << world_.time() << " s   lap "
             << 100.0 * lap << " %   infrared " << ir.pattern() << "   sonar "
             << std::setprecision(2) << sonar << " m   heading: imu " << std::setprecision(1)
             << heading.heading() * 180.0 / PI << ", true " << world_.heading() * 180.0 / PI
             << " deg   odometry off by: gyro heading " << std::setprecision(2)
             << std::hypot(odometry.pose().x - p[0], odometry.pose().y - p[1])
             << " m (magenta), wheel heading "
             << std::hypot(wheels_only.pose().x - p[0], wheels_only.pose().y - p[1])
             << " m (cyan)   "
             << (heading.is_calibrating() ? std::string("calibrating") : to_string(driver.state()))
             << "   detours " << driver.n_detours();
        bitsim::utils::render::draw_status_bar(vis_, text.str());
    }

    World &world_;
    // the sonar's beam turns red closer than this, where the robot goes around a box
    const real_t stop_distance_{LineDetourDriver::Parameters{}.stop_distance};
    FrameRecorder recorder_;
    std::string texture_;
    chrono::irrlicht::ChVisualSystemIrrlicht vis_;
    std::optional<InsetCamera> robot_camera_;
    Trail true_trail_{TRAIL_STEP};
    Trail odometry_trail_{TRAIL_STEP};
    Trail wheels_only_trail_{TRAIL_STEP};
};

// ---------------------------------------------------------------------------
// Running it
// ---------------------------------------------------------------------------

struct Options
{
    bool render{false};
    std::string record;
    bool calibrate{true};
    real_t axle_error{0.0}; // [%] of the axle length that odometry assumes
};

Options parse(int argc, char **argv)
{
    Options options;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--render")
        {
            options.render = true;
        }
        else if (arg == "--axle-error" && i + 1 < argc)
        {
            options.axle_error = std::stod(argv[++i]);
        }
        else if (arg == "--no-calibration")
        {
            options.calibrate = false;
        }
        else if (arg == "--record" && i + 1 < argc)
        {
            options.record = argv[++i];
            options.render = true;
        }
        else
        {
            std::cout << "Usage: wheel_odometry [--render] [--record DIR] [--no-calibration] "
                         "[--axle-error PERCENT]\n"
                      << "  --render          show the simulation in a window, in real time\n"
                      << "  --record DIR      also write the window to DIR, " << RECORD_RATE
                      << " frames a second\n"
                      << "  --no-calibration  do not measure the gyro's bias before driving\n"
                      << "  --axle-error P    odometry takes the wheels to be P % further apart"
                      << std::endl;
            std::exit(arg == "--help" || arg == "-h" ? 0 : 1);
        }
    }
    return options;
}

int run(const Options &options)
{
    World world;
    const auto &config = world.config();
    if (!world.robot().get_imu())
    {
        throw std::runtime_error("The robot file " + config.robot_file + " needs an imu");
    }
    auto &robot = world.robot();
    auto &ir = *robot.get_line_sensor();
    auto &sonar = *robot.get_sonar();
    auto &imu = *robot.get_imu();

    std::optional<Display> display;
    if (options.render)
    {
        display.emplace(world, options.record);
    }

    LineDetourDriver driver(world.ir_ahead());
    GyroHeading heading(world.heading(), options.calibrate ? CALIBRATION_TIME : 0.0);

    // Odometry from the encoders, with the heading from the gyroscope, and
    // with the heading from the wheels. The robot starts where it is placed
    auto left = robot.get_motor(CHRONO_DiffDriveRobot::LEFT);
    auto right = robot.get_motor(CHRONO_DiffDriveRobot::RIGHT);
    const auto &data = robot.get_data();
    const real_t axle_length = data.axle_length * (1.0 + 0.01 * options.axle_error);
    DiffDriveOdometry odometry(data.wheel_radius, axle_length);
    DiffDriveOdometry wheels_only(data.wheel_radius, axle_length);
    const DiffDriveOdometry::Pose start{config.start[0], config.start[1], 0.0};
    odometry.reset(start, left->encoder_angle(), right->encoder_angle());
    wheels_only.reset(start, left->encoder_angle(), right->encoder_angle());
    std::cout << std::fixed << std::setprecision(2) << "Track " << 2 * config.track_half_length
              << " x " << 2 * config.track_half_width << " m, line " << config.line_width
              << " m wide, " << config.obstacles.size() << " boxes on it\n"
              << "Infrared: " << ir.n_elements() << " elements, " << world.ir_ahead()
              << " m ahead of the axle, " << 1.0 / ir.backend_ptr()->sampling_period()
              << " readings/s\n"
              << "Sonar: " << sonar.range_backend()->min_distance() << " to "
              << sonar.range_backend()->max_distance() << " m, "
              << 1.0 / sonar.backend_ptr()->sampling_period() << " readings/s\n"
              << "IMU: " << 1.0 / imu.backend_ptr()->sampling_period() << " readings/s, "
              << (options.calibrate ? "measures the gyro's bias first" : "no calibration") << "\n"
              << "Encoders: " << data.wheel_radius << " m wheels, " << data.axle_length
              << " m apart; odometry takes them to be " << std::setprecision(3) << axle_length
              << " m apart\n\n"
              << std::setprecision(2)
              << "    t [s]   x [m]   y [m]  head [deg]  imu [deg]  odo x [m]  odo y [m]  infrared"
                 "  sonar [m]  state      \n";

    const real_t ir_period = ir.backend_ptr()->sampling_period();
    const real_t sonar_period = sonar.backend_ptr()->sampling_period();
    const real_t imu_period = imu.backend_ptr()->sampling_period();
    real_t next_imu = 0.0;
    real_t next_ir = 0.0;
    real_t next_sonar = 0.0;
    real_t next_print = 0.0;
    real_t next_frame = 0.0;
    Command command;

    // Progress around the track, how long the line was under the elements
    // while following it, and whether the robot hit a box
    real_t last_angle = std::atan2(config.start[1], config.start[0]);
    real_t travelled_angle = 0.0;
    real_t follow_time = 0.0;
    real_t lost_time = 0.0;
    real_t longest_lost = 0.0;
    real_t lost_since = 0.0;
    uint_t n_hits = 0;
    bool was_touching = false;
    bool completed = false;
    bool stopped = false;
    bool gave_up = false;

    // How far the heading from the gyroscope, and the two odometries, are
    // from the truth
    real_t max_heading_error = 0.0;
    real_t max_odometry_error = 0.0;
    real_t max_wheels_only_error = 0.0;

    const auto wall_start = std::chrono::steady_clock::now();
    while (world.time() < TIME_LIMIT)
    {
        // Each sensor reads at its own rate. The robot decides what to do
        // whenever the infrared elements read
        if (world.time() + 1e-9 >= next_imu)
        {
            next_imu += imu_period;
            imu.read_values();
            heading.update(imu.angular_velocity()[2], imu_period);

            // The encoders are read with the IMU
            odometry.update(left->encoder_angle(), right->encoder_angle(), heading.heading());
            wheels_only.update(left->encoder_angle(), right->encoder_angle());
        }
        if (world.time() + 1e-9 >= next_sonar)
        {
            next_sonar += sonar_period;
            sonar.read_values();
        }
        if (world.time() + 1e-9 >= next_ir)
        {
            next_ir += ir_period;
            ir.read_values();
            // Stand still while measuring the gyro's bias, then turn by the
            // heading the gyro gives
            command = heading.is_calibrating()
                          ? Command{}
                          : driver.command(ir, sonar.distance(), odometry.distance(),
                                           heading.heading(), ir_period);
            if (driver.has_given_up())
            {
                gave_up = true;
                std::cout << "\nThe robot lost the line for "
                          << driver.parameters().follow.lost_time << " s and stops" << std::endl;
                break;
            }
        }

        world.step(command);

        // Statistics
        const Point p = world.position();
        const real_t angle = std::atan2(p[1], p[0]);
        travelled_angle += std::remainder(angle - last_angle, 2.0 * PI);
        last_angle = angle;
        if (driver.state() == LineDetourDriver::State::FOLLOW)
        {
            follow_time += config.step_size;
            if (driver.is_lost())
            {
                lost_time += config.step_size;
                lost_since += config.step_size;
                longest_lost = std::max(longest_lost, lost_since);
            }
            else
            {
                lost_since = 0.0;
            }
        }
        if (world.is_touching_an_obstacle() && !was_touching)
        {
            ++n_hits;
            std::cout << "  the robot touches a box at t = " << world.time() << " s" << std::endl;
        }
        was_touching = world.is_touching_an_obstacle();
        const real_t heading_error = std::remainder(heading.heading() - world.heading(), 2.0 * PI);
        max_heading_error = std::max(max_heading_error, std::abs(heading_error));
        const auto &o = odometry.pose();
        const auto &w = wheels_only.pose();
        max_odometry_error = std::max(max_odometry_error, std::hypot(o.x - p[0], o.y - p[1]));
        max_wheels_only_error = std::max(max_wheels_only_error, std::hypot(w.x - p[0], w.y - p[1]));
        if (display)
        {
            display->add_to_trails(p, {o.x, o.y}, {w.x, w.y});
        }

        if (world.time() + 1e-9 >= next_print)
        {
            next_print += PRINT_PERIOD;
            std::cout << std::setw(9) << std::setprecision(2) << world.time()
                      << std::setprecision(3) << std::setw(8) << p[0] << std::setw(8) << p[1]
                      << std::setw(12) << std::setprecision(1) << world.heading() * 180.0 / PI
                      << std::setw(11) << heading.heading() * 180.0 / PI << std::setprecision(3)
                      << std::setw(11) << o.x << std::setw(11) << o.y << std::setw(10)
                      << ir.pattern() << std::setw(11) << std::setprecision(2) << sonar.distance()
                      << "  " << std::left << std::setw(11)
                      << (heading.is_calibrating() ? "calibrate" : to_string(driver.state()))
                      << std::right << std::endl;
        }

        if (display && world.time() + 1e-9 >= next_frame)
        {
            next_frame += 1.0 / RENDER_RATE;
            if (!display->show(ir, sonar.distance(), heading, imu.angular_velocity()[2], odometry,
                               wheels_only, driver, command,
                               std::clamp(travelled_angle / (2.0 * PI), 0.0, 1.0)))
            {
                stopped = true;
                break;
            }
            // Keep to real time, so that the window shows the robot at its speed
            const real_t ahead = world.time() - std::chrono::duration<real_t>(
                                                    std::chrono::steady_clock::now() - wall_start)
                                                    .count();
            if (ahead > 0.0)
            {
                std::this_thread::sleep_for(std::chrono::duration<real_t>(ahead));
            }
        }

        if (travelled_angle >= 2.0 * PI)
        {
            completed = true;
            break;
        }
    }

    const real_t wall_time =
        std::chrono::duration<real_t>(std::chrono::steady_clock::now() - wall_start).count();
    std::cout << std::setprecision(2) << "\n"
              << (completed ? "The robot went once around the track"
                  : stopped ? "Stopped"
                  : gave_up ? "The robot lost the line"
                            : "The robot did not get around the track")
              << " in " << world.time() << " s of simulation, " << wall_time << " s of wall time\n"
              << "Detours around boxes: " << driver.n_detours() << " of " << config.obstacles.size()
              << ", times it touched a box: " << n_hits << "\n"
              << "While following the line, the elements saw it "
              << 100.0 * (1.0 - lost_time / std::max(follow_time, config.step_size))
              << " % of the time; the longest time without it was " << longest_lost << " s\n";

    // What the gyro really errs by, to compare with what the robot measured
    const auto imu_backend =
        std::dynamic_pointer_cast<bitsim::sensors::backends::SIM_IMUBackend>(imu.imu_backend());
    if (imu_backend)
    {
        std::cout << std::setprecision(4)
                  << "Gyro bias about z: " << imu_backend->errors().gyro_bias[2]
                  << " rad/s, measured " << heading.bias() << " rad/s\n";
    }
    std::cout << std::setprecision(2) << "Heading from the gyro: off by "
              << std::remainder(heading.heading() - world.heading(), 2.0 * PI) * 180.0 / PI
              << " deg at the end, at most " << max_heading_error * 180.0 / PI << " deg\n";

    // How far odometry drifted over the lap
    const Point p = world.position();
    const auto &o = odometry.pose();
    const auto &w = wheels_only.pose();
    std::cout << std::setprecision(3) << "Odometry, " << odometry.distance()
              << " m driven by the encoders:\n"
              << "  heading from the gyro:   off by " << std::hypot(o.x - p[0], o.y - p[1])
              << " m at the end, at most " << max_odometry_error << " m\n"
              << "  heading from the wheels: off by " << std::hypot(w.x - p[0], w.y - p[1])
              << " m at the end, at most " << max_wheels_only_error << " m, heading off by "
              << std::setprecision(2)
              << std::remainder(w.yaw - world.heading(), 2.0 * PI) * 180.0 / PI << " deg"
              << std::endl;

    return completed && n_hits == 0 ? 0 : 1;
}

} // namespace wheel_odometry

int main(int argc, char **argv)
{
    try
    {
        return wheel_odometry::run(wheel_odometry::parse(argc, argv));
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
