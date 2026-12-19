// Reading the sensors of a robot, each at its own rate. The robot's sensor manager loads the
// sensors from the robot file, with how often to read each one, and its update() reads at every
// step the sensors that are due. The example lists the sensors of the robot, shows which ones are
// read on each step of the simulation, among them the camera that looks down at the floor, and
// then gives a robot more sensors: a sonar on each side, and a sensor of a type that bitsim does
// not have, a speedometer, which the example registers.
//
// The manager is bitsim::sensors::SensorManager; the robot's,
// CHRONO_DiffDriveRobot::RobotSensorManager, builds the sensors of the robot file.
//
// Usage: sensor_manager

#include "bitsim/bitsim_config.h"

#if defined(BITSIM_CHRONO) && defined(BITSIM_OPENCV)

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/sensors/downward_camera.h"
#include "bitsim/sensors/sensor_base.h"
#include "bitsim/sensors/sensor_manager.h"
#include "bitsim/sensors/ultrasonic_sensor.h"
#include "bitsim/utils/io/print_utils.h"

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>

#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace sensor_manager
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;
using bitsim::sensors::FloorImage;
using bitsim::sensors::SensorBase;
using bitsim::sensors::UltrasonicSensor;

const std::string ROBOT_FILE = bitsim::consts::ROBOTS_DIR + "/bitsim_diff_drive_robot.json";
const std::string SENSOR_RING_FILE =
    bitsim::consts::ROBOTS_DIR + "/bitsim_diff_drive_robot_sensor_ring.json";
const real_t STEP_SIZE = 0.005; // [s]

// A sensor that bitsim does not have: the speed of the chassis over the floor [m/s]. A sensor
// derives from SensorBase; read_values() measures, and last_read_values() keeps what it measured
class Speedometer : public SensorBase
{
  public:
    Speedometer(const std::string &name, std::shared_ptr<chrono::ChBody> chassis)
        : SensorBase("Speedometer", name), chassis_(std::move(chassis))
    {
    }

    void init() override
    {
        values_.assign(1, 0.0);
        enable();
    }

    const std::vector<real_t> &read_values() override
    {
        const auto v = chassis_->GetPosDt();
        values_[0] = std::hypot(v.x(), v.y());
        return values_;
    }

    std::string backend_type_str() const override { return "CHRONO"; }
    std::string sensor_units() const override { return "m/s"; }

  private:
    std::shared_ptr<chrono::ChBody> chassis_;
};

// A floor, and walls around it for the sonars to hear when the robot has them
class World
{
  public:
    explicit World(const std::string &robot_file, bool walls)
    {
        system_.SetGravitationalAcceleration(
            chrono::ChVector3d(0.0, 0.0, -bitsim::consts::maths::G));
        system_.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
        system_.SetSolverType(chrono::ChSolver::Type::BARZILAIBORWEIN);
        system_.GetSolver()->AsIterative()->SetMaxIterations(40);

        auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
        material->SetFriction(0.8f);
        material->SetRestitution(0.1f);
        add_box(material, 10.0, 10.0, 0.1, {0.0, 0.0, -0.05});
        if (walls)
        {
            // A room 4 m long and 1.6 m wide, from x = -1 to 3
            add_box(material, 4.2, 0.1, 0.4, {1.0, 0.85, 0.2});  // the left wall
            add_box(material, 4.2, 0.1, 0.4, {1.0, -0.85, 0.2}); // the right wall
            add_box(material, 0.1, 1.6, 0.4, {3.05, 0.0, 0.2});  // ahead
            add_box(material, 0.1, 1.6, 0.4, {-1.05, 0.0, 0.2}); // behind
        }

        robot_.load(std::filesystem::path(robot_file));
        robot_.set_world_pose(0.0, 0.0, 0.0);
        robot_.add_to_sys(system_);
        // The infrared elements of the line sensor look at a white floor, and the camera, if the
        // robot has one, at a white floor with a dark line along x, 5 cm to the left of the robot
        robot_.set_floor([](real_t, real_t) { return 0.9; });
        if (auto camera = robot_.get_camera())
        {
            camera->set_floor(std::make_shared<FloorImage>(FloorImage::draw(
                6.0, 4.0, 0.005, [](real_t, real_t y) { return std::abs(y - 0.05) < 0.01; })));
        }
    }

    // Drive at v [m/s] for one step, and return the sensors that were due
    const std::vector<std::shared_ptr<SensorBase>> &step(real_t v)
    {
        robot_.set_velocity(v, 0.0);
        robot_.update(STEP_SIZE);
        system_.DoStepDynamics(STEP_SIZE);
        return robot_.get_sensor_manager().update(system_.GetChTime());
    }

    real_t time() const { return system_.GetChTime(); }
    CHRONO_DiffDriveRobot &robot() { return robot_; }

  private:
    void add_box(std::shared_ptr<chrono::ChContactMaterialNSC> material, real_t x, real_t y,
                 real_t z, const chrono::ChVector3d &pos)
    {
        auto box = chrono_types::make_shared<chrono::ChBodyEasyBox>(x, y, z, 1000.0, false, true,
                                                                    material);
        box->SetPos(pos);
        box->SetFixed(true);
        system_.Add(box);
    }

    chrono::ChSystemNSC system_;
    CHRONO_DiffDriveRobot robot_;
};

void list_sensors(const CHRONO_DiffDriveRobot &robot)
{
    std::cout << "  name           type               backend       rate [Hz]   period [ms]\n";
    for (const auto &sensor : robot.get_sensor_manager())
    {
        std::cout << "  " << std::left << std::setw(15) << sensor->sensor_name() << std::setw(19)
                  << sensor->sensor_type() << std::setw(14) << sensor->backend_type_str()
                  << std::right << std::setw(9) << sensor->update_rate() << std::setw(14)
                  << 1000.0 * sensor->sampling_period() << "\n";
    }
}

void run()
{
    std::cout << std::fixed << std::setprecision(1);

    bitsim::utils::io::print_title("1. The sensors of the robot file");
    World world(ROBOT_FILE, false);
    list_sensors(world.robot());

    bitsim::utils::io::print_title("2. Each sensor at its own rate");
    std::cout << "  t [ms]   read\n";
    std::map<std::string, uint_t> reads;
    uint_t n_steps = 0;
    while (world.time() < 2.0 - 1e-9)
    {
        const auto &read = world.step(0.2);
        ++n_steps;
        for (const auto &sensor : read)
        {
            ++reads[sensor->sensor_name()];
        }
        // The first 60 ms, the steps on which something was read
        if (world.time() < 0.06 + 1e-9 && !read.empty())
        {
            std::cout << std::setw(8) << 1000.0 * world.time() << "  ";
            for (const auto &sensor : read)
            {
                std::cout << " " << sensor->sensor_name();
            }
            std::cout << "\n";
        }
    }
    std::cout << "\n  In 2 s, " << n_steps << " steps of " << 1000.0 * STEP_SIZE << " ms:\n";
    for (const auto &[name, n] : reads)
    {
        std::cout << "  " << std::left << std::setw(12) << name << std::right << std::setw(5) << n
                  << " reads\n";
    }

    // What the camera saw at its last read: where the line crosses its image
    const auto camera = world.robot().get_camera();
    std::cout << "\n  The last image of the " << camera->sensor_name() << ", "
              << camera->last_image().cols << " x " << camera->last_image().rows
              << " pixels: the line is\n"
              << std::setprecision(2);
    for (const auto &[forward, left] : camera->line_points(camera->last_image()))
    {
        std::cout << "  " << std::setw(6) << left << " m to the left, " << forward << " m ahead\n";
    }
    std::cout << std::setprecision(1);

    bitsim::utils::io::print_title("3. More sensors, and a sensor of a new type");
    // The robot file has a sensor of the type "speedometer", which bitsim does not know. Register
    // a factory for it before loading the file: it builds the sensor from its entry in the file
    CHRONO_DiffDriveRobot::RobotSensorManager::register_type(
        "speedometer",
        [](const nlohmann::json &entry,
           const CHRONO_DiffDriveRobot::RobotSensorManager::Mount &mount)
        {
            auto sensor = std::make_shared<Speedometer>(
                entry.value("name", bitsim::consts::INVALID_STR), mount.body);
            sensor->init();
            return sensor;
        });

    World room(SENSOR_RING_FILE, true);
    list_sensors(room.robot());

    // The four sonars, by name and type
    auto &sensors = room.robot().get_sensor_manager();
    std::vector<std::shared_ptr<UltrasonicSensor>> sonars;
    for (const std::string name : {"FrontSonar", "RearSonar", "LeftSonar", "RightSonar"})
    {
        sonars.push_back(sensors.get<UltrasonicSensor>(name));
    }
    const auto speedometer = sensors.get<Speedometer>("Speedometer");

    // Drive at 0.3 m/s towards the wall ahead, and print what the sensors read every half second
    std::cout << "\n  Driving at 0.3 m/s towards the wall 3 m ahead\n"
              << "   t [s]   front [m]   rear [m]   left [m]   right [m]   speed [m/s]\n";
    real_t next_print = 0.0;
    while (room.time() < 6.0 - 1e-9)
    {
        room.step(room.time() < 5.0 ? 0.3 : 0.0);
        if (room.time() + 1e-9 >= next_print)
        {
            next_print += 0.5;
            std::cout << std::setw(8) << room.time();
            for (const auto &sonar : sonars)
            {
                std::cout << std::setw(11) << std::setprecision(2) << sonar->distance();
            }
            std::cout << std::setw(13) << speedometer->last_read_values().at(0) << "\n"
                      << std::setprecision(1);
        }
    }
}

} // namespace sensor_manager

int main()
{
    sensor_manager::run();
    return 0;
}

#else
#include <iostream>
int main()
{
    std::cerr << "You need PROJECTCHRONO and OpenCV configured with "
              << "bitsim in order to run this example "
              << "Reconfigure bitsim and set ENABLE_CHRONO=ON and ENABLE_OPENCV=ON" << std::endl;
    return 1;
}
#endif
