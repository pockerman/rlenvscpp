#include "bitsim/actuators/backends/dc_motor_backend_base.h"
#include "bitsim/actuators/dc_motor.h"
#include "bitsim/bitsim_config.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/sensors/sensor_base.h"

#ifdef BITSIM_OPENCV
#include "bitsim/sensors/downward_camera.h"
#include "bitsim/sensors/pinhole_camera.h"
#endif

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChContactMaterialNSC.h>
#include <chrono/physics/ChSystemNSC.h>

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <stdexcept>

namespace
{

using bitsim::real_t;
using bitsim::actuators::DCMotor;
using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;

const real_t STEP_SIZE = 0.01;

// A motor that turns at a fixed speed, as a real one on a board would
class TurningBackend : public bitsim::actuators::backends::DCMotorBackendBase
{
  public:
    explicit TurningBackend(real_t speed) : DCMotorBackendBase("TURNING"), speed_(speed) {}

    OutputType output_type() const noexcept override { return OutputType::ANGLE; }
    void set_target_speed(real_t) override {}
    void step(real_t dt) override { angle_ += speed_ * dt; }
    void step(real_t dt, const bitsim::actuators::ShaftState &) override { step(dt); }
    real_t angle() const override { return angle_; }
    real_t speed() const override { return speed_; }

  private:
    real_t speed_;
    real_t angle_ = 0.0;
};

class TestChronoDiffDriveRobot : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        system_.SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, -9.81));
        system_.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
        system_.SetSolverType(chrono::ChSolver::Type::BARZILAIBORWEIN);
        system_.GetSolver()->AsIterative()->SetMaxIterations(40);

        auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
        material->SetFriction(0.8f);
        auto floor = chrono_types::make_shared<chrono::ChBodyEasyBox>(10.0, 10.0, 0.1, 1000.0,
                                                                      false, true, material);
        floor->SetPos(chrono::ChVector3d(0.0, 0.0, -0.05));
        floor->SetFixed(true);
        system_.Add(floor);

        robot_.load(
            std::filesystem::path(bitsim::consts::ROBOTS_DIR + "/bitsim_diff_drive_robot.json"));
    }

    void run(real_t duration)
    {
        for (int i = 0; i < static_cast<int>(std::round(duration / STEP_SIZE)); ++i)
        {
            robot_.update(STEP_SIZE);
            system_.DoStepDynamics(STEP_SIZE);
        }
    }

    real_t heading() const
    {
        const auto forward = robot_.get_pose().rotation_matrix() * chrono::ChVector3d(1, 0, 0);
        return std::atan2(forward.y(), forward.x());
    }

    chrono::ChSystemNSC system_;
    CHRONO_DiffDriveRobot robot_;
};

} // namespace

TEST(TestChronoDiffDriveRobotLoad, NeedsToBeLoaded)
{
    CHRONO_DiffDriveRobot robot;
    chrono::ChSystemNSC system;
    EXPECT_THROW(robot.add_to_sys(system), std::logic_error);
    EXPECT_THROW(robot.set_motor_speed(0, 1.0), std::logic_error);
}

TEST_F(TestChronoDiffDriveRobot, HasSimulatedMotorsFromTheRobotFile)
{
    EXPECT_EQ(robot_.n_wheel_motors(), 2u);
    for (bitsim::uint_t m = 0; m < 2; ++m)
    {
        EXPECT_EQ(robot_.get_motor(m)->output_type(), DCMotor::OutputType::TORQUE);
    }
    EXPECT_THROW(robot_.get_motor(2), std::logic_error);
}

TEST_F(TestChronoDiffDriveRobot, DrivesStraightAhead)
{
    robot_.add_to_sys(system_);
    const auto start = robot_.axle_center();

    robot_.set_speed(0.25);
    run(4.0);

    const auto moved = robot_.axle_center() - start;
    EXPECT_GT(moved.x(), 0.6);
    EXPECT_LT(std::abs(moved.y()), 0.02);
    EXPECT_LT(std::abs(heading()), 2.0 * bitsim::consts::maths::PI / 180.0);

    // Without slip the wheels covered the same distance as the robot
    const real_t r = robot_.get_data().wheel_radius;
    EXPECT_NEAR(r * robot_.wheel_angle(0), moved.x(), 0.02);
    EXPECT_NEAR(r * robot_.wheel_angle(1), moved.x(), 0.02);
}

TEST_F(TestChronoDiffDriveRobot, TurnsLeftOnTheSpot)
{
    robot_.add_to_sys(system_);
    const auto start = robot_.axle_center();

    robot_.set_velocity(0.0, 0.5);
    run(2.0);

    EXPECT_GT(heading(), 0.3);
    EXPECT_LT((robot_.axle_center() - start).Length(), 0.03);
}

TEST_F(TestChronoDiffDriveRobot, WheelsFollowMotorsThatReportAnAngle)
{
    robot_.add_to_sys(system_);

    // Swapping the motors after add_to_sys reconnects the wheels
    const real_t speed = 2.0;
    for (bitsim::uint_t m = 0; m < 2; ++m)
    {
        robot_.set_motor(m, std::make_shared<DCMotor>(std::make_shared<TurningBackend>(speed)));
    }
    const auto start = robot_.axle_center();
    run(2.0);

    const real_t r = robot_.get_data().wheel_radius;
    EXPECT_NEAR(robot_.wheel_angle(0), speed * 2.0, 0.05);
    EXPECT_NEAR(robot_.wheel_angle(1), speed * 2.0, 0.05);
    EXPECT_NEAR((robot_.axle_center() - start).x(), r * speed * 2.0, 0.03);
}

TEST_F(TestChronoDiffDriveRobot, CanBePlacedAnywhereFacingAnyWay)
{
    const real_t yaw = bitsim::consts::maths::PI / 2.0;
    robot_.set_world_pose(1.0, -0.5, yaw);
    EXPECT_NEAR(robot_.axle_center().x(), 1.0, 1e-9);
    EXPECT_NEAR(robot_.axle_center().y(), -0.5, 1e-9);
    EXPECT_NEAR(robot_.heading(), yaw, 1e-9);

    // It drives the way it faces, so the joints moved with it
    robot_.add_to_sys(system_);
    robot_.set_speed(0.25);
    run(2.0);
    const auto moved = robot_.axle_center() - chrono::ChVector3d(1.0, -0.5, 0.0);
    EXPECT_GT(moved.y(), 0.3);
    EXPECT_LT(std::abs(moved.x()), 0.03);
    EXPECT_NEAR(robot_.heading(), yaw, 0.03);
}

#ifdef BITSIM_OPENCV
TEST_F(TestChronoDiffDriveRobot, HasTheCameraOfTheRobotFile)
{
    ASSERT_TRUE(robot_.get_camera());
    const auto &config = robot_.get_camera()->config();

    // A floor 2 m wide, white with a black stripe across the middle of the
    // camera's view, offset ahead of the axle centre
    cv::Mat image(200, 200, CV_8UC1, cv::Scalar(255));
    const bitsim::sensors::FloorImage floor(image, 2.0);
    const real_t stripe_x = robot_.axle_center().x() + config.offset;
    const int column = static_cast<int>(std::round(floor.to_pixel(stripe_x, 0.0).x));
    image.colRange(column - 2, column + 3).setTo(cv::Scalar(0));

    const cv::Mat view = robot_.camera_view(floor);
    EXPECT_EQ(view.cols, static_cast<int>(config.image_width));

    // Facing +x the stripe crosses the middle row of the view from left to right
    const cv::Mat middle_row = view.row(view.rows / 2);
    EXPECT_EQ(cv::countNonZero(middle_row < 128), view.cols);

    // Read as a sensor, it takes the same view from where the robot is
    auto camera = robot_.get_camera();
    EXPECT_THROW(camera->read_values(), std::logic_error); // no floor yet
    camera->set_floor(std::make_shared<bitsim::sensors::FloorImage>(floor));
    const auto &values = camera->read_values();
    ASSERT_EQ(values.size(), config.image_width * config.image_height);
    EXPECT_EQ(cv::countNonZero(camera->last_image() != view), 0);
    EXPECT_LT(values[(view.rows / 2) * view.cols], 0.5); // the stripe is dark
    EXPECT_DOUBLE_EQ(values[0], 1.0);                    // the floor around it white
}
#endif

namespace
{
// A robot file like the standard one, changed by edit, written to a temporary file
std::filesystem::path robot_file_with(const std::string &name,
                                      const std::function<void(nlohmann::json &)> &edit)
{
    std::ifstream in(bitsim::consts::ROBOTS_DIR + "/bitsim_diff_drive_robot.json");
    nlohmann::json j = nlohmann::json::parse(in);
    edit(j.at("sensors").at("sensors"));
    const auto path = std::filesystem::path(::testing::TempDir()) / (name + ".json");
    std::ofstream(path) << j.dump(2);
    return path;
}

// A sensor of a type the library does not have: it reads the height of the chassis
class HeightSensor : public bitsim::sensors::SensorBase
{
  public:
    HeightSensor(const std::string &name, std::shared_ptr<chrono::ChBody> body)
        : SensorBase("HeightSensor", name), body_(std::move(body))
    {
    }
    void init() override
    {
        values_.assign(1, 0.0);
        enable();
    }
    const std::vector<real_t> &read_values() override
    {
        values_[0] = body_->GetPos().z();
        return values_;
    }
    std::string backend_type_str() const override { return "CHRONO"; }
    std::string sensor_units() const override { return "m"; }

  private:
    std::shared_ptr<chrono::ChBody> body_;
};
} // namespace

TEST_F(TestChronoDiffDriveRobot, SensorsAreReadEachAtItsOwnRate)
{
    using bitsim::sensors::IMUSensor;
    using bitsim::sensors::UltrasonicSensor;

    robot_.add_to_sys(system_);
    robot_.set_floor([](real_t, real_t) { return 0.9; }); // a white floor for the line sensor
    auto &sensors = robot_.get_sensor_manager();
#ifdef BITSIM_OPENCV
    EXPECT_EQ(sensors.n_sensors(), 5u);
    // and a white floor for the camera
    cv::Mat white(100, 100, CV_8UC1, cv::Scalar(255));
    robot_.get_camera()->set_floor(std::make_shared<bitsim::sensors::FloorImage>(white, 4.0));
    EXPECT_EQ(sensors.get<bitsim::sensors::DownwardCamera>("FrontCamera"), robot_.get_camera());
#else
    EXPECT_EQ(sensors.n_sensors(), 4u);
#endif

    // The getters of the robot and the look-ups by name give the same sensors
    EXPECT_EQ(sensors.get<UltrasonicSensor>("FrontSonar"), robot_.get_sonar());
    EXPECT_EQ(sensors.get<UltrasonicSensor>("RearSonar"), robot_.get_rear_sonar());
    EXPECT_EQ(sensors.get<IMUSensor>("IMU"), robot_.get_imu());
    EXPECT_EQ(sensors.get<IMUSensor>("FrontSonar"), nullptr);

    // The rates of the robot file
    EXPECT_DOUBLE_EQ(robot_.get_sonar()->update_rate(), 20.0);
    EXPECT_DOUBLE_EQ(robot_.get_imu()->update_rate(), 100.0);
    EXPECT_DOUBLE_EQ(robot_.get_line_sensor()->update_rate(), 100.0);

    // One second in steps of 10 ms
    std::map<std::string, int> reads;
    for (int i = 0; i < 100; ++i)
    {
        for (const auto &sensor : sensors.update(system_.GetChTime()))
        {
            ++reads[sensor->sensor_name()];
        }
        robot_.update(STEP_SIZE);
        system_.DoStepDynamics(STEP_SIZE);
    }
    EXPECT_EQ(reads["FrontSonar"], 20);
    EXPECT_EQ(reads["RearSonar"], 20);
    EXPECT_EQ(reads["IMU"], 100);
    EXPECT_EQ(reads["LineSensor"], 100);
#ifdef BITSIM_OPENCV
    EXPECT_EQ(reads["FrontCamera"], 20);
#endif
}

TEST(TestChronoDiffDriveRobotSensors, SeveralOfATypeAndRegisteredTypes)
{
    using Manager = CHRONO_DiffDriveRobot::RobotSensorManager;
    using bitsim::sensors::UltrasonicSensor;

    EXPECT_TRUE(Manager::is_registered("ultrasonic-range"));
    EXPECT_FALSE(Manager::is_registered("height"));
    Manager::register_type("height",
                           [](const nlohmann::json &entry, const Manager::Mount &mount)
                           {
                               auto sensor = std::make_shared<HeightSensor>(
                                   entry.value("name", bitsim::consts::INVALID_STR), mount.body);
                               sensor->init();
                               return sensor;
                           });
    EXPECT_TRUE(Manager::is_registered("height"));
#ifdef BITSIM_OPENCV
    EXPECT_TRUE(Manager::is_registered("downward-camera"));
#endif

    const auto path =
        robot_file_with("several_sonars",
                        [](nlohmann::json &sensors)
                        {
                            // a sonar on the left, a copy of the front one turned a quarter of a
                            // turn
                            auto left = sensors.at("front-sonar");
                            left["name"] = "LeftSonar";
                            left["yaw"] = 90.0;
                            left["frame_pos"] = {0.0, 0.17, 0.05};
                            sensors["left-sonar"] = left;
                            // a sensor of the registered type, without a name
                            sensors["height"] = {{"type", "height"}, {"update_rate", 50.0}};
                            // the front sonar without its type, which its key gives
                            sensors.at("front-sonar").erase("type");
                        });

    CHRONO_DiffDriveRobot robot;
    robot.load(path);
    chrono::ChSystemNSC system;
    system.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
    robot.add_to_sys(system);
    auto &sensors = robot.get_sensor_manager();
#ifdef BITSIM_OPENCV
    EXPECT_EQ(sensors.n_sensors(), 7u); // and the camera
#else
    EXPECT_EQ(sensors.n_sensors(), 6u);
#endif
    EXPECT_TRUE(sensors.get<UltrasonicSensor>("LeftSonar"));
    EXPECT_TRUE(robot.get_sonar());

    const auto height = sensors.get<HeightSensor>("height"); // named after its key
    ASSERT_TRUE(height);
    EXPECT_DOUBLE_EQ(height->update_rate(), 50.0);
    height->read_values();
    EXPECT_GT(height->last_read_values().at(0), 0.0);
}

#ifdef BITSIM_OPENCV
TEST(TestChronoDiffDriveRobotSensors, BuildsAPinholeCameraAndTellsItWhereTheRobotIs)
{
    const auto path = robot_file_with("pinhole_camera",
                                      [](nlohmann::json &sensors)
                                      {
                                          sensors["tilted-camera"] = {{"type", "pinhole-camera"},
                                                                      {"name", "TiltedCamera"},
                                                                      {"up", 0.15},
                                                                      {"tilt", 45.0},
                                                                      {"field_of_view", 70.0},
                                                                      {"update_rate", 10.0}};
                                      });
    CHRONO_DiffDriveRobot robot;
    robot.load(path);
    chrono::ChSystemNSC system;
    system.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
    robot.add_to_sys(system);

    const auto camera =
        robot.get_sensor_manager().get<bitsim::sensors::PinholeCamera>("TiltedCamera");
    ASSERT_TRUE(camera);
    EXPECT_NEAR(camera->config().tilt, std::atan(1.0), 1.0e-12);
    EXPECT_DOUBLE_EQ(camera->update_rate(), 10.0);

    // the robot gives it its pose; it still needs a floor
    EXPECT_THROW(camera->read_values(), std::logic_error);
    camera->set_floor(std::make_shared<bitsim::sensors::FloorImage>(bitsim::sensors::FloorImage::draw(
        4.0, 4.0, 0.01, [](real_t, real_t) { return false; })));
    EXPECT_EQ(camera->read_values().size(), 160u * 120u);
}
#endif

TEST(TestChronoDiffDriveRobotSensors, AnUnregisteredTypeIsAnError)
{
    const auto unknown = robot_file_with("unknown_type",
                                         [](nlohmann::json &sensors) {
                                             sensors["mystery"] = {{"type", "laser-scanner"}};
                                         });
    EXPECT_THROW(CHRONO_DiffDriveRobot().load(unknown), std::logic_error);

    // A disabled entry is not built, so its type does not matter
    const auto disabled =
        robot_file_with("disabled_unknown_type",
                        [](nlohmann::json &sensors) {
                            sensors["mystery"] = {{"type", "laser-scanner"}, {"enable", false}};
                        });
    EXPECT_NO_THROW(CHRONO_DiffDriveRobot().load(disabled));

    // An entry without a type and with a key the robot does not know is an error too
    const auto untyped = robot_file_with("untyped", [](nlohmann::json &sensors)
                                         { sensors["mystery"] = nlohmann::json::object(); });
    EXPECT_THROW(CHRONO_DiffDriveRobot().load(untyped), std::logic_error);
}
