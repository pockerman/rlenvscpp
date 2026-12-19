#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"

#include "bitsim/network/messages.h"

#ifdef BITSIM_CHRONO

#include "bitsim/actuators/backends/sim_dc_motor_backend.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/imu_sensor.h"
#include "bitsim/sensors/infrared_sensor.h"
#include "bitsim/sensors/lidar_sensor.h"
#include "bitsim/sensors/pinhole_camera.h"
#include "bitsim/sensors/ultrasonic_sensor.h"

#include <chrono/collision/ChCollisionShapeSphere.h>
#include <chrono/physics/ChContactMaterialNSC.h>
#include <chrono/physics/ChLinkMotorRotationAngle.h>
#include <chrono/physics/ChLinkMotorRotationTorque.h>

#include <any>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace bitsim
{
namespace rb::bitsim_chrono
{
namespace
{

using json = nlohmann::json;

// The parts of the robot never collide with each other. The wheels overlap the
// chassis, and the links keep the parts where they belong anyway
const int ROBOT_COLLISION_FAMILY = 1;

void join_robot_family(chrono::ChBody &body)
{
    body.EnableCollision(true);
    body.GetCollisionModel()->SetFamily(ROBOT_COLLISION_FAMILY);
    body.GetCollisionModel()->DisallowCollisionsWith(ROBOT_COLLISION_FAMILY);
}

chrono::ChVector3d read_position(const json &j)
{
    return chrono::ChVector3d(j.at("pos_x").get<real_t>(), j.at("pos_y").get<real_t>(),
                              j.at("pos_z").get<real_t>());
}

auto build_material(const json &j)
{
    auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    material->SetFriction(j.at("friction").get<float>());
    material->SetRestitution(j.at("restitution").get<float>());
    return material;
}

auto build_chassis(std::shared_ptr<chrono::ChContactMaterialNSC> material, const json &j,
                   const CHRONO_DiffDriveRobot::RobotData &data)
{
    const real_t x = j.at("chassis_x").get<real_t>();
    const real_t y = j.at("chassis_y").get<real_t>();
    const real_t z = j.at("chassis_z").get<real_t>();
    auto chassis = chrono_types::make_shared<chrono::ChBodyEasyBox>(x, y, z, data.density, true,
                                                                    true, material);

    // The chassis sits just above the wheel axles
    const auto pos = read_position(j);
    chassis->SetPos(chrono::ChVector3d(pos.x(), pos.y(), data.wheel_radius + z / 2.0 + 0.01));
    join_robot_family(*chassis);
    return chassis;
}

auto build_wheel(std::shared_ptr<chrono::ChContactMaterialNSC> material,
                 const chrono::ChVector3d &pos, const CHRONO_DiffDriveRobot::RobotData &data)
{
    // The wheel looks like a cylinder, but touches the ground like a sphere of
    // the same radius: one contact point instead of a ring of them, which makes
    // the contact problem much cheaper to solve
    auto wheel = chrono_types::make_shared<chrono::ChBodyEasyCylinder>(
        chrono::ChAxis::Y, data.wheel_radius, data.wheel_width, data.density, true, false);
    wheel->AddCollisionShape(
        chrono_types::make_shared<chrono::ChCollisionShapeSphere>(material, data.wheel_radius));
    wheel->SetPos(pos);
    join_robot_family(*wheel);
    return wheel;
}

auto build_caster_wheel(std::shared_ptr<chrono::ChContactMaterialNSC> material,
                        const chrono::ChVector3d &pos, const CHRONO_DiffDriveRobot::RobotData &data)
{
    auto caster = chrono_types::make_shared<chrono::ChBodyEasySphere>(
        data.caster_wheel_radius, data.density, true, true, material);
    caster->SetPos(pos);
    join_robot_family(*caster);
    return caster;
}

// The wheel motors as the robot file describes them. Without a description
// the robot gets two simulated motors with the default constants
std::shared_ptr<actuators::DCMotor> build_motor(const json &j, const std::string &name)
{
    actuators::backends::DCMotorParameters parameters;
    if (j.is_null())
    {
        return actuators::DCMotor::create_simulated(parameters, name);
    }

    const auto backend = j.value("backend", actuators::backends::SIM_DCMotorBackend::BACKEND_TYPE);
    if (backend != actuators::backends::SIM_DCMotorBackend::BACKEND_TYPE)
    {
        throw std::logic_error("The robot file can only describe motors with the " +
                               actuators::backends::SIM_DCMotorBackend::BACKEND_TYPE +
                               " backend. Attach other motors with set_motor()");
    }

    if (j.contains("parameters"))
    {
        parameters.read(j.at("parameters"));
    }
    return actuators::DCMotor::create_simulated(parameters, name);
}

// The shape that shows a sensor in Irrlicht: dimensions and color
std::unordered_map<std::string, std::any> visual_properties(const json &j)
{
    const auto color = j.value("color", std::vector<float_t>{1.0f, 0.0f, 0.0f});
    const auto dimensions = j.value("dimensions", std::vector<float_t>{0.04f, 0.04f, 0.04f});
    std::unordered_map<std::string, std::any> properties;
    properties["chrono::ChColor"] = chrono::ChColor(color.at(0), color.at(1), color.at(2));
    properties["x_length"] = dimensions.at(0);
    properties["y_length"] = dimensions.at(1);
    properties["z_length"] = dimensions.at(2);
    return properties;
}

} // namespace

template <> void CHRONO_DiffDriveRobot::RobotData::read(const json &j)
{
    max_speed = j.at("max_speed").get<real_t>();
    wheel_radius = j.at("wheel_radius").get<real_t>();
    wheel_width = j.at("wheel_width").get<real_t>();
    axle_length = j.at("axle_length").get<real_t>();
    density = j.at("density").get<real_t>();
    caster_wheel_radius = j.at("caster_wheel_radius").get<real_t>();
}

namespace
{

using SensorFactory = CHRONO_DiffDriveRobot::RobotSensorManager::SensorFactory;

// An ultrasonic range sensor: a cone of rays from frame_pos, pointing yaw degrees from ahead
std::shared_ptr<sensors::SensorBase> build_ultrasonic_range(const json &j,
                                                            std::shared_ptr<chrono::ChBody> body)
{
    auto sensor = sensors::UltrasonicSensor::create(j.at("backend").get<std::string>(),
                                                    j.value("name", consts::INVALID_STR));
    auto backend = sensor->range_backend();
    backend->load(j);
    backend->set_chrono_body(body);

    auto properties = visual_properties(j);
    const auto pos = j.value("frame_pos", std::vector<real_t>{0.0, 0.0, 0.0});
    properties["chrono::ChFrame<>"] =
        chrono::ChFrame<>(chrono::ChVector3d(pos.at(0), pos.at(1), pos.at(2)));
    backend->add_visual_shape(properties);

    sensor->init();
    return sensor;
}

// Infrared elements that look at the floor
std::shared_ptr<sensors::SensorBase> build_infrared_array(const json &j,
                                                          std::shared_ptr<chrono::ChBody> body)
{
    auto sensor = sensors::InfraredSensor::create(j.at("backend").get<std::string>(),
                                                  j.value("name", consts::INVALID_STR));
    auto backend = sensor->infrared_backend();
    backend->load(j);
    backend->set_chrono_body(body);
    backend->add_visual_shape(visual_properties(j));
    if (j.contains("threshold"))
    {
        sensor->set_threshold(j.at("threshold").get<real_t>());
    }

    sensor->init();
    return sensor;
}

// An accelerometer and a gyroscope
std::shared_ptr<sensors::SensorBase> build_imu(const json &j, std::shared_ptr<chrono::ChBody> body)
{
    auto sensor = sensors::IMUSensor::create(j.at("backend").get<std::string>(),
                                             j.value("name", consts::INVALID_STR));
    auto backend = sensor->imu_backend();
    backend->load(j);
    backend->set_chrono_body(body);
    backend->add_visual_shape(visual_properties(j));

    sensor->init();
    return sensor;
}

// A 2D lidar, drawn as a puck at frame_pos
std::shared_ptr<sensors::SensorBase> build_lidar(const json &j,
                                                 std::shared_ptr<chrono::ChBody> body)
{
    auto sensor = sensors::LidarSensor::create(j.at("backend").get<std::string>(),
                                               j.value("name", consts::INVALID_STR));
    auto backend = sensor->lidar_backend();
    backend->load(j);
    backend->set_chrono_body(body);
    backend->add_visual_shape(visual_properties(j));

    sensor->init();
    return sensor;
}

// The type of the camera entries
const std::string CAMERA_TYPE = "downward-camera";

#ifdef BITSIM_OPENCV
// A camera that looks down at the floor ahead. The robot tells it where the robot is
std::shared_ptr<sensors::SensorBase> build_downward_camera(const json &j,
                                                           std::shared_ptr<chrono::ChBody>)
{
    sensors::DownwardCamera::Config config;
    config.read(j);
    auto camera =
        std::make_shared<sensors::DownwardCamera>(config, j.value("name", consts::INVALID_STR));
    camera->init();
    return camera;
}

// A camera at any height and tilt that looks at the floor. The robot tells it where the robot is
std::shared_ptr<sensors::SensorBase> build_pinhole_camera(const json &j,
                                                          std::shared_ptr<chrono::ChBody>)
{
    sensors::PinholeCamera::Config config;
    config.read(j);
    auto camera =
        std::make_shared<sensors::PinholeCamera>(config, j.value("name", consts::INVALID_STR));
    camera->init();
    return camera;
}
#endif

// The factories by sensor type, the built-in ones first
std::unordered_map<std::string, SensorFactory> &sensor_factories()
{
    static std::unordered_map<std::string, SensorFactory> factories{
        {"ultrasonic-range", build_ultrasonic_range},
        {"infrared-array", build_infrared_array},
        {"imu", build_imu},
        {"lidar", build_lidar},
#ifdef BITSIM_OPENCV
        {CAMERA_TYPE, build_downward_camera},
        {"pinhole-camera", build_pinhole_camera},
#endif
    };
    return factories;
}

// The type of an entry; the entries with the keys of the first robot files may leave it out
std::string sensor_type(const std::string &key, const json &entry)
{
    if (entry.contains("type"))
    {
        return entry.at("type").get<std::string>();
    }
    static const std::unordered_map<std::string, std::string> by_key{
        {"front-sonar", "ultrasonic-range"},
        {"rear-sonar", "ultrasonic-range"},
        {"line-sensor", "infrared-array"},
        {"imu", "imu"},
    };
    const auto it = by_key.find(key);
    if (it == by_key.end())
    {
        throw std::logic_error("The sensor " + key + " of the robot file has no type");
    }
    return it->second;
}

} // namespace

void CHRONO_DiffDriveRobot::RobotSensorManager::register_type(const std::string &type,
                                                              SensorFactory factory)
{
    if (!factory)
    {
        throw std::invalid_argument("RobotSensorManager: no factory for the sensor type " + type);
    }
    sensor_factories()[type] = std::move(factory);
}

bool CHRONO_DiffDriveRobot::RobotSensorManager::is_registered(const std::string &type)
{
    return sensor_factories().count(type) > 0;
}

template <>
void CHRONO_DiffDriveRobot::RobotSensorManager::read(const json &j,
                                                     std::shared_ptr<chrono::ChBody> body)
{
    clear();
    front_sonar_.reset();
    rear_sonar_.reset();
    line_sensor_.reset();
    imu_.reset();
    lidar_.reset();
#ifdef BITSIM_OPENCV
    camera_.reset();
#endif

    for (const auto &[key, entry] : j.at("sensors").items())
    {
        if (!entry.is_object() || !entry.value("enable", true))
        {
            continue;
        }
        const auto type = sensor_type(key, entry);
        const auto factory = sensor_factories().find(type);
        if (factory == sensor_factories().end() && type == CAMERA_TYPE)
        {
            continue; // bitsim is built without OpenCV
        }
        if (factory == sensor_factories().end())
        {
            throw std::logic_error("The sensor " + key + " of the robot file has the type " + type +
                                   ", which has no factory: register one with "
                                   "RobotSensorManager::register_type before loading the robot");
        }

        // the robot and the broker of the robot's mqtt section, and the sensor's name, for the
        // topic a real sensor is on
        auto sensor =
            factory->second(network::device_section(entry, key, j.value("mqtt", json())), body);
        if (!sensor)
        {
            throw std::logic_error("The factory of the sensor type " + type +
                                   " built no sensor for " + key);
        }
        if (sensor->sensor_name() == consts::INVALID_STR)
        {
            sensor->set_sensor_name(key);
        }
        if (entry.contains("update_rate"))
        {
            sensor->set_update_rate(entry.at("update_rate").get<real_t>());
        }
        add(sensor);

        // The sensors that the robot has getters for
        if (key == "front-sonar")
        {
            front_sonar_ = std::dynamic_pointer_cast<sensors::UltrasonicSensor>(sensor);
        }
        else if (key == "rear-sonar")
        {
            rear_sonar_ = std::dynamic_pointer_cast<sensors::UltrasonicSensor>(sensor);
        }
        else if (key == "line-sensor")
        {
            line_sensor_ = std::dynamic_pointer_cast<sensors::InfraredSensor>(sensor);
        }
        else if (key == "imu")
        {
            imu_ = std::dynamic_pointer_cast<sensors::IMUSensor>(sensor);
        }
        else if (key == "lidar")
        {
            lidar_ = std::dynamic_pointer_cast<sensors::LidarSensor>(sensor);
        }
#ifdef BITSIM_OPENCV
        else if (key == "front-camera")
        {
            camera_ = std::dynamic_pointer_cast<sensors::DownwardCamera>(sensor);
        }
#endif
    }
}

void CHRONO_DiffDriveRobot::load(const std::filesystem::path &filename)
{
    std::ifstream file(filename);
    if (!file)
    {
        throw std::runtime_error("Could not open the robot file " + filename.string());
    }
    load(json::parse(file));
}

void CHRONO_DiffDriveRobot::load(const json &j)
{
    if (is_loaded_)
    {
        return;
    }

    data_.read(j.at("robot-data"));
    auto material = build_material(j.at("material"));

    chassis_ = build_chassis(material, j.at("chassis"), data_);

    wheel_positions_[LEFT] = read_position(j.at("left-wheel"));
    wheel_positions_[RIGHT] = read_position(j.at("right-wheel"));
    for (uint_t m = 0; m < 2; ++m)
    {
        wheels_[m] = build_wheel(material, wheel_positions_[m], data_);
    }

    // A ball caster turns freely about every axis
    const auto caster_position = read_position(j.at("caster-wheel"));
    caster_wheel_ = build_caster_wheel(material, caster_position, data_);
    caster_link_joint_ = chrono_types::make_shared<chrono::ChLinkLockSpherical>();
    caster_link_joint_->Initialize(caster_wheel_, chassis_,
                                   chrono::ChFrame<>(caster_position, chrono::QUNIT));

    const json motors = j.contains("motors") ? j.at("motors") : json();
    motors_[LEFT] = build_motor(motors, "left");
    motors_[RIGHT] = build_motor(motors, "right");
    for (uint_t m = 0; m < 2; ++m)
    {
        motors_[m]->set_max_speed(data_.max_speed / data_.wheel_radius);
        build_wheel_link_(m);
    }

    // track the chassis for pose reports
    pose_.set_body(chassis_);

    // read the sensors
    // the sensors, with the robot's mqtt section for those on a board
    json sensors = j.at("sensors");
    if (j.contains("mqtt"))
    {
        sensors["mqtt"] = j.at("mqtt");
    }
    sensor_manager_.read(sensors, chassis_);

    odometry_.reset();
    is_loaded_ = true;

#ifdef BITSIM_OPENCV
    // The cameras see the floor from the axle centre of the robot. A pinhole camera's mount is
    // given from that point dropped to the floor: its `up` is its height above the floor
    const auto pose = [this]()
    {
        const auto centre = axle_center();
        return std::array<real_t, 3>{centre.x(), centre.y(), heading()};
    };
    const auto pose_on_floor = [this]()
    {
        const auto centre = axle_center();
        return geometry::Pose::planar(centre.x(), centre.y(), heading());
    };
    for (const auto &sensor : sensor_manager_)
    {
        if (auto camera = std::dynamic_pointer_cast<sensors::DownwardCamera>(sensor))
        {
            camera->set_pose(pose);
        }
        else if (auto pinhole = std::dynamic_pointer_cast<sensors::PinholeCamera>(sensor))
        {
            pinhole->set_pose(pose_on_floor);
        }
    }
#endif
}

void CHRONO_DiffDriveRobot::build_wheel_link_(uint_t m)
{
    // The z axis of the link is the axle, pointing to the left of the robot,
    // so a positive angle rolls the wheel forward
    const chrono::ChFrame<> frame(wheels_[m]->GetPos(),
                                  chassis_->GetRot() * chrono::QuatFromAngleX(-chrono::CH_PI_2));

    std::shared_ptr<chrono::ChLinkMotorRotation> link;
    if (motors_[m]->output_type() == actuators::DCMotor::OutputType::TORQUE)
    {
        // The motor model gives a torque and Chrono turns the wheel
        wheel_torques_[m] = chrono_types::make_shared<chrono::ChFunctionConst>(0.0);
        auto torque_link = chrono_types::make_shared<chrono::ChLinkMotorRotationTorque>();
        torque_link->SetTorqueFunction(wheel_torques_[m]);
        link = torque_link;
    }
    else
    {
        // The motor has already turned, so the wheel follows its angle
        wheel_angles_[m] = chrono_types::make_shared<chrono::ChFunctionSetpoint>();
        auto angle_link = chrono_types::make_shared<chrono::ChLinkMotorRotationAngle>();
        angle_link->SetAngleFunction(wheel_angles_[m]);
        link = angle_link;
        angle_offsets_[m] = motors_[m]->angle();
    }
    link->Initialize(wheels_[m], chassis_, frame);

    // Swap the links if the robot is already simulated
    if (auto *system = chassis_->GetSystem())
    {
        if (wheel_links_[m])
        {
            system->RemoveLink(wheel_links_[m]);
        }
        system->AddLink(link);
    }
    wheel_links_[m] = link;
}

void CHRONO_DiffDriveRobot::add_to_sys(chrono::ChSystemNSC &sys) const
{
    check_loaded_();

    sys.Add(chassis_);
    sys.Add(wheels_[LEFT]);
    sys.Add(wheels_[RIGHT]);
    sys.Add(wheel_links_[LEFT]);
    sys.Add(wheel_links_[RIGHT]);
    sys.Add(caster_wheel_);
    sys.Add(caster_link_joint_);
}

void CHRONO_DiffDriveRobot::set_motor(uint_t m, std::shared_ptr<actuators::DCMotor> motor)
{
    check_loaded_();
    check_motor_index_(m);
    if (!motor)
    {
        throw std::logic_error("CHRONO_DiffDriveRobot::set_motor needs a motor");
    }

    motors_[m] = motor;
    odometry_.reset();
    motors_[m]->set_max_speed(data_.max_speed / data_.wheel_radius);
    build_wheel_link_(m);
}

std::shared_ptr<actuators::DCMotor> CHRONO_DiffDriveRobot::get_motor(uint_t m) const
{
    check_loaded_();
    check_motor_index_(m);
    return motors_[m];
}

void CHRONO_DiffDriveRobot::set_motor_speed(uint_t m, real_t speed)
{
    check_loaded_();
    check_motor_index_(m);
    motors_[m]->set_speed(speed);
}

void CHRONO_DiffDriveRobot::set_motor_speed(real_t speed)
{
    set_motor_speed(LEFT, speed);
    set_motor_speed(RIGHT, speed);
}

void CHRONO_DiffDriveRobot::set_speed(real_t speed) { set_velocity(speed, 0.0); }

void CHRONO_DiffDriveRobot::set_velocity(real_t v, real_t omega)
{
    check_loaded_();

    // The wheels move at v -/+ omega L / 2 along the ground
    const real_t half_axle = data_.axle_length / 2.0;
    set_motor_speed(LEFT, (v - omega * half_axle) / data_.wheel_radius);
    set_motor_speed(RIGHT, (v + omega * half_axle) / data_.wheel_radius);
}

void CHRONO_DiffDriveRobot::update(real_t dt)
{
    check_loaded_();

    const auto *system = chassis_->GetSystem();
    const real_t time = system ? system->GetChTime() : 0.0;

    for (uint_t m = 0; m < 2; ++m)
    {
        auto &motor = motors_[m];
        const auto &link = wheel_links_[m];

        if (motor->output_type() == actuators::DCMotor::OutputType::TORQUE)
        {
            motor->step(dt, actuators::ShaftState{link->GetMotorAngle(), link->GetMotorAngleDt()});
            wheel_torques_[m]->SetConstant(motor->torque());
        }
        else
        {
            motor->step(dt);
            wheel_angles_[m]->SetSetpoint(motor->angle() - angle_offsets_[m], time + dt);
        }
    }
}

void CHRONO_DiffDriveRobot::sync(real_t)
{
    check_loaded_();

    // The encoders measure how far each wheel turned, as on a real robot
    const real_t left = motors_[LEFT]->encoder_angle();
    const real_t right = motors_[RIGHT]->encoder_angle();
    if (!odometry_)
    {
        odometry_.emplace(data_.wheel_radius, data_.axle_length);
        odometry_->reset({}, left, right);
        return;
    }
    odometry_->update(left, right);
}

runtime::DiffDriveInterfaceBase::Pose CHRONO_DiffDriveRobot::odometry() const
{
    return odometry_ ? odometry_->pose() : Pose{};
}

std::shared_ptr<chrono::ChBody> CHRONO_DiffDriveRobot::get_wheel(uint_t m) const
{
    check_loaded_();
    check_motor_index_(m);
    return wheels_[m];
}

chrono::ChVector3d CHRONO_DiffDriveRobot::axle_center() const
{
    check_loaded_();
    return 0.5 * (wheels_[LEFT]->GetPos() + wheels_[RIGHT]->GetPos());
}

real_t CHRONO_DiffDriveRobot::wheel_angle(uint_t m) const
{
    check_loaded_();
    check_motor_index_(m);
    return wheel_links_[m]->GetMotorAngle();
}

real_t CHRONO_DiffDriveRobot::wheel_torque(uint_t m) const
{
    check_loaded_();
    check_motor_index_(m);
    return wheel_links_[m]->GetMotorTorque();
}

real_t CHRONO_DiffDriveRobot::heading() const
{
    check_loaded_();
    const auto forward = chassis_->GetRot().Rotate(chrono::ChVector3d(1.0, 0.0, 0.0));
    return std::atan2(forward.y(), forward.x());
}

void CHRONO_DiffDriveRobot::set_world_pose(real_t x, real_t y, real_t yaw)
{
    check_loaded_();

    // The rigid motion that takes the axle centre and heading where they are
    // to where they should be. The links keep their frames relative to the
    // bodies they join, so moving every body with it keeps the joints intact
    const auto centre = axle_center();
    const chrono::ChFrame<> from(centre, chrono::QuatFromAngleZ(heading()));
    const chrono::ChFrame<> to(chrono::ChVector3d(x, y, centre.z()), chrono::QuatFromAngleZ(yaw));
    const chrono::ChFrame<> motion = to * from.GetInverse();

    const std::array<std::shared_ptr<chrono::ChBody>, 4> bodies{chassis_, wheels_[LEFT],
                                                                wheels_[RIGHT], caster_wheel_};
    for (const auto &body : bodies)
    {
        const chrono::ChFrame<> moved = motion * chrono::ChFrame<>(body->GetPos(), body->GetRot());
        body->SetPos(moved.GetPos());
        body->SetRot(moved.GetRot());
    }
}

void CHRONO_DiffDriveRobot::set_floor(sensors::backends::CHRONO_InfraredBackend::Floor floor)
{
    check_loaded_();
    const auto line_sensor = get_line_sensor();
    if (!line_sensor)
    {
        throw std::logic_error("The robot has no line-sensor in its robot file");
    }
    auto backend = std::dynamic_pointer_cast<sensors::backends::CHRONO_InfraredBackend>(
        line_sensor->infrared_backend());
    if (!backend)
    {
        throw std::logic_error("Only a line-sensor with the SIMULATION backend looks at a "
                               "simulated floor");
    }
    backend->set_floor(std::move(floor));
}

#ifdef BITSIM_OPENCV
cv::Mat CHRONO_DiffDriveRobot::camera_view(const sensors::FloorImage &floor) const
{
    check_loaded_();
    const auto camera = get_camera();
    if (!camera)
    {
        throw std::logic_error("The robot has no camera: its robot file has no front-camera "
                               "sensor of type downward-camera");
    }
    const auto centre = axle_center();
    return camera->view(floor, centre.x(), centre.y(), heading());
}
#endif

void CHRONO_DiffDriveRobot::set_world_position(const chrono::ChVector3d &position)
{
    chassis_->SetPos(position);
}

void CHRONO_DiffDriveRobot::set_world_position(const std::array<real_t, 3> &position)
{
    chrono::ChVector3d pos(position[0], position[1], position[2]);
    set_world_position(pos);
}

void CHRONO_DiffDriveRobot::check_loaded_() const
{
    if (!is_loaded_)
    {
        throw std::logic_error("Robot has not been loaded have you called load?");
    }
}

void CHRONO_DiffDriveRobot::check_motor_index_(uint_t m) const
{
    if (m != LEFT && m != RIGHT)
    {
        throw std::logic_error("Invalid motor index. Index must be either 0 or 1");
    }
}

} // namespace rb::bitsim_chrono
} // namespace bitsim

#endif
