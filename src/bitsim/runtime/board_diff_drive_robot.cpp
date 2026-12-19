#include "bitsim/runtime/board_diff_drive_robot.h"

#include "bitsim/network/messages.h"

#ifdef BITSIM_MQTT

#include "bitsim/actuators/backends/mqtt_dc_motor_backend.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/sensors/backends/mqtt_battery_monitor_backend.h"
#include "bitsim/sensors/backends/mqtt_gps_backend.h"
#include "bitsim/sensors/backends/mqtt_imu_backend.h"
#include "bitsim/sensors/backends/mqtt_infrared_backend.h"
#include "bitsim/sensors/backends/mqtt_magnetometer_backend.h"
#include "bitsim/sensors/backends/mqtt_ultrasound_backend.h"
#include "bitsim/sensors/battery_monitor_sensor.h"
#include "bitsim/sensors/gps_sensor.h"
#include "bitsim/sensors/imu_sensor.h"
#include "bitsim/sensors/infrared_sensor.h"
#include "bitsim/sensors/magnetometer_sensor.h"
#include "bitsim/sensors/ultrasonic_sensor.h"

#ifdef BITSIM_OPENCV
#include "bitsim/sensors/backends/mjpeg_http_camera_backend.h"
#endif

#include <algorithm>
#include <fstream>
#include <stdexcept>
#include <unordered_map>

namespace bitsim
{
namespace runtime
{

namespace
{

using json = BoardDiffDriveRobot::json;
using SensorFactory = BoardDiffDriveRobot::SensorFactory;

const std::string SIMULATION = "SIMULATION";
const std::string CAMERA_TYPE = "downward-camera";

// A board has no simulation to read a sensor from
std::string board_backend(const json &j, const std::string &what)
{
    const auto backend = j.value("backend", SIMULATION);
    if (backend == SIMULATION || backend == "CHRONO")
    {
        throw std::logic_error("BoardDiffDriveRobot: the " + what + " has the backend " + backend +
                               ", and a board has no simulation; give it a real backend");
    }
    return backend;
}

std::shared_ptr<sensors::SensorBase> build_ultrasonic_range(const json &j)
{
    auto sensor = sensors::UltrasonicSensor::create(board_backend(j, "sensor"),
                                                    j.value("name", consts::INVALID_STR));
    sensor->range_backend()->load(j);
    sensor->init();
    return sensor;
}

std::shared_ptr<sensors::SensorBase> build_infrared_array(const json &j)
{
    auto sensor = sensors::InfraredSensor::create(board_backend(j, "sensor"),
                                                  j.value("name", consts::INVALID_STR));
    sensor->infrared_backend()->load(j);
    if (j.contains("threshold"))
    {
        sensor->set_threshold(j.at("threshold").get<real_t>());
    }
    sensor->init();
    return sensor;
}

std::shared_ptr<sensors::SensorBase> build_imu(const json &j)
{
    auto sensor = sensors::IMUSensor::create(board_backend(j, "sensor"),
                                             j.value("name", consts::INVALID_STR));
    sensor->imu_backend()->load(j);
    sensor->init();
    return sensor;
}

std::shared_ptr<sensors::SensorBase> build_magnetometer(const json &j)
{
    auto sensor = sensors::MagnetometerSensor::create(board_backend(j, "sensor"),
                                                      j.value("name", consts::INVALID_STR));
    sensor->magnetometer_backend()->load(j);
    sensor->init();
    return sensor;
}

std::shared_ptr<sensors::SensorBase> build_battery_monitor(const json &j)
{
    auto sensor = sensors::BatteryMonitorSensor::create(board_backend(j, "sensor"),
                                                        j.value("name", consts::INVALID_STR));
    sensor->battery_monitor_backend()->load(j);
    sensor->init();
    return sensor;
}

std::shared_ptr<sensors::SensorBase> build_gps(const json &j)
{
    auto sensor = sensors::GPSSensor::create(board_backend(j, "sensor"),
                                             j.value("name", consts::INVALID_STR));
    sensor->gps_backend()->load(j);
    sensor->init();
    return sensor;
}

#ifdef BITSIM_OPENCV
// A camera that looks down at the floor ahead, whose frames come from an MJPEG stream
std::shared_ptr<sensors::SensorBase> build_downward_camera(const json &j)
{
    using sensors::backends::MJPEG_HTTPCameraBackend;

    const auto backend = board_backend(j, "camera");
    if (backend != MJPEG_HTTPCameraBackend::BACKEND_TYPE)
    {
        throw std::logic_error("BoardDiffDriveRobot: a downward-camera needs the backend " +
                               MJPEG_HTTPCameraBackend::BACKEND_TYPE + ", not " + backend);
    }
    MJPEG_HTTPCameraBackend::Config stream;
    stream.url = j.at("url").get<std::string>();
    stream.timeout = j.value("timeout", stream.timeout);

    sensors::DownwardCamera::Config config;
    config.read(j);
    auto camera =
        std::make_shared<sensors::DownwardCamera>(config, j.value("name", consts::INVALID_STR));
    camera->set_backend(std::make_shared<MJPEG_HTTPCameraBackend>(stream));
    camera->init();
    return camera;
}
#endif

std::unordered_map<std::string, SensorFactory> &sensor_factories()
{
    static std::unordered_map<std::string, SensorFactory> factories{
        {"ultrasonic-range", build_ultrasonic_range},
        {"infrared-array", build_infrared_array},
        {"imu", build_imu},
        {"magnetometer", build_magnetometer},
        {"gps", build_gps},
        {"battery-monitor", build_battery_monitor},
#ifdef BITSIM_OPENCV
        {CAMERA_TYPE, build_downward_camera},
#endif
    };
    return factories;
}

// Connect the backends that have connections of their own
void connect_sensor(const sensors::SensorBase &sensor)
{
    if (const auto *range = dynamic_cast<const sensors::UltrasonicSensor *>(&sensor))
    {
        if (auto backend = std::dynamic_pointer_cast<sensors::backends::MQTT_UltrasonicBackend>(
                range->range_backend()))
        {
            backend->connect();
        }
    }
    else if (const auto *infrared = dynamic_cast<const sensors::InfraredSensor *>(&sensor))
    {
        if (auto backend = std::dynamic_pointer_cast<sensors::backends::MQTT_InfraredBackend>(
                infrared->infrared_backend()))
        {
            backend->connect();
        }
    }
    else if (const auto *imu = dynamic_cast<const sensors::IMUSensor *>(&sensor))
    {
        if (auto backend =
                std::dynamic_pointer_cast<sensors::backends::MQTT_IMUBackend>(imu->imu_backend()))
        {
            backend->connect();
        }
    }
    else if (const auto *magnetometer = dynamic_cast<const sensors::MagnetometerSensor *>(&sensor))
    {
        if (auto backend = std::dynamic_pointer_cast<sensors::backends::MQTT_MagnetometerBackend>(
                magnetometer->magnetometer_backend()))
        {
            backend->connect();
        }
    }
    else if (const auto *battery = dynamic_cast<const sensors::BatteryMonitorSensor *>(&sensor))
    {
        if (auto backend = std::dynamic_pointer_cast<sensors::backends::MQTT_BatteryMonitorBackend>(
                battery->battery_monitor_backend()))
        {
            backend->connect();
        }
    }
    else if (const auto *gps = dynamic_cast<const sensors::GPSSensor *>(&sensor))
    {
        if (auto backend =
                std::dynamic_pointer_cast<sensors::backends::MQTT_GPSBackend>(gps->gps_backend()))
        {
            backend->connect();
        }
    }
#ifdef BITSIM_OPENCV
    else if (const auto *camera = dynamic_cast<const sensors::DownwardCamera *>(&sensor))
    {
        if (camera->backend())
        {
            camera->backend()->connect();
        }
    }
#endif
}

} // namespace

void BoardDiffDriveRobot::register_type(const std::string &type, SensorFactory factory)
{
    if (!factory)
    {
        throw std::invalid_argument("BoardDiffDriveRobot: no factory for the sensor type " + type);
    }
    sensor_factories()[type] = std::move(factory);
}

bool BoardDiffDriveRobot::is_registered(const std::string &type)
{
    return sensor_factories().count(type) > 0;
}

BoardDiffDriveRobot::BoardDiffDriveRobot(std::shared_ptr<boards::DCMotorBoardBase> board)
    : board_(std::move(board))
{
    if (!board_)
    {
        throw std::invalid_argument("BoardDiffDriveRobot needs a board");
    }
}

void BoardDiffDriveRobot::load(const std::filesystem::path &filename)
{
    std::ifstream file(filename);
    if (!file)
    {
        throw std::runtime_error("BoardDiffDriveRobot: cannot open " + filename.string());
    }
    load(json::parse(file));
}

void BoardDiffDriveRobot::load(const json &j)
{
    const auto &data = j.at("robot-data");
    wheel_radius_ = data.at("wheel_radius").get<real_t>();
    axle_length_ = data.at("axle_length").get<real_t>();
    max_speed_ = data.at("max_speed").get<real_t>();

    const auto &motors = j.at("motors");
    const auto backend = board_backend(motors, "motors");
    if (backend != actuators::backends::MQTT_DCMotorBackend::BACKEND_TYPE)
    {
        throw std::logic_error("BoardDiffDriveRobot: the motors need the backend " +
                               actuators::backends::MQTT_DCMotorBackend::BACKEND_TYPE + ", not " +
                               backend);
    }
    const real_t bandwidth = motors.value("bandwidth", 30.0);
    const std::array<std::string, 2> names{"left", "right"};
    for (uint_t m = 0; m < 2; ++m)
    {
        auto motor_backend =
            std::make_shared<actuators::backends::MQTT_DCMotorBackend>(board_, m, bandwidth);
        motors_[m] = std::make_shared<actuators::DCMotor>(motor_backend, names[m]);
        motors_[m]->set_max_speed(max_speed_ / wheel_radius_);
    }

    sensors_.clear();
#ifdef BITSIM_OPENCV
    camera_.reset();
#endif
    for (const auto &[key, entry] : j.at("sensors").at("sensors").items())
    {
        if (!entry.is_object() || !entry.value("enable", true))
        {
            continue;
        }
        if (!entry.contains("type"))
        {
            throw std::logic_error("BoardDiffDriveRobot: the sensor " + key + " has no type");
        }
        const auto type = entry.at("type").get<std::string>();
        const auto factory = sensor_factories().find(type);
        if (factory == sensor_factories().end())
        {
            throw std::logic_error("BoardDiffDriveRobot: no factory for the sensor " + key +
                                   " of type " + type + ": register one with register_type()");
        }
        // the robot and the broker of the robot's mqtt section, and the sensor's name, for the
        // topic it is on
        auto sensor = factory->second(network::device_section(entry, key, j.value("mqtt", json())));
        if (!sensor)
        {
            throw std::logic_error("BoardDiffDriveRobot: the factory of the type " + type +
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
        sensors_.add(sensor);
#ifdef BITSIM_OPENCV
        if (key == "front-camera")
        {
            camera_ = std::dynamic_pointer_cast<sensors::DownwardCamera>(sensor);
        }
#endif
    }

    odometry_.reset();
    last_sync_.reset();
    is_loaded_ = true;
}

void BoardDiffDriveRobot::connect()
{
    check_loaded_();
    board_->connect();
    for (const auto &sensor : sensors_)
    {
        connect_sensor(*sensor);
    }
}

void BoardDiffDriveRobot::set_velocity(real_t v, real_t omega)
{
    check_loaded_();
    const real_t half_axle = axle_length_ / 2.0;
    motors_[LEFT]->set_speed((v - omega * half_axle) / wheel_radius_);
    motors_[RIGHT]->set_speed((v + omega * half_axle) / wheel_radius_);
}

void BoardDiffDriveRobot::sync(real_t t)
{
    check_loaded_();

    // Stepping the motors sends their targets to the board and takes in what it reported
    const real_t dt = last_sync_ ? std::max(t - *last_sync_, 0.0) : 0.0;
    last_sync_ = t;
    for (auto &motor : motors_)
    {
        motor->step(dt);
    }

    const real_t left = motors_[LEFT]->encoder_angle();
    const real_t right = motors_[RIGHT]->encoder_angle();
    if (!odometry_)
    {
        odometry_.emplace(wheel_radius_, axle_length_);
        odometry_->reset({}, left, right);
        return;
    }
    odometry_->update(left, right);
}

DiffDriveInterfaceBase::Pose BoardDiffDriveRobot::odometry() const
{
    return odometry_ ? odometry_->pose() : Pose{};
}

bool BoardDiffDriveRobot::is_ready() const
{
    if (!is_loaded_ || !motors_[LEFT]->is_ready() || !motors_[RIGHT]->is_ready())
    {
        return false;
    }
#ifdef BITSIM_OPENCV
    if (camera_ && camera_->backend() && !camera_->backend()->is_alive())
    {
        return false;
    }
#endif
    return true;
}

std::shared_ptr<actuators::DCMotor> BoardDiffDriveRobot::get_motor(uint_t m) const
{
    check_loaded_();
    if (m > RIGHT)
    {
        throw std::out_of_range("BoardDiffDriveRobot: there is no motor " + std::to_string(m));
    }
    return motors_[m];
}

void BoardDiffDriveRobot::check_loaded_() const
{
    if (!is_loaded_)
    {
        throw std::logic_error("BoardDiffDriveRobot: load the robot first");
    }
}

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_MQTT
