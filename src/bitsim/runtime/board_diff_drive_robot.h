#ifndef BITSIM_RUNTIME_BOARD_DIFF_DRIVE_ROBOT_H
#define BITSIM_RUNTIME_BOARD_DIFF_DRIVE_ROBOT_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/actuators/dc_motor.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/boards/dc_motor_board_base.h"
#include "bitsim/estimation/diff_drive_odometry.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/sensors/sensor_base.h"
#include "bitsim/sensors/sensor_manager.h"

#ifdef BITSIM_OPENCV
#include "bitsim/sensors/downward_camera.h"
#endif

#include <array>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A real differential drive robot, run from a board such as a Raspberry Pi, with no
/// simulation: what a robot application runs on when it leaves the simulation
///
/// @details It reads the same robot file as rb::bitsim_chrono::CHRONO_DiffDriveRobot. What
/// changes is the backends, which say where each device really is:
/// - the motors, "motors" with the backend "MQTT", are the channels "left" and "right" of a
///   boards::DCMotorBoardBase, such as an Arduino that drives the motors and reads their encoders
///   and talks to the board over MQTT (boards::arduino::DCArduinoBoardImpl), on
///   `<robot>/motors/command` and `<robot>/motors/state`;
/// - the sensors are built by type, like the simulated robot's: "ultrasonic-range",
///   "infrared-array", "imu", "magnetometer", "gps" and "battery-monitor" with the backend "MQTT",
///   and "downward-camera" with the backend "MJPEG_HTTP" and the "url" of the camera's stream.
///   Other types can be registered.
///
/// A sensor with the backend "MQTT" is read on `<robot>/<key>/data` (\ref bitsim_mqtt), with the
/// robot's name and the broker of the robot file's "mqtt" section, `{"robot": "odysseus", "broker":
/// "tcp://localhost:1883"}`, and the key of the sensor's section.
///
/// A sensor with the backend SIMULATION is an error: there is no simulation to read it from.
///
/// Call connect() before running; then sync() steps the motors, which sends the commands to the
/// board and receives what it measured, and brings the odometry up to date.
///
class BoardDiffDriveRobot final : public DiffDriveInterfaceBase
{
  public:
    using json = nlohmann::json;

    ///
    /// @brief Builds a sensor from its entry in the robot file
    ///
    using SensorFactory = std::function<std::shared_ptr<sensors::SensorBase>(const json &)>;

    enum Wheel : uint_t
    {
        LEFT = 0,
        RIGHT = 1
    };

    ///
    /// @brief Register how to build the sensors of a type. Register before loading
    ///
    static void register_type(const std::string &type, SensorFactory factory);
    static bool is_registered(const std::string &type);

    ///
    /// @param board The board the motors are on
    ///
    explicit BoardDiffDriveRobot(std::shared_ptr<boards::DCMotorBoardBase> board);

    ///
    /// @brief Read the robot: its "robot-data", "motors" and "sensors"
    /// @throws std::logic_error for a motor or sensor with a backend the board cannot have
    ///
    void load(const std::filesystem::path &filename);
    void load(const json &j);

    ///
    /// @brief Connect to the board and to the sensors that have connections of their own
    ///
    void connect();

    sensors::SensorManager &sensors() override { return sensors_; }

    void set_velocity(real_t v, real_t omega) override;

    void sync(real_t t) override;

    Pose odometry() const override;

    ///
    /// @return Whether the board reports on both motors, and the camera, if any, receives frames
    ///
    bool is_ready() const override;

    std::shared_ptr<actuators::DCMotor> get_motor(uint_t m) const;
    std::shared_ptr<boards::DCMotorBoardBase> board() const noexcept { return board_; }

    real_t wheel_radius() const noexcept { return wheel_radius_; }
    real_t axle_length() const noexcept { return axle_length_; }

#ifdef BITSIM_OPENCV
    ///
    /// @return The camera of the robot file's "front-camera" entry; null if there is none
    ///
    std::shared_ptr<sensors::DownwardCamera> get_camera() const noexcept { return camera_; }
#endif

  private:
    void check_loaded_() const;

    std::shared_ptr<boards::DCMotorBoardBase> board_;
    std::array<std::shared_ptr<actuators::DCMotor>, 2> motors_;
    sensors::SensorManager sensors_;
#ifdef BITSIM_OPENCV
    std::shared_ptr<sensors::DownwardCamera> camera_;
#endif
    real_t wheel_radius_{0.0};
    real_t axle_length_{0.0};
    real_t max_speed_{0.0};

    std::optional<estimation::DiffDriveOdometry> odometry_;
    std::optional<real_t> last_sync_;
    bool is_loaded_{false};
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_MQTT
#endif // BITSIM_RUNTIME_BOARD_DIFF_DRIVE_ROBOT_H
