#ifndef BITSIM_RIGID_BODIES_CHRONO_ROBOTS_DIFF_DRIVE_ROBOT_H
#define BITSIM_RIGID_BODIES_CHRONO_ROBOTS_DIFF_DRIVE_ROBOT_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "bitsim/actuators/dc_motor.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/diff_drive_odometry.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/rigid_bodies/chrono_robots/chrono_robot_pose.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/sensors/downward_camera.h"
#include "bitsim/sensors/imu_sensor.h"
#include "bitsim/sensors/infrared_sensor.h"
#include "bitsim/sensors/lidar_sensor.h"
#include "bitsim/sensors/sensor_base.h"
#include "bitsim/sensors/sensor_manager.h"
#include "bitsim/sensors/ultrasonic_sensor.h"
#include "bitsim/worlds/chrono_world.h"

#include <chrono/functions/ChFunctionConst.h>
#include <chrono/functions/ChFunctionSetpoint.h>
#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChLinkLock.h>
#include <chrono/physics/ChLinkMotorRotation.h>
#include <chrono/physics/ChSystemNSC.h>

#include <array>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>

namespace bitsim
{
namespace rb::bitsim_chrono
{

/**
 * @class CHRONO_DiffDriveRobot
 * @ingroup rb_chrono
 * @brief A differential-drive robot in Chrono: a chassis, two driven wheels
 * and a ball caster. Each driven wheel has an actuators::DCMotor.
 *
 * How a motor turns its wheel depends on its backend. A simulated motor
 * produces a torque, and Chrono moves the wheel. A real motor on a board has
 * already turned, so Chrono turns the wheel to the angle it reports, and the
 * contact with the ground moves the robot. Either way, call update(dt) before
 * every DoStepDynamics(dt).
 *
 * The motors come from the "motors" section of the robot file. Without one, or
 * to use real motors, attach them with set_motor() before or after add_to_sys().
 *
 * It implements runtime::DiffDriveInterfaceBase, so a runtime::Runner can run a robot application
 * on it: the application sees the robot's sensors, commands its velocity, and knows where it is
 * from the odometry of the motors' encoders, as on a real robot.
 */
class CHRONO_DiffDriveRobot : public runtime::DiffDriveInterfaceBase
{
  public:
    using json = nlohmann::json;

    ///
    /// @brief The wheels, in the order of the motors
    ///
    enum Wheel : uint_t
    {
        LEFT = 0,
        RIGHT = 1
    };

    ///
    /// Helper class to assemble some robot data
    ///
    struct RobotData
    {
        real_t max_speed;           ///< the largest speed of a wheel on the ground [m/s]
        real_t wheel_radius;        ///< [m]
        real_t wheel_width;         ///< [m]
        real_t axle_length;         ///< the distance between the wheels [m]
        real_t density;             ///< [kg/m^3]
        real_t caster_wheel_radius; ///< [m]

        template <typename Archive> void read(const Archive &arch);
    };

    ///
    /// @brief The sensors of the robot: a sensors::SensorManager, which reads each sensor at its
    /// own rate, that loads the sensors from the robot file.
    ///
    /// Every entry of the robot file's sensors has a `type`, and a factory registered for that type
    /// builds the sensor. Three types are built in:
    ///
    /// - `ultrasonic-range`, an ultrasonic range sensor, sensors::UltrasonicSensor
    /// - `infrared-array`, infrared elements that look at the floor, sensors::InfraredSensor
    /// - `imu`, an accelerometer and a gyroscope, sensors::IMUSensor
    /// - `lidar`, a 2D scanning lidar, sensors::LidarSensor
    /// - `downward-camera`, a camera that looks down at the floor ahead, sensors::DownwardCamera,
    ///   and `pinhole-camera`, a camera mounted at any height and tilt that looks at the floor,
    ///   sensors::PinholeCamera, when bitsim is built with OpenCV; without it these entries are
    ///   left out
    ///
    /// register_type() adds more. A robot file can have several sensors of one type, such as a
    /// sonar on each side; each is found by its name with get() or get<T>(). The sensors with the
    /// keys `front-sonar`, `rear-sonar`, `line-sensor` and `imu` are also the robot's
    /// get_sonar(), get_rear_sonar(), get_line_sensor() and get_imu(), and an entry with one of
    /// these keys may leave out its type. The `front-camera` is the robot's get_camera(), and the
    /// `lidar` its get_lidar().
    ///
    /// The `update_rate` of an entry, in Hz, is how often update() reads the sensor.
    ///
    class RobotSensorManager : public sensors::SensorManager
    {

      public:
        ///
        /// @brief Where the sensors are mounted: the robot's body, the world that the simulated
        /// sensors measure, and the name of the body in that world
        ///
        struct Mount
        {
            std::shared_ptr<chrono::ChBody> body;           ///< the body, to draw the sensors on
            std::shared_ptr<const worlds::WorldBase> world; ///< what simulated sensors measure
            std::string body_name;                          ///< the body's name in the world
        };

        ///
        /// @brief Builds a sensor from its entry in the robot file, mounted on the body, with
        /// its backend loaded and the sensor initialised, ready to read. If the sensor has no
        /// name, it gets the key of its entry
        ///
        using SensorFactory = std::function<std::shared_ptr<sensors::SensorBase>(
            const nlohmann::json &entry, const Mount &mount)>;

        ///
        /// @brief Build the sensors of the given type with factory. Register a type before
        /// loading a robot file that uses it. Registering a type again replaces its factory
        ///
        static void register_type(const std::string &type, SensorFactory factory);

        ///
        /// @return Whether a factory is registered for the type
        ///
        static bool is_registered(const std::string &type);

        RobotSensorManager() = default;

        /// Load the sensors of the robot from the archive, forgetting any loaded before. Each
        /// enabled entry is built by the factory of its type; see register_type(). Each has a
        /// `backend`: SIMULATION, or MQTT for a real sensor on a board. An MQTT backend reads its
        /// broker and topic from the file too; connect it before reading the sensor.
        ///
        /// @tparam Archive The type of the archive, for example nlohmann::json
        /// @param arch The sensors section of the robot file
        /// @param mount Where the sensors are mounted
        /// @throws std::logic_error if an entry has a type that is not registered
        template <typename Archive> void read(const Archive &arch, const Mount &mount);

        ///
        /// @return The front-sonar of the robot file, or null if it has none
        ///
        std::shared_ptr<sensors::UltrasonicSensor> front_sonar() const noexcept
        {
            return front_sonar_;
        }

        ///
        /// @return The rear-sonar of the robot file, or null if it has none
        ///
        std::shared_ptr<sensors::UltrasonicSensor> rear_sonar() const noexcept
        {
            return rear_sonar_;
        }

        ///
        /// @return The line-sensor of the robot file, or null if it has none
        ///
        std::shared_ptr<sensors::InfraredSensor> line_sensor() const noexcept
        {
            return line_sensor_;
        }

        ///
        /// @return The imu of the robot file, or null if it has none
        ///
        std::shared_ptr<sensors::IMUSensor> imu() const noexcept { return imu_; }

        ///
        /// @return The lidar of the robot file, or null if it has none
        ///
        std::shared_ptr<sensors::LidarSensor> lidar() const noexcept { return lidar_; }

#ifdef BITSIM_OPENCV
        ///
        /// @return The front-camera of the robot file, or null if it has none
        ///
        std::shared_ptr<sensors::DownwardCamera> camera() const noexcept { return camera_; }
#endif

      private:
        std::shared_ptr<sensors::UltrasonicSensor> front_sonar_;
        std::shared_ptr<sensors::UltrasonicSensor> rear_sonar_;
        std::shared_ptr<sensors::InfraredSensor> line_sensor_;
        std::shared_ptr<sensors::IMUSensor> imu_;
        std::shared_ptr<sensors::LidarSensor> lidar_;
#ifdef BITSIM_OPENCV
        std::shared_ptr<sensors::DownwardCamera> camera_;
#endif
    };

    ///
    /// @brief Constructor
    ///
    CHRONO_DiffDriveRobot() = default;

    ///
    /// @brief Load the robot details form the specified filename
    ///
    void load(const std::filesystem::path &filename);

    ///
    /// @brief Load the robot details form the specified json structure
    ///
    void load(const json &j);

    ///
    /// @return The number of wheel motors this robot has
    ///
    uint_t n_wheel_motors() const noexcept { return 2; }

    ///
    /// @brief Replace the motor of a wheel. The wheel is reconnected to the
    /// chassis to match the backend of the motor
    ///
    void set_motor(uint_t m, std::shared_ptr<actuators::DCMotor> motor);

    ///
    /// @return The motor of a wheel. m = 0 is the left and m = 1 the right
    ///
    std::shared_ptr<actuators::DCMotor> get_motor(uint_t m) const;

    ///
    /// @brief Set the target speed of the m-th wheel [rad/s]
    /// m=0 => left motor
    /// m=1 => right motor
    ///
    void set_motor_speed(uint_t m, real_t speed);

    ///
    /// @brief Set both wheels to the same target speed [rad/s]
    ///
    void set_motor_speed(real_t speed);

    ///
    /// @brief Drive straight at the given speed [m/s]
    ///
    void set_speed(real_t speed);

    ///
    /// @brief Drive with a forward speed v [m/s] and a turning rate omega
    /// [rad/s], positive to the left
    ///
    void set_velocity(real_t v, real_t omega) override;

    ///
    /// @brief Advance the motors by dt and pass their output to the wheels.
    /// Call it before every DoStepDynamics(dt)
    ///
    void update(real_t dt);

    ///
    /// @return The angle of a wheel relative to the chassis, as Chrono has it [rad]
    ///
    real_t wheel_angle(uint_t m) const;

    ///
    /// @return The torque on a wheel, as Chrono has it [N m]
    ///
    real_t wheel_torque(uint_t m) const;

    ///
    /// Get the pose of the robot
    ///
    const CHRONO_RobotPose &get_pose() const { return pose_; }

    ///
    /// @return The chassis of the robot
    ///
    std::shared_ptr<chrono::ChBody> get_chassis() const { return chassis_; }

    ///
    /// @return A wheel of the robot. m = 0 is the left and m = 1 the right
    ///
    std::shared_ptr<chrono::ChBody> get_wheel(uint_t m) const;

    ///
    /// @return The point halfway between the wheels, in world coordinates. The
    /// robot turns on the spot around it
    ///
    chrono::ChVector3d axle_center() const;

    ///
    /// @return The direction the robot faces, as the angle from the world x
    /// axis about the z axis [rad]
    ///
    real_t heading() const;

    ///
    /// @brief Move the whole robot so that its axle centre is at (x, y) and it
    /// faces yaw. Its height does not change. Use it before the simulation
    /// starts: it moves the bodies without changing their velocities
    /// @param x The x coordinate of the axle centre [m]
    /// @param y The y coordinate of the axle centre [m]
    /// @param yaw The heading, see heading() [rad]
    ///
    void set_world_pose(real_t x, real_t y, real_t yaw);

    ///
    /// @return The ultrasonic sensor that looks ahead, the front-sonar of the
    /// robot file. Null if the robot has none
    ///
    std::shared_ptr<sensors::UltrasonicSensor> get_sonar() const noexcept
    {
        return sensor_manager_.front_sonar();
    }

    ///
    /// @return The ultrasonic sensor that looks behind, the rear-sonar of the robot file. Null if
    /// the robot has none
    ///
    std::shared_ptr<sensors::UltrasonicSensor> get_rear_sonar() const noexcept
    {
        return sensor_manager_.rear_sonar();
    }

    ///
    /// @return The infrared elements that look at the floor, the line-sensor
    /// of the robot file. Null if the robot has none
    ///
    std::shared_ptr<sensors::InfraredSensor> get_line_sensor() const noexcept
    {
        return sensor_manager_.line_sensor();
    }

    ///
    /// @return The accelerometer and gyroscope on the chassis, the imu of the
    /// robot file. Null if the robot has none
    ///
    std::shared_ptr<sensors::IMUSensor> get_imu() const noexcept { return sensor_manager_.imu(); }

    ///
    /// @return The 2D lidar, the lidar of the robot file. Null if the robot has none
    ///
    std::shared_ptr<sensors::LidarSensor> get_lidar() const noexcept
    {
        return sensor_manager_.lidar();
    }

    ///
    /// @brief Set the floor that the simulated infrared sensors look at: the floor of world()
    ///
    void set_floor(worlds::WorldBase::Floor floor) { world_->set_floor(std::move(floor)); }

    ///
    /// @return The world the robot's simulated sensors measure: the Chrono system the robot is
    /// in, with the chassis as the body called CHASSIS
    ///
    const std::shared_ptr<worlds::CHRONO_World> &world() const noexcept { return world_; }

    /// @brief The name of the chassis in world()
    static const std::string CHASSIS;

#ifdef BITSIM_OPENCV
    ///
    /// @return The camera that looks down at the floor ahead, read from the
    /// front-camera sensor of the robot file. Null if the robot has none. It is one of the
    /// sensors of get_sensor_manager(), and knows where the robot is; give it a floor to look at
    /// with its set_floor() before the manager reads it
    ///
    std::shared_ptr<sensors::DownwardCamera> get_camera() const noexcept
    {
        return sensor_manager_.camera();
    }

    ///
    /// @brief What the robot's camera sees of the given floor where the robot
    /// is now. It does not change what the camera last read
    ///
    cv::Mat camera_view(const sensors::FloorImage &floor) const;
#endif

    ///
    /// @return The data read from the robot file
    ///
    const RobotData &get_data() const noexcept { return data_; }

    ///
    /// Add the components of this robot to the given chrono::ChSystemNSC
    /// @param sys
    void add_to_sys(chrono::ChSystemNSC &sys) const;

    ///
    /// @return The sensors of the robot. Call its update() with the simulation time at every step
    /// to read each sensor at its own rate
    ///
    RobotSensorManager &get_sensor_manager() { return sensor_manager_; }

    ///
    /// @brief The sensors, for a robot application: get_sensor_manager()
    ///
    sensors::SensorManager &sensors() override { return sensor_manager_; }

    ///
    /// @brief Bring the odometry up to date with the motors' encoders. A runtime::Runner calls it
    /// at every tick; update() and DoStepDynamics() move the robot in between
    ///
    void sync(real_t t) override;

    ///
    /// @brief Where the robot is from its encoders, as of the last sync(): from the origin,
    /// heading along x, where it was at the first sync() after it was loaded
    ///
    Pose odometry() const override;
    const RobotSensorManager &get_sensor_manager() const { return sensor_manager_; }

    /// @brief Explicitly set the world position of the chassis. It moves the
    /// chassis only, not the wheels; use set_world_pose to move the robot
    /// @param position
    ///
    void set_world_position(const chrono::ChVector3d &position);

    /// @brief Explicitly set the world position of the chassis. It moves the
    /// chassis only, not the wheels; use set_world_pose to move the robot
    /// @param position
    ///
    void set_world_position(const std::array<real_t, 3> &position);

  private:
    void check_loaded_() const;
    void check_motor_index_(uint_t m) const;
    void build_wheel_link_(uint_t m);

    /// the components of the robot
    std::shared_ptr<chrono::ChBodyEasyBox> chassis_;
    std::array<std::shared_ptr<chrono::ChBodyEasyCylinder>, 2> wheels_;
    std::array<chrono::ChVector3d, 2> wheel_positions_;
    std::shared_ptr<chrono::ChBodyEasySphere> caster_wheel_;
    std::shared_ptr<chrono::ChLinkLockSpherical> caster_link_joint_;

    /// The motors and how they connect the wheels to the chassis
    std::array<std::shared_ptr<actuators::DCMotor>, 2> motors_;
    std::array<std::shared_ptr<chrono::ChLinkMotorRotation>, 2> wheel_links_;
    std::array<std::shared_ptr<chrono::ChFunctionConst>, 2> wheel_torques_;
    std::array<std::shared_ptr<chrono::ChFunctionSetpoint>, 2> wheel_angles_;
    std::array<real_t, 2> angle_offsets_{0.0, 0.0};

    /// The pose of the chassis
    CHRONO_RobotPose pose_;
    RobotData data_;
    RobotSensorManager sensor_manager_;
    std::shared_ptr<worlds::CHRONO_World> world_{std::make_shared<worlds::CHRONO_World>()};

    /// The odometry of the encoders; made at the first sync()
    std::optional<estimation::DiffDriveOdometry> odometry_;

    bool is_loaded_{false};
};
} // namespace rb::bitsim_chrono
} // namespace bitsim

#endif

#endif // BITSIM_RIGID_BODIES_CHRONO_ROBOTS_DIFF_DRIVE_ROBOT_H
