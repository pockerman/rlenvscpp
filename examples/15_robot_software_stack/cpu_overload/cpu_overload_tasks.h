#ifndef BITSIM_EXAMPLES_CPU_OVERLOAD_TASKS_H
#define BITSIM_EXAMPLES_CPU_OVERLOAD_TASKS_H

// The two tasks of cpu_overload that the library does not have: the estimator, which turns the
// IMU and the odometry into a pose, and the controller, which drives the square from it.

#include "cpu_overload_config.h"

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/estimation/gyro_heading.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/geometry/rotations.h"
#include "bitsim/maths/math_utils.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/sensors/messages/sensor_reading.h"

#include <algorithm>
#include <cmath>
#include <optional>

namespace cpu_overload
{

using bitsim::control::cmds::DiffDriveVelocityCmd;
using bitsim::geometry::Pose;
using bitsim::maths::wrap_angle;
using bitsim::runtime::DiffDriveInterfaceBase;
using bitsim::runtime::Publisher;
using bitsim::runtime::Subscription;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskContextBase;
using bitsim::sensors::SensorReading;

const auto PI = bitsim::consts::maths::PI;

// Stand still: no speed, no turn
const auto STOP = DiffDriveVelocityCmd{0.0, 0.0};

// Turns the gyroscope into a heading and the odometry's distance into a position. It integrates
// each sample over the time since the one before, by their stamps
class EstimatorTask final : public TaskBase
{
  public:
    // gyro_z: the position of the gyroscope's vertical axis in the IMU's values
    explicit EstimatorTask(uint_t gyro_z) : gyro_z_(gyro_z) {}

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    Pose pose() const { return Pose::planar(x_, y_, heading_.heading()); }

  private:
    uint_t gyro_z_;
    Subscription<SensorReading> imu_;
    Subscription<DiffDriveInterfaceBase::Pose> odometry_;
    Publisher<Pose> pose_;
    bitsim::estimation::GyroHeading heading_{0.0, 0.0};
    std::optional<real_t> last_stamp_;
    std::optional<DiffDriveInterfaceBase::Pose> last_odometry_;
    real_t x_{0.0};
    real_t y_{0.0};
};

inline void EstimatorTask::setup(TaskContextBase &context)
{
    imu_ = context.subscribe<SensorReading>("/imu");
    odometry_ = context.subscribe<DiffDriveInterfaceBase::Pose>("/odom");
    pose_ = context.advertise<Pose>("/pose");
}

inline void EstimatorTask::run(TaskContextBase &context)
{
    for (const auto &sample : context.take(imu_))
    {
        if (last_stamp_)
        {
            heading_.update(sample.value().values.at(gyro_z_), sample.stamp - *last_stamp_);
        }
        last_stamp_ = sample.stamp;
    }
    if (const auto odometry = context.latest(odometry_))
    {
        // The distance driven since the last odometry, along the odometry's heading, goes along
        // the gyroscope's
        const auto &now = odometry->value();
        if (last_odometry_)
        {
            const auto distance = (now.x - last_odometry_->x) * std::cos(now.yaw) +
                                  (now.y - last_odometry_->y) * std::sin(now.yaw);
            x_ += distance * std::cos(heading_.heading());
            y_ += distance * std::sin(heading_.heading());
        }
        last_odometry_ = now;
    }
    context.publish(pose_, pose());
}

// Drives the square from the latest pose: a side, holding its heading, until it has gone the side's
// length, then a quarter turn on the spot, four times. It stops if the sonar hears something too
// close
class ControllerTask final : public TaskBase
{
  public:
    // range: the position of the range in the sonar's values
    ControllerTask(const SquareConfig &square, uint_t range) : square_(square), range_(range) {}

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    bool done() const noexcept { return stopped_ || (n_sides_ == 4 && !turning_); }
    bool stopped() const noexcept { return stopped_; }

    // When the controller found the square done [s, by its clock]
    real_t done_time() const noexcept { return done_time_; }

  private:
    DiffDriveVelocityCmd decide_(const Pose &pose);

    SquareConfig square_;
    uint_t range_;
    Subscription<Pose> pose_;
    Subscription<SensorReading> sonar_;
    Publisher<DiffDriveVelocityCmd> command_;
    real_t heading_{0.0};
    real_t start_x_{0.0};
    real_t start_y_{0.0};
    bool turning_{false};
    uint_t n_sides_{0};
    bool stopped_{false};
    real_t done_time_{0.0};
};

inline void ControllerTask::setup(TaskContextBase &context)
{
    pose_ = context.subscribe<Pose>("/pose");
    sonar_ = context.subscribe<SensorReading>("/sonar");
    command_ = context.advertise<DiffDriveVelocityCmd>("/cmd_vel");
}

inline void ControllerTask::run(TaskContextBase &context)
{
    if (done())
    {
        return;
    }
    if (const auto sonar = context.latest(sonar_))
    {
        stopped_ = sonar->value().values.at(range_) < square_.stop_distance;
    }
    const auto pose = context.latest(pose_);
    const auto command = stopped_ || !pose ? STOP : decide_(pose->value());
    context.publish(command_, command);
    if (done())
    {
        done_time_ = context.now();
    }
}

inline DiffDriveVelocityCmd ControllerTask::decide_(const Pose &pose)
{
    const auto yaw = bitsim::geometry::to_yaw_pitch_roll(pose.rotation).yaw;
    if (turning_)
    {
        // The heading still to turn, the short way round: wrap_angle brings it into (-pi, pi]
        const auto error = wrap_angle(heading_ - yaw);
        if (std::abs(error) >= square_.heading_tolerance)
        {
            return {0.0, std::clamp(square_.turn_gain * error, -square_.max_turn_rate,
                                    square_.max_turn_rate)};
        }
        turning_ = false;
        start_x_ = pose.position.x();
        start_y_ = pose.position.y();
        if (done())
        {
            return STOP;
        }
    }
    if (std::hypot(pose.position.x() - start_x_, pose.position.y() - start_y_) >= square_.side)
    {
        ++n_sides_;
        heading_ = wrap_angle(heading_ + 0.5 * PI);
        turning_ = true;
        return STOP;
    }
    return {square_.speed, square_.heading_gain * wrap_angle(heading_ - yaw)};
}

} // namespace cpu_overload
#endif // BITSIM_EXAMPLES_CPU_OVERLOAD_TASKS_H
