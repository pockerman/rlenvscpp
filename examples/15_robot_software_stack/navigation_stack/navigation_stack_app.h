#ifndef BITSIM_EXAMPLES_NAVIGATION_STACK_APP_H
#define BITSIM_EXAMPLES_NAVIGATION_STACK_APP_H

// The robot's application: a mission across several goals in the warehouse. It is a DiffDriveApp,
// written as for a Runner; the example runs it on the stack, as tasks.
//
// - Localisation: an EKF, bitsim::estimation::DiffDriveEKF, predicts with the distance the
//   odometry drove and the IMU's gyroscope, and corrects with a few beams of each lidar scan
//   against the walls and shelves it knows.
// - Mapping: every scan is folded into an occupancy map, at the pose the EKF gives.
// - Planning: Theta* on the known warehouse, from where the EKF says the robot is to the goal.
// - Control: pure pursuit along the path, on the EKF's pose.
// - The mission: a state machine, plan, then drive, for each goal in turn; done after the last,
//   failed if a goal cannot be planned to.

#include "navigation_stack_config.h"

#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/diff_drive_ekf.h"
#include "bitsim/maths/math_utils.h"
#include "bitsim/planning/grid_search.h"
#include "bitsim/planning/occupancy_grid.h"
#include "bitsim/planning/probability_grid.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/robot_app.h"
#include "bitsim/sensors/imu_sensor.h"
#include "bitsim/sensors/lidar_sensor.h"
#include "bitsim/trajectory/rounded_rectangle.h"
#include "bitsim/worlds/box_world.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace navigation_stack
{

using bitsim::estimation::Box2d;
using bitsim::estimation::DiffDriveEKF;
using bitsim::estimation::DiffDriveMap;
using bitsim::maths::wrap_angle;
using bitsim::planning::OccupancyGrid;
using bitsim::planning::ProbabilityGrid;
using bitsim::runtime::DiffDriveInterfaceBase;
using bitsim::sensors::IMUSensor;
using bitsim::sensors::LidarSensor;
using bitsim::worlds::BoxWorld;
using Pose = DiffDriveInterfaceBase::Pose;

// The points of a planned path are this far apart, for pure pursuit [m]
const auto PATH_STEP = 0.05;
// The thickness of the walls the EKF knows, outside the warehouse [m]
const auto WALL_THICKNESS = 0.2;
// The EKF's map needs a line on the floor for its line sensor; the warehouse has none, and the
// application never corrects with one: a small track, out of the way
const auto UNUSED_TRACK = bitsim::trajectory::RoundedRectangle(0.5, 0.25, 0.1);

// Where the lidar sits: ahead of and to the left of the centre of the axle [m]
struct LidarMount
{
    real_t x{0.0};
    real_t y{0.0};
};

// When the robot reached a goal, by the application's clock [s]
struct GoalReached
{
    uint_t goal;
    real_t time;
};

// The walls and shelves of the warehouse, as the EKF's map
inline DiffDriveMap ekf_map(const BoxWorld &world)
{
    const auto w = world.width();
    const auto h = world.height();
    const auto t = WALL_THICKNESS;
    std::vector<Box2d> boxes{
        {-t, -t, w + t, 0.0}, {-t, h, w + t, h + t}, {-t, 0.0, 0.0, h}, {w, 0.0, w + t, h}};
    for (const auto &b : world.obstacles())
    {
        boxes.push_back({b.x0, b.y0, b.x1, b.y1});
    }
    return DiffDriveMap(UNUSED_TRACK, std::move(boxes));
}

// The map of the warehouse it builds, with a margin past the walls
inline ProbabilityGrid empty_map(const BoxWorld &world, const AppConfig &config)
{
    const auto n_cols =
        static_cast<uint_t>(std::ceil((world.width() + 2.0 * config.map_margin) / config.map_cell));
    const auto n_rows = static_cast<uint_t>(
        std::ceil((world.height() + 2.0 * config.map_margin) / config.map_cell));
    return ProbabilityGrid(n_cols, n_rows, config.map_cell, -config.map_margin, -config.map_margin);
}

class NavigationApp final : public bitsim::runtime::DiffDriveApp
{
  public:
    // start: where the robot is at the start, which the EKF starts from
    NavigationApp(const AppConfig &config, const BoxWorld &world, const LidarMount &mount,
                  const Pose &start);

    real_t control_period() const override { return config_.control_period; }
    void setup(DiffDriveInterfaceBase &robot) override;
    void on_sensors(const std::vector<sensor_ptr> &read, real_t t) override;
    void step(real_t t, DiffDriveInterfaceBase &robot) override;
    bool done() const override { return state_ == Mission::DONE || state_ == Mission::FAILED; }

    // Where the EKF says the robot is
    Pose estimate() const;
    bool failed() const noexcept { return state_ == Mission::FAILED; }
    const std::vector<GoalReached> &goals_reached() const noexcept { return reached_; }
    const ProbabilityGrid &map() const noexcept { return map_; }
    uint_t n_scans() const noexcept { return n_scans_; }

  private:
    enum class Mission
    {
        PLAN,
        DRIVE,
        DONE,
        FAILED
    };
    using Handler = void (NavigationApp::*)(real_t, DiffDriveInterfaceBase &);

    void plan(real_t t, DiffDriveInterfaceBase &robot);
    void drive(real_t t, DiffDriveInterfaceBase &robot);
    void predict(real_t t, const Pose &odometry);
    void take_scan();
    std::vector<Point> path_to(const Point &goal) const;

    // What each state of the mission does at a step
    static const std::map<Mission, Handler> &handlers();

    AppConfig config_;
    LidarMount mount_;
    OccupancyGrid grid_;
    DiffDriveEKF ekf_;
    ProbabilityGrid map_;
    std::shared_ptr<IMUSensor> imu_;
    std::shared_ptr<LidarSensor> lidar_;

    Mission state_{Mission::PLAN};
    uint_t goal_{0};
    std::vector<Point> path_;
    uint_t next_{0};
    std::vector<GoalReached> reached_;

    // The prediction: the odometry and the time of the last step, and the gyroscope since
    std::optional<Pose> last_odometry_;
    real_t last_time_{0.0};
    real_t gyro_sum_{0.0};
    uint_t n_gyro_{0};
    real_t last_gyro_{0.0};
    uint_t n_scans_{0};
};

inline NavigationApp::NavigationApp(const AppConfig &config, const BoxWorld &world,
                                    const LidarMount &mount, const Pose &start)
    : config_(config), mount_(mount),
      grid_(world.occupancy_grid(config.plan_cell, config.clearance)),
      ekf_(ekf_map(world), {start.x, start.y, start.yaw}, {}), map_(empty_map(world, config))
{
}

inline void NavigationApp::setup(DiffDriveInterfaceBase &robot)
{
    imu_ = robot.sensors().get<IMUSensor>("IMU");
    lidar_ = robot.sensors().get<LidarSensor>("Lidar");
    if (!imu_ || !lidar_)
    {
        throw std::invalid_argument("NavigationApp: the robot needs an IMU and a Lidar");
    }
}

inline void NavigationApp::on_sensors(const std::vector<sensor_ptr> &read, real_t)
{
    for (const auto &sensor : read)
    {
        if (sensor == imu_)
        {
            last_gyro_ = imu_->angular_velocity()[2];
            gyro_sum_ += last_gyro_;
            ++n_gyro_;
        }
        else if (sensor == lidar_)
        {
            take_scan();
        }
    }
}

inline void NavigationApp::step(real_t t, DiffDriveInterfaceBase &robot)
{
    predict(t, robot.odometry());
    (this->*handlers().at(state_))(t, robot);
}

inline Pose NavigationApp::estimate() const
{
    const auto pose = ekf_.pose();
    return Pose{pose.x, pose.y, pose.yaw};
}

inline const std::map<NavigationApp::Mission, NavigationApp::Handler> &NavigationApp::handlers()
{
    static const std::map<Mission, Handler> table{{Mission::PLAN, &NavigationApp::plan},
                                                  {Mission::DRIVE, &NavigationApp::drive}};
    return table;
}

inline void NavigationApp::plan(real_t, DiffDriveInterfaceBase &robot)
{
    path_ = path_to(config_.goals[goal_]);
    next_ = 0;
    if (path_.empty())
    {
        state_ = Mission::FAILED;
        robot.stop();
        return;
    }
    state_ = Mission::DRIVE;
}

inline void NavigationApp::drive(real_t t, DiffDriveInterfaceBase &robot)
{
    const auto pose = ekf_.pose();
    const auto &goal = config_.goals[goal_];
    if (std::hypot(goal[0] - pose.x, goal[1] - pose.y) < config_.goal_tolerance)
    {
        reached_.push_back({goal_, t});
        ++goal_;
        state_ = goal_ == config_.goals.size() ? Mission::DONE : Mission::PLAN;
        robot.stop();
        return;
    }
    // Pure pursuit: aim at the first point of the path a lookahead away
    while (next_ + 1 < path_.size() &&
           std::hypot(path_[next_][0] - pose.x, path_[next_][1] - pose.y) < config_.lookahead)
    {
        ++next_;
    }
    const auto &target = path_[next_];
    const auto distance = std::hypot(target[0] - pose.x, target[1] - pose.y);
    const auto alpha = wrap_angle(std::atan2(target[1] - pose.y, target[0] - pose.x) - pose.yaw);
    if (std::abs(alpha) > config_.turn_in_place)
    {
        robot.set_velocity(0.0, alpha > 0.0 ? config_.turn_rate : -config_.turn_rate);
        return;
    }
    robot.set_velocity(config_.speed,
                       2.0 * config_.speed * std::sin(alpha) / std::max(distance, 0.1));
}

inline void NavigationApp::predict(real_t t, const Pose &odometry)
{
    if (!last_odometry_)
    {
        last_odometry_ = odometry;
        last_time_ = t;
        return;
    }
    const auto dt = t - last_time_;
    if (dt <= 0.0)
    {
        return;
    }
    // The distance the odometry drove since the last step, backwards if it moved against its
    // heading; the mean rate of the gyroscope's readings since, or the last if none came
    const auto dx = odometry.x - last_odometry_->x;
    const auto dy = odometry.y - last_odometry_->y;
    const auto backwards = std::cos(std::atan2(dy, dx) - last_odometry_->yaw) < 0.0;
    const auto distance = (backwards ? -1.0 : 1.0) * std::hypot(dx, dy);
    const auto gyro = n_gyro_ > 0 ? gyro_sum_ / static_cast<real_t>(n_gyro_) : last_gyro_;
    ekf_.predict(distance, gyro, dt);
    last_odometry_ = odometry;
    last_time_ = t;
    gyro_sum_ = 0.0;
    n_gyro_ = 0;
}

inline void NavigationApp::take_scan()
{
    const auto &ranges = lidar_->last_read_values();
    const auto bearings = lidar_->bearings();
    const auto &backend = *lidar_->lidar_backend();

    // Correct the pose with a few beams, spread around the scan
    const auto stride =
        std::max<uint_t>(1, ranges.size() / std::max<uint_t>(1, config_.n_range_beams));
    for (uint_t i = 0; i < ranges.size(); i += stride)
    {
        if (backend.is_valid(ranges[i]))
        {
            ekf_.update_range(
                {mount_.x, mount_.y, bearings[i], 0.0, 1, backend.min_range(), backend.max_range()},
                ranges[i]);
        }
    }

    // Fold the valid beams into the map, at the lidar's pose by the EKF
    std::vector<real_t> valid_bearings;
    std::vector<real_t> valid_ranges;
    for (uint_t i = 0; i < ranges.size(); ++i)
    {
        if (backend.is_valid(ranges[i]))
        {
            valid_bearings.push_back(bearings[i]);
            valid_ranges.push_back(ranges[i]);
        }
    }
    const auto pose = ekf_.pose();
    const auto c = std::cos(pose.yaw);
    const auto s = std::sin(pose.yaw);
    map_.integrate_scan(
        {pose.x + c * mount_.x - s * mount_.y, pose.y + s * mount_.x + c * mount_.y, pose.yaw},
        valid_bearings, valid_ranges, backend.max_range());
    ++n_scans_;
}

// A Theta* path from where the EKF says the robot is to the goal, cut into points PATH_STEP apart;
// empty if there is none
inline std::vector<Point> NavigationApp::path_to(const Point &goal) const
{
    const auto pose = ekf_.pose();
    const auto result = bitsim::planning::theta_star_grid(grid_, grid_.to_cell(pose.x, pose.y),
                                                          grid_.to_cell(goal[0], goal[1]));
    if (!result.found)
    {
        return {};
    }
    std::vector<Point> path{Point{pose.x, pose.y}};
    for (uint_t k = 1; k < result.path.size(); ++k)
    {
        const auto corner = grid_.to_world(result.path[k]);
        const auto a = path.back();
        const auto length = std::hypot(corner[0] - a[0], corner[1] - a[1]);
        const auto n = std::max<uint_t>(1, static_cast<uint_t>(std::ceil(length / PATH_STEP)));
        for (uint_t j = 1; j <= n; ++j)
        {
            const auto f = static_cast<real_t>(j) / static_cast<real_t>(n);
            path.push_back({a[0] + f * (corner[0] - a[0]), a[1] + f * (corner[1] - a[1])});
        }
    }
    path.back() = goal;
    return path;
}

} // namespace navigation_stack
#endif // BITSIM_EXAMPLES_NAVIGATION_STACK_APP_H
