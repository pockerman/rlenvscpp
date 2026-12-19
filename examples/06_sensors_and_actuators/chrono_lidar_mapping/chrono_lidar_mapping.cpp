// Mapping a warehouse with a lidar. The differential drive robot of bitsim, with a 2D lidar on top,
// drives a tour of the warehouse of the planning examples, built in Project Chrono. Every scan of
// the lidar, ten a second, is folded into two occupancy grids: one placed with where the robot
// really is, and one with where its wheel odometry thinks it is. The odometry counts the same
// encoder ticks as the robot's, but with the small calibration errors of a real robot: a wheel
// radius 1 % short and an axle 2 % long. The first map is as good as the lidar; the second shows
// what odometry drift does to a map, and why robots localise while they map (SLAM).
//
// The robot is driven by an application of bitsim's runtime: it follows a path planned with
// Theta* on the known warehouse, and receives the lidar's scans as the robot's sensor manager
// reads them. The maps are written as pictures.
//
// Usage: chrono_lidar_mapping [--render] [--time-limit s] [--frames dir]
//
// --render shows the warehouse in a window, in real time, with the tour and the lidar's last scan.

#include "bitsim/bitsim_config.h"
#include "bitsim/geometry/geom_point.h"

#ifdef BITSIM_CHRONO

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/diff_drive_odometry.h"
#include "bitsim/planning/box_world.h"
#include "bitsim/planning/grid_search.h"
#include "bitsim/planning/occupancy_grid.h"
#include "bitsim/planning/probability_grid.h"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/runtime/clock.h"
#include "bitsim/runtime/robot_app.h"
#include "bitsim/runtime/runner.h"
#include "bitsim/sensors/lidar_sensor.h"

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>

#ifdef BITSIM_IRRLICHT
#include "bitsim/utils/render/irrlicht_scene.h"
#include "bitsim/utils/render/irrlicht_utils.h"

#include <chrono_irrlicht/ChVisualSystemIrrlicht.h>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace chrono_lidar_mapping
{

using bitsim::int_t;
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::planning::BoxWorld;
using bitsim::planning::GridCell;
using bitsim::planning::OccupancyGrid;
using bitsim::planning::ProbabilityGrid;
using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;
using Pose = bitsim::runtime::DiffDriveInterfaceBase::Pose;
using Point = bitsim::geometry::GeomPoint<2>;

const real_t PI = bitsim::consts::maths::PI;

const real_t STEP_SIZE = 0.002;     // Chrono's step [s]
const real_t CONTROL_PERIOD = 0.05; // how often the application drives [s]
const real_t SPEED = 0.35;          // forward speed on the path [m/s]
const real_t LOOKAHEAD = 0.35;      // pure pursuit's lookahead [m]
const real_t TURN_IN_PLACE = 0.9;   // turn on the spot when the path is this far off [rad]
const real_t TURN_RATE = 1.2;       // and turn at this rate [rad/s]
const real_t CLEARANCE = 0.33;      // the path keeps the axle this far from obstacles [m]
const real_t PLAN_CELL = 0.1;       // the cells of the planning grid [m]

const real_t WALL_HEIGHT = 0.6; // [m]
const real_t WALL_THICKNESS = 0.2;

const real_t MAP_CELL = 0.05;  // the cells of the maps [m]
const real_t MAP_MARGIN = 0.4; // the maps reach this far past the walls [m]

// The calibration errors of the odometry: what it takes the wheel radius and the axle length for,
// relative to the true ones
const real_t WHEEL_RADIUS_ERROR = 0.99;
const real_t AXLE_LENGTH_ERROR = 1.02;

struct Options
{
    real_t time_limit{std::numeric_limits<real_t>::infinity()};
    std::string frames_dir;
    bool render{false};
};

// The warehouse in Chrono: a floor, the four outer walls, the shelves and the inner wall
void build_warehouse(chrono::ChSystemNSC &system, const BoxWorld &world)
{
    auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    material->SetFriction(0.8f);

    chrono::ChColor colour(0.85f, 0.85f, 0.8f);
    auto add_box = [&](real_t x0, real_t y0, real_t x1, real_t y1, real_t z0, real_t z1)
    {
        auto box = chrono_types::make_shared<chrono::ChBodyEasyBox>(x1 - x0, y1 - y0, z1 - z0,
                                                                    1000.0, true, true, material);
        box->SetPos(chrono::ChVector3d((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0));
        box->SetFixed(true);
        box->GetVisualShape(0)->SetColor(colour);
        system.Add(box);
    };

    const real_t w = world.width();
    const real_t h = world.height();
    const real_t t = WALL_THICKNESS;
    add_box(-1.0, -1.0, w + 1.0, h + 1.0, -0.1, 0.0); // the floor
    colour = chrono::ChColor(0.55f, 0.55f, 0.6f);     // the walls
    add_box(-t, -t, w + t, 0.0, 0.0, WALL_HEIGHT);
    add_box(-t, h, w + t, h + t, 0.0, WALL_HEIGHT);
    add_box(-t, 0.0, 0.0, h, 0.0, WALL_HEIGHT);
    add_box(w, 0.0, w + t, h, 0.0, WALL_HEIGHT);
    colour = chrono::ChColor(0.9f, 0.55f, 0.2f); // the shelves and the inner wall
    for (const auto &b : world.obstacles())
    {
        add_box(b.x0, b.y0, b.x1, b.y1, 0.0, WALL_HEIGHT);
    }
}

// A tour of the warehouse: Theta* paths between places from which the lidar sees every shelf,
// cut into points 5 cm apart for the path follower
std::vector<Point> plan_tour(const BoxWorld &world)
{
    const std::vector<Point> places{{0.6, 0.6}, {2.75, 4.4}, {2.75, 0.6}, {3.0, 3.4},
                                    {4.3, 3.4}, {7.4, 4.4},  {7.4, 0.6},  {4.3, 0.8}};
    const OccupancyGrid grid = world.occupancy_grid(PLAN_CELL, CLEARANCE);

    std::vector<Point> corners;
    for (uint_t i = 0; i + 1 < places.size(); ++i)
    {
        const auto from = grid.to_cell(places[i][0], places[i][1]);
        const auto to = grid.to_cell(places[i + 1][0], places[i + 1][1]);
        const auto result = bitsim::planning::theta_star_grid(grid, from, to);
        if (!result.found)
        {
            throw std::runtime_error("No path between the places of the tour " + std::to_string(i) +
                                     " and " + std::to_string(i + 1));
        }
        for (uint_t k = corners.empty() ? 0 : 1; k < result.path.size(); ++k)
        {
            corners.push_back(grid.to_world(result.path[k]));
        }
    }

    std::vector<Point> route{corners.front()};
    for (uint_t i = 1; i < corners.size(); ++i)
    {
        const Point &a = corners[i - 1];
        const Point &b = corners[i];
        const real_t length = std::hypot(b[0] - a[0], b[1] - a[1]);
        const uint_t n = std::max<uint_t>(1, static_cast<uint_t>(std::ceil(length / 0.05)));
        for (uint_t k = 1; k <= n; ++k)
        {
            const real_t s = static_cast<real_t>(k) / n;
            route.push_back({a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])});
        }
    }
    return route;
}

real_t wrap(real_t angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

// The pose of a point mounted at (dx, dy) on a robot at pose
Pose mounted(const Pose &pose, const Point &offset)
{
    const real_t c = std::cos(pose.yaw);
    const real_t s = std::sin(pose.yaw);
    return {pose.x + c * offset[0] - s * offset[1], pose.y + s * offset[0] + c * offset[1],
            pose.yaw};
}

///
/// Follows the tour with pure pursuit, steered by where the robot really is, and folds every
/// lidar scan into two maps: one at the robot's true pose, one at the pose its odometry gives
///
class MappingApp : public bitsim::runtime::DiffDriveApp
{
  public:
    MappingApp(std::vector<Point> route, std::function<Pose()> true_pose,
               std::function<Pose()> odometry_pose,
               std::shared_ptr<bitsim::sensors::LidarSensor> lidar, const Point &lidar_offset,
               ProbabilityGrid &truth_map, ProbabilityGrid &odometry_map)
        : route_(std::move(route)), true_pose_(std::move(true_pose)),
          odometry_pose_(std::move(odometry_pose)), lidar_(std::move(lidar)),
          lidar_offset_(lidar_offset), truth_map_(truth_map), odometry_map_(odometry_map)
    {
    }

    real_t control_period() const override { return CONTROL_PERIOD; }

    // The sensor manager reads the lidar ten times a second; fold the scan in at the step that
    // comes at the same time, with the poses of that moment
    void on_sensors(const std::vector<sensor_ptr> &read, real_t) override
    {
        for (const auto &sensor : read)
        {
            if (sensor == lidar_)
            {
                pending_scan_ = true;
            }
        }
    }

    void step(real_t, bitsim::runtime::DiffDriveInterfaceBase &io) override
    {
        const Pose truth = true_pose_();
        const Pose odometry = odometry_pose_();
        if (pending_scan_)
        {
            fold_scan(truth, odometry);
            pending_scan_ = false;
        }
        truth_path_.push_back({truth.x, truth.y});
        odometry_path_.push_back({odometry.x, odometry.y});

        // Pure pursuit: aim at the first point of the route a lookahead away
        while (next_ + 1 < route_.size() &&
               std::hypot(route_[next_][0] - truth.x, route_[next_][1] - truth.y) < LOOKAHEAD)
        {
            ++next_;
        }
        const Point &target = route_[next_];
        const real_t distance = std::hypot(target[0] - truth.x, target[1] - truth.y);
        if (next_ + 1 == route_.size() && distance < 0.1)
        {
            finished_ = true;
            io.stop();
            return;
        }
        const real_t alpha = wrap(std::atan2(target[1] - truth.y, target[0] - truth.x) - truth.yaw);
        if (std::abs(alpha) > TURN_IN_PLACE)
        {
            io.set_velocity(0.0, alpha > 0.0 ? TURN_RATE : -TURN_RATE);
        }
        else
        {
            io.set_velocity(SPEED, 2.0 * SPEED * std::sin(alpha) / std::max(distance, 0.1));
        }
    }

    bool done() const override { return finished_; }

    uint_t n_scans() const noexcept { return n_scans_; }
    const std::vector<Point> &truth_path() const noexcept { return truth_path_; }
    const std::vector<Point> &odometry_path() const noexcept { return odometry_path_; }

  private:
    // Fold the valid beams of the last scan into both maps, each at its pose of the lidar
    void fold_scan(const Pose &truth, const Pose &odometry)
    {
        const auto &ranges = lidar_->last_read_values();
        const auto all_bearings = lidar_->bearings();
        const auto &backend = *lidar_->lidar_backend();
        std::vector<real_t> bearings;
        std::vector<real_t> valid;
        for (uint_t i = 0; i < ranges.size(); ++i)
        {
            if (backend.is_valid(ranges[i]))
            {
                bearings.push_back(all_bearings[i]);
                valid.push_back(ranges[i]);
            }
        }
        for (auto [map, robot] :
             {std::pair{&truth_map_, truth}, std::pair{&odometry_map_, odometry}})
        {
            const Pose sensor = mounted(robot, lidar_offset_);
            map->integrate_scan({sensor.x, sensor.y, sensor.yaw}, bearings, valid,
                                backend.max_range());
        }
        ++n_scans_;
    }

    std::vector<Point> route_;
    std::function<Pose()> true_pose_;
    std::function<Pose()> odometry_pose_;
    std::shared_ptr<bitsim::sensors::LidarSensor> lidar_;
    Point lidar_offset_;
    ProbabilityGrid &truth_map_;
    ProbabilityGrid &odometry_map_;

    uint_t next_{0};
    bool pending_scan_{false};
    bool finished_{false};
    uint_t n_scans_{0};
    std::vector<Point> truth_path_;
    std::vector<Point> odometry_path_;
};

// The map as a picture, north up: black occupied, white free, grey never seen, and a path in red
void write_map(const std::filesystem::path &filename, const ProbabilityGrid &map,
               const std::vector<Point> &path)
{
    const uint_t w = map.n_cols();
    const uint_t h = map.n_rows();
    std::vector<std::array<unsigned char, 3>> pixels(w * h);
    for (uint_t row = 0; row < h; ++row)
    {
        for (uint_t col = 0; col < w; ++col)
        {
            const GridCell c{static_cast<int_t>(col), static_cast<int_t>(row)};
            const auto grey = static_cast<unsigned char>(
                map.is_known(c) ? std::lround(255.0 * (1.0 - map.probability(c))) : 160);
            pixels[(h - 1 - row) * w + col] = {grey, grey, grey};
        }
    }
    for (const auto &p : path)
    {
        const auto c = map.to_cell(p[0], p[1]);
        if (map.in_bounds(c))
        {
            pixels[(h - 1 - c.row) * w + c.col] = {220, 30, 30};
        }
    }
    std::ofstream out(filename, std::ios::binary);
    out << "P6\n" << w << " " << h << "\n255\n";
    for (const auto &p : pixels)
    {
        out.write(reinterpret_cast<const char *>(p.data()), 3);
    }
}

// How well a map matches the true warehouse: of the cells it believes occupied, how many are
// within a cell of a true obstacle or wall; and how many truly occupied cells it believes free
struct Score
{
    uint_t n_occupied{0};
    uint_t n_occupied_right{0};
    uint_t n_free{0};
    uint_t n_free_wrong{0};
};

Score score(const ProbabilityGrid &map, const BoxWorld &world)
{
    auto occupied = [&](real_t x, real_t y)
    {
        if (x < 0.0 || y < 0.0 || x > world.width() || y > world.height())
        {
            return true;
        }
        for (const auto &b : world.obstacles())
        {
            if (x >= b.x0 && x <= b.x1 && y >= b.y0 && y <= b.y1)
            {
                return true;
            }
        }
        return false;
    };

    Score s;
    for (uint_t row = 0; row < map.n_rows(); ++row)
    {
        for (uint_t col = 0; col < map.n_cols(); ++col)
        {
            const GridCell c{static_cast<int_t>(col), static_cast<int_t>(row)};
            if (!map.is_known(c))
            {
                continue;
            }
            const auto p = map.to_world(c);
            const real_t q = map.probability(c);
            if (q >= 0.65)
            {
                ++s.n_occupied;
                bool near = false;
                for (int dr = -1; dr <= 1 && !near; ++dr)
                {
                    for (int dc = -1; dc <= 1 && !near; ++dc)
                    {
                        near = occupied(p[0] + dc * MAP_CELL, p[1] + dr * MAP_CELL);
                    }
                }
                s.n_occupied_right += near ? 1 : 0;
            }
            else if (q <= 0.35)
            {
                ++s.n_free;
                s.n_free_wrong += occupied(p[0], p[1]) ? 1 : 0;
            }
        }
    }
    return s;
}

#ifdef BITSIM_IRRLICHT
// The warehouse in a window: the tour on the floor, and a ray to every second beam of the lidar's
// last scan that struck something
class Window
{
  public:
    Window(chrono::ChSystemNSC &system, const std::vector<Point> &route) : route_(route)
    {
        vis_.AttachSystem(&system);
        vis_.SetWindowSize(1280, 800);
        vis_.SetWindowTitle("bitsim: mapping a warehouse with a lidar");
        vis_.SetCameraVertical(chrono::CameraVerticalDir::Z);
        vis_.Initialize();
        vis_.AddCamera({4.0, -2.6, 6.2}, {4.0, 2.2, 0.0});
        // A soft light: the typical lights wash the colours out
        vis_.AddLightDirectional(60.0, 60.0, chrono::ChColor(0.45f, 0.45f, 0.45f),
                                 chrono::ChColor(0.05f, 0.05f, 0.05f),
                                 chrono::ChColor(0.55f, 0.55f, 0.55f));
    }

    // Returns false once the window is closed
    bool show(real_t t, const CHRONO_DiffDriveRobot &robot,
              const bitsim::sensors::LidarSensor &lidar, uint_t n_scans)
    {
        if (!vis_.Run())
        {
            return false;
        }
        vis_.BeginScene();
        vis_.Render();

        for (uint_t i = 1; i < route_.size(); ++i)
        {
            bitsim::utils::render::irr_draw_line(
                vis_, chrono::ChVector3d(route_[i - 1][0], route_[i - 1][1], 0.01),
                chrono::ChVector3d(route_[i][0], route_[i][1], 0.01),
                chrono::ChColor(0.8f, 0.1f, 0.1f));
        }

        const auto &backend = *lidar.lidar_backend();
        const auto &ranges = lidar.last_read_values();
        const auto &frame = robot.get_chassis()->GetFrameRefToAbs();
        const auto &p = backend.position();
        const auto start = frame.TransformPointLocalToParent(chrono::ChVector3d(p[0], p[1], p[2]));
        for (uint_t i = 0; i < ranges.size(); i += 2)
        {
            if (!backend.is_valid(ranges[i]) || ranges[i] >= backend.max_range())
            {
                continue;
            }
            const real_t a = backend.angle(i);
            const auto dir = frame.TransformDirectionLocalToParent(
                chrono::ChVector3d(std::cos(a), std::sin(a), 0.0));
            bitsim::utils::render::irr_draw_line(vis_, start, start + dir * ranges[i],
                                                 chrono::ChColor(0.1f, 0.75f, 0.2f), 1.0);
        }

        std::ostringstream text;
        text << std::fixed << std::setprecision(1) << "t " << t << " s    scans " << n_scans;
        bitsim::utils::render::draw_status_bar(vis_, text.str());
        vis_.EndScene();
        return true;
    }

  private:
    const std::vector<Point> &route_;
    chrono::irrlicht::ChVisualSystemIrrlicht vis_;
};
#endif

int run(const Options &options)
{
    const BoxWorld world = BoxWorld::warehouse();
    const auto route = plan_tour(world);

    chrono::ChSystemNSC system;
    system.SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, -bitsim::consts::maths::G));
    system.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
    system.SetSolverType(chrono::ChSolver::Type::BARZILAIBORWEIN);
    system.GetSolver()->AsIterative()->SetMaxIterations(40);
    // Build the world before the first step: the collision system takes in the bodies then
    build_warehouse(system, world);

    CHRONO_DiffDriveRobot robot;
    robot.load(
        std::filesystem::path(bitsim::consts::ROBOTS_DIR + "/bitsim_diff_drive_robot_lidar.json"));
    const real_t yaw0 = std::atan2(route[10][1] - route[0][1], route[10][0] - route[0][0]);
    robot.set_world_pose(route[0][0], route[0][1], yaw0);
    robot.add_to_sys(system);

    // Only the lidar is read: the robot has no floor picture for its line sensor and camera
    auto lidar = robot.get_lidar();
    for (const auto &sensor : robot.get_sensor_manager())
    {
        if (sensor != lidar)
        {
            sensor->disable();
        }
    }

    auto true_pose = [&robot]()
    {
        const auto axle = robot.axle_center();
        const auto x_axis = robot.get_chassis()->GetRot().GetAxisX();
        return Pose{axle.x(), axle.y(), std::atan2(x_axis.y(), x_axis.x())};
    };

    // Where the lidar sits relative to the axle centre, in the robot's frame
    const auto &mount = lidar->lidar_backend()->position();
    const auto lidar_world = robot.get_chassis()->GetFrameRefToAbs().TransformPointLocalToParent(
        chrono::ChVector3d(mount[0], mount[1], mount[2]));
    const Pose start = true_pose();
    const real_t dx = lidar_world.x() - start.x;
    const real_t dy = lidar_world.y() - start.y;
    const Point lidar_offset{std::cos(start.yaw) * dx + std::sin(start.yaw) * dy,
                             -std::sin(start.yaw) * dx + std::cos(start.yaw) * dy};

    const auto n_cols = static_cast<uint_t>(std::ceil((world.width() + 2 * MAP_MARGIN) / MAP_CELL));
    const auto n_rows =
        static_cast<uint_t>(std::ceil((world.height() + 2 * MAP_MARGIN) / MAP_CELL));
    ProbabilityGrid truth_map(n_cols, n_rows, MAP_CELL, -MAP_MARGIN, -MAP_MARGIN);
    ProbabilityGrid odometry_map(n_cols, n_rows, MAP_CELL, -MAP_MARGIN, -MAP_MARGIN);

    // Odometry from the wheel encoders, as the robot's own, but miscalibrated
    const auto &data = robot.get_data();
    bitsim::estimation::DiffDriveOdometry odometry(data.wheel_radius * WHEEL_RADIUS_ERROR,
                                                   data.axle_length * AXLE_LENGTH_ERROR);
    odometry.reset({start.x, start.y, start.yaw},
                   robot.get_motor(CHRONO_DiffDriveRobot::LEFT)->encoder_angle(),
                   robot.get_motor(CHRONO_DiffDriveRobot::RIGHT)->encoder_angle());
    auto odometry_pose = [&]()
    {
        odometry.update(robot.get_motor(CHRONO_DiffDriveRobot::LEFT)->encoder_angle(),
                        robot.get_motor(CHRONO_DiffDriveRobot::RIGHT)->encoder_angle());
        const auto p = odometry.pose();
        return Pose{p.x, p.y, p.yaw};
    };

    MappingApp app(route, true_pose, odometry_pose, lidar, lidar_offset, truth_map, odometry_map);

    bitsim::runtime::SimulationClock clock(
        STEP_SIZE,
        [&](real_t dt)
        {
            robot.update(dt);
            system.DoStepDynamics(dt);
        },
        options.render ? 1.0 : 0.0);
    bitsim::runtime::DiffDriveRunner runner(clock, robot);

#ifdef BITSIM_IRRLICHT
    // The visual system takes in the shapes of the bodies when it starts: all are there by now
    std::optional<Window> window;
    if (options.render)
    {
        window.emplace(system, route);
        runner.add_observer([&](real_t t, bitsim::runtime::DiffDriveInterfaceBase &)
                            { return window->show(t, robot, *lidar, app.n_scans()); });
    }
#endif

    real_t next_frame = 0.0;
    uint_t n_frames = 0;
    if (!options.frames_dir.empty())
    {
        std::filesystem::create_directories(options.frames_dir);
        runner.add_observer(
            [&](real_t t, bitsim::runtime::DiffDriveInterfaceBase &)
            {
                if (t + 1.0e-9 >= next_frame)
                {
                    std::ostringstream name;
                    name << "frame_" << std::setw(4) << std::setfill('0') << n_frames++ << ".ppm";
                    write_map(std::filesystem::path(options.frames_dir) / name.str(), truth_map,
                              app.truth_path());
                    next_frame += 1.0;
                }
                return true;
            });
    }

    std::cout << "Lidar: " << lidar->n_beams() << " beams, " << lidar->update_rate()
              << " scans a second, " << lidar->lidar_backend()->min_range() << " to "
              << lidar->lidar_backend()->max_range() << " m, mounted " << lidar_offset[0]
              << " m ahead of the axle\n"
              << "Tour: " << route.size() << " points\n";

    bitsim::runtime::DiffDriveRunner::Options run_options;
    run_options.duration = options.time_limit;
    const auto stats = runner.run(app, run_options);

    const Pose end = true_pose();
    const auto last = odometry.pose();
    std::cout << std::fixed << std::setprecision(2) << "\nDrove for " << stats.end_time
              << " s and took " << app.n_scans() << " scans"
              << (app.done() ? ", the whole tour" : ", stopped before the end of the tour")
              << "\nOdometry error at the end: " << std::hypot(last.x - end.x, last.y - end.y)
              << " m, " << std::abs(wrap(last.yaw - end.yaw)) * 180.0 / PI << " deg\n\n";

    std::cout
        << "Map            occupied cells   of them on an obstacle   free cells   of them on an "
           "obstacle\n";
    for (const auto &[name, map] :
         {std::pair{"true pose", &truth_map}, std::pair{"odometry ", &odometry_map}})
    {
        const auto s = score(*map, world);
        std::cout << name << "      " << std::setw(14) << s.n_occupied << std::setw(18)
                  << s.n_occupied_right << " (" << std::setw(5)
                  << 100.0 * s.n_occupied_right / std::max<uint_t>(1, s.n_occupied) << " %)"
                  << std::setw(13) << s.n_free << std::setw(12) << s.n_free_wrong << "\n";
    }

    write_map("chrono_lidar_mapping_truth.ppm", truth_map, app.truth_path());
    write_map("chrono_lidar_mapping_odometry.ppm", odometry_map, app.odometry_path());
    std::cout << "\nWrote chrono_lidar_mapping_truth.ppm and chrono_lidar_mapping_odometry.ppm";
    if (n_frames > 0)
    {
        std::cout << ", and " << n_frames << " frames in " << options.frames_dir;
    }
    std::cout << std::endl;
    return 0;
}

} // namespace chrono_lidar_mapping

int main(int argc, char **argv)
{
    using namespace chrono_lidar_mapping;
    Options options;
    try
    {
        for (int i = 1; i < argc; ++i)
        {
            const std::string arg = argv[i];
            auto value = [&]() -> std::string
            {
                if (i + 1 >= argc)
                {
                    throw std::invalid_argument(arg + " needs a value");
                }
                return argv[++i];
            };
            if (arg == "--render")
            {
#ifdef BITSIM_IRRLICHT
                options.render = true;
#else
                throw std::invalid_argument("--render needs bitsim built with Irrlicht");
#endif
            }
            else if (arg == "--time-limit")
            {
                options.time_limit = std::stod(value());
            }
            else if (arg == "--frames")
            {
                options.frames_dir = value();
            }
            else
            {
                throw std::invalid_argument("unknown argument " + arg);
            }
        }
        return run(options);
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error: " << e.what() << "\n\nUsage: " << argv[0]
                  << " [--render] [--time-limit s] [--frames dir]" << std::endl;
        return 1;
    }
}

#else

#include <iostream>

int main()
{
    std::cerr << "This example needs bitsim built with ENABLE_CHRONO=ON" << std::endl;
    return 1;
}

#endif
