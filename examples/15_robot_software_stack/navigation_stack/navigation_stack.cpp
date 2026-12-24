// A navigation stack on the robot's computer, and what the computer does to it.
//
// The differential drive robot of bitsim, with a lidar, drives a mission across the warehouse of
// the planning examples, built in Project Chrono: four goals in turn. Its application localises
// with an EKF, maps with the lidar, plans with Theta* and follows the path with pure pursuit. It is
// a DiffDriveApp, written as for a Runner, and runs on the stack unchanged, as tasks:
// DiffDriveAppTasks gives it a task for the lidar's scans, one for the IMU's samples and one for
// its step, and drivers of their own read the sensors, the odometry and the motors, over topics.
//
// The same mission runs four times, each from its own stack file:
//
// 1. On the ideal computer: nothing takes time.
// 2. On one core, with times: the application in one thread, a scan taking 12 ms.
// 3. As 2, with a scan taking 60 ms: longer than the step's period.
// 4. As 3, with each of the application's tasks in a thread of its own, the step's above the
//    scan's.
//
// The four runs are independent simulations, each with its own Chrono system, and run at once,
// with parallel_map. Each prints its summary; then a table compares them: the mission, how far
// the EKF was from the truth, how late the steps started, the latency from the odometry to the
// command, and how good the map is.
//
// Every parameter is in navigation_stack.json and the four stack files it names: change them and
// run again.
//
// Usage: navigation_stack [--config <file>] [--time-limit <s>]

#include "navigation_stack_app.h"
#include "navigation_stack_config.h"

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/runtime/chrono_diff_drive_plant.h"
#include "bitsim/runtime/diff_drive_app_tasks.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/systems/chrono_solvers.h"
#include "bitsim/systems/chrono_system.h"
#include "bitsim/utils/concurrency/parallel.h"
#include "bitsim/worlds/box_world.h"
#include "bitsim/worlds/chrono_box_world.h"
#include "bitsim/worlds/chrono_ground.h"

#include <chrono/physics/ChSystemNSC.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;
using bitsim::runtime::CHRONO_DiffDrivePlant;
using bitsim::runtime::DiffDriveAppTasks;
using bitsim::runtime::StackContext;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::StackSimulationOptions;
using navigation_stack::AppConfig;
using navigation_stack::BoxWorld;
using navigation_stack::ExampleConfig;
using navigation_stack::LidarMount;
using navigation_stack::NavigationApp;
using navigation_stack::Pose;
using navigation_stack::ProbabilityGrid;
using navigation_stack::RunConfig;

const auto CONFIG_FILE = std::string("navigation_stack.json");
const auto ROBOT_FILE = std::string("bitsim_diff_drive_robot_lidar.json");
const auto APP = std::string("navigation");
const auto STEP_TASK = std::string("app_step");
const auto CHAIN = std::string("odom_to_cmd");
// A cell of the map is taken for occupied from this probability on
const auto OCCUPIED = 0.65;

// The warehouse in Chrono, with the robot at its start
struct World
{
    World(const BoxWorld &warehouse, const AppConfig &app);

    // Where the robot really is: the centre of its axle, and its heading
    Pose truth() const;
    // Where its lidar sits, relative to the centre of the axle
    LidarMount lidar_mount() const;

    chrono::ChSystemNSC system;
    std::shared_ptr<CHRONO_DiffDriveRobot> robot{std::make_shared<CHRONO_DiffDriveRobot>()};
};

World::World(const BoxWorld &warehouse, const AppConfig &app)
{
    bitsim::systems::setup_chrono_system(system);
    bitsim::systems::setup_chrono_solver(system);
    // Build the world before the first step: the collision system takes in the bodies then
    bitsim::worlds::ChronoGroundConfig ground;
    ground.size_x = warehouse.width() + 2.0;
    ground.size_y = warehouse.height() + 2.0;
    ground.centre_x = 0.5 * warehouse.width();
    ground.centre_y = 0.5 * warehouse.height();
    bitsim::worlds::add_chrono_ground(system, ground);
    bitsim::worlds::add_chrono_box_world(system, warehouse);

    robot->load(std::filesystem::path(bitsim::consts::ROBOTS_DIR) / ROBOT_FILE);
    robot->set_world_pose(app.start[0], app.start[1], app.start_yaw);
    robot->add_to_sys(system);
}

Pose World::truth() const
{
    const auto axle = robot->axle_center();
    return Pose{axle.x(), axle.y(), robot->heading()};
}

LidarMount World::lidar_mount() const
{
    const auto &mount = robot->get_lidar()->lidar_backend()->position();
    const auto lidar = robot->get_chassis()->GetFrameRefToAbs().TransformPointLocalToParent(
        chrono::ChVector3d(mount[0], mount[1], mount[2]));
    const auto pose = truth();
    const auto dx = lidar.x() - pose.x;
    const auto dy = lidar.y() - pose.y;
    return {std::cos(pose.yaw) * dx + std::sin(pose.yaw) * dy,
            -std::sin(pose.yaw) * dx + std::cos(pose.yaw) * dy};
}

// How far the EKF was from the truth, sampled through a run [m]
struct LocalisationError
{
    void add(const Pose &estimate, const Pose &truth);
    real_t mean() const;

    std::vector<real_t> errors;
};

void LocalisationError::add(const Pose &estimate, const Pose &truth)
{
    errors.push_back(std::hypot(estimate.x - truth.x, estimate.y - truth.y));
}

real_t LocalisationError::mean() const
{
    return errors.empty() ? 0.0
                          : std::accumulate(errors.begin(), errors.end(), 0.0) /
                                static_cast<real_t>(errors.size());
}

// Of the cells the map believes occupied, the share within a cell and a half of a true wall or
// shelf
real_t map_right(const ProbabilityGrid &map, const BoxWorld &warehouse, real_t cell)
{
    uint_t n_occupied = 0;
    uint_t n_right = 0;
    for (uint_t row = 0; row < map.n_rows(); ++row)
    {
        for (uint_t col = 0; col < map.n_cols(); ++col)
        {
            const bitsim::planning::GridCell c{static_cast<bitsim::int_t>(col),
                                               static_cast<bitsim::int_t>(row)};
            if (!map.is_known(c) || map.probability(c) < OCCUPIED)
            {
                continue;
            }
            const auto p = map.to_world(c);
            ++n_occupied;
            n_right += warehouse.is_free(BoxWorld::Point{p[0], p[1]}, 1.5 * cell) ? 0 : 1;
        }
    }
    return n_occupied == 0 ? 0.0 : static_cast<real_t>(n_right) / static_cast<real_t>(n_occupied);
}

// What a run gives
struct RunResult
{
    std::string title;
    StackReport report;
    std::vector<navigation_stack::GoalReached> goals_reached;
    bool failed;
    real_t end_time;
    LocalisationError error;
    real_t map_right;
    uint_t n_scans;
};

RunResult run(const ExampleConfig &config, const RunConfig &run, const BoxWorld &warehouse)
{
    World world(warehouse, config.app);
    auto app =
        std::make_shared<NavigationApp>(config.app, warehouse, world.lidar_mount(), world.truth());
    auto tasks = std::make_shared<DiffDriveAppTasks>(app, world.robot);

    StackContext context;
    context.robot = world.robot;
    context.plant = std::make_shared<CHRONO_DiffDrivePlant>(world.system, world.robot);
    context.apps[APP] = tasks;
    auto sim =
        StackSimulation::from_file(run.stack, context, StackSimulationOptions{config.seed, false});

    LocalisationError error;
    while (!tasks->done() && sim.now() < config.time_limit)
    {
        sim.run_until(std::min(sim.now() + config.sample_step, config.time_limit));
        error.add(app->estimate(), world.truth());
    }
    return {run.title,
            sim.report(),
            app->goals_reached(),
            app->failed(),
            sim.now(),
            error,
            map_right(app->map(), warehouse, config.app.map_cell),
            app->n_scans()};
}

std::string mission(const RunResult &result, uint_t n_goals)
{
    std::ostringstream text;
    text << result.goals_reached.size() << " of " << n_goals;
    if (result.failed)
    {
        text << ", failed";
    }
    return text.str();
}

real_t mean_of(const std::vector<real_t> &values)
{
    return values.empty() ? 0.0
                          : std::accumulate(values.begin(), values.end(), 0.0) /
                                static_cast<real_t>(values.size());
}

std::string comparison(const ExampleConfig &config, const std::vector<RunResult> &results)
{
    std::ostringstream table;
    table << "run  goals    time [s]   EKF error [cm]     step start delay [ms]   "
             "odometry to command [ms]   map right [%]\n"
          << "                         mean      max      mean      max           mean      max\n";
    for (uint_t i = 0; i < results.size(); ++i)
    {
        const auto &result = results[i];
        const auto &step = result.report.task(STEP_TASK);
        const auto &chain = result.report.chain(CHAIN);
        const auto max_error =
            result.error.errors.empty()
                ? 0.0
                : *std::max_element(result.error.errors.begin(), result.error.errors.end());
        table << std::fixed << std::setw(3) << i + 1 << "  " << std::left << std::setw(8)
              << mission(result, config.app.goals.size()) << std::right << std::setprecision(1)
              << std::setw(9) << result.end_time << std::setprecision(2) << std::setw(10)
              << 100.0 * result.error.mean() << std::setw(9) << 100.0 * max_error << std::setw(10)
              << 1000.0 * mean_of(step.start_delays) << std::setw(9)
              << 1000.0 * step.max_start_delay() << std::setw(15) << 1000.0 * chain.mean_latency()
              << std::setw(9) << 1000.0 * chain.max_latency() << std::setprecision(1)
              << std::setw(14) << 100.0 * result.map_right << '\n';
    }
    return table.str();
}

void show(uint_t number, const RunResult &result)
{
    std::cout << number << ". " << result.title << "\n\n" << result.report.summary() << '\n';
    std::cout << std::fixed << std::setprecision(2);
    for (const auto &reached : result.goals_reached)
    {
        std::cout << "  goal " << reached.goal + 1 << " reached at " << reached.time << " s\n";
    }
    std::cout << "  " << result.n_scans << " scans taken\n\n";
}

struct Options
{
    std::filesystem::path config{CONFIG_FILE};
    std::optional<real_t> time_limit;
};

// The options, or none if they are not right
std::optional<Options> read_options(int argc, char **argv)
{
    Options options;
    for (int i = 1; i < argc; i += 2)
    {
        const auto arg = std::string(argv[i]);
        if (i + 1 >= argc)
        {
            return std::nullopt;
        }
        if (arg == "--config")
        {
            options.config = argv[i + 1];
        }
        else if (arg == "--time-limit")
        {
            options.time_limit = std::stod(argv[i + 1]);
        }
        else
        {
            return std::nullopt;
        }
    }
    return options;
}

// Run the mission on every stack at once, and show what each gave
void run_all(const Options &options)
{
    auto config = ExampleConfig::read_from_file(options.config);
    if (options.time_limit)
    {
        config.time_limit = *options.time_limit;
    }
    const auto warehouse = BoxWorld::warehouse();

    const auto start = std::chrono::steady_clock::now();
    const auto results = bitsim::utils::concurrency::parallel_map(
        config.runs.size(), [&](uint_t i) { return run(config, config.runs[i], warehouse); });
    const auto wall =
        std::chrono::duration<real_t>(std::chrono::steady_clock::now() - start).count();

    for (uint_t i = 0; i < results.size(); ++i)
    {
        show(i + 1, results[i]);
    }
    std::cout << comparison(config, results) << '\n'
              << std::fixed << std::setprecision(0) << "The " << results.size() << " runs took "
              << wall << " s of wall time, at once\n";
}

} // namespace

int main(int argc, char **argv)
{
    const auto options = read_options(argc, argv);
    if (!options)
    {
        std::cerr << "Usage: navigation_stack [--config <file>] [--time-limit <s>]" << std::endl;
        return 1;
    }
    try
    {
        run_all(*options);
    }
    catch (const std::exception &error)
    {
        std::cerr << "navigation_stack: " << error.what() << std::endl;
        return 1;
    }
    return 0;
}

#else

#include <iostream>

int main()
{
    std::cerr << "This example needs bitsim built with ENABLE_CHRONO=ON" << std::endl;
    return 1;
}

#endif
