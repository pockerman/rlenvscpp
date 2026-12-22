// What a loaded core does to the robot's stack, and to the robot.
//
// The stack of processes_and_messages drives the Chrono robot round a square of 1 m sides, in one
// process on core0, which it loads to 36.5 %. Here a mapper shares the core: a task that computes
// for a long time every 50 ms, as a mapping or a vision task would. Five runs:
//
// 1. The stack alone.
// 2. A mapper of 50 % above the controller in priority.
// 3. The same mapper below the controller.
// 4. A mapper of 80 % below the controller: the core is overloaded.
// 5. The same overload with both processes NORMAL, as ordinary processes on Linux.
//
// Each run says which deadlines were missed and when the first one was, how long the controller
// took, how far apart the commands reached the wheels, how old the data behind each input was,
// and where the robot ended.
//
// Every parameter, the tasks, the mapper of each run, the policies, the square, is in
// cpu_overload.json: change it there and run again.
//
// Usage: cpu_overload [--config <file>]
#include "cpu_overload_config.h"
#include "cpu_overload_tasks.h"

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/geometry/rotations.h"
#include "bitsim/maths/math_utils.h"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/runtime/chrono_diff_drive_plant.h"
#include "bitsim/runtime/diff_drive_tasks.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/runtime/sensor_task.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/systems/chrono_system.h"
#include "bitsim/worlds/chrono_ground.h"

#include <chrono/physics/ChSystemNSC.h>

#include <algorithm>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace
{

using bitsim::int_t;
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::geometry::Pose;
using bitsim::maths::wrap_angle;
using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;
using bitsim::runtime::CHRONO_DiffDrivePlant;
using bitsim::runtime::DiffDriveCommandTask;
using bitsim::runtime::DiffDriveOdometryTask;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::SchedulingPolicy;
using bitsim::runtime::SensorTask;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::TaskConfig;
using bitsim::runtime::TopicConfig;
using bitsim::runtime::TraceEventType;
using cpu_overload::ControllerTask;
using cpu_overload::EstimatorTask;
using cpu_overload::ExampleConfig;
using cpu_overload::PI;
using cpu_overload::RunConfig;
using cpu_overload::TaskTiming;
using cpu_overload::TopicTiming;

// The example's parameters, in the working directory: the build copies it next to the executable
const auto CONFIG_FILE = std::string("cpu_overload.json");

// A task in a process of the given policy: its own priority counts only under a real-time policy,
// and a NORMAL process takes none
TaskConfig build_task_config(const std::string &name, const std::string &process,
                             const TaskTiming &timing, SchedulingPolicy policy,
                             const std::vector<std::string> &triggers = {})
{
    TaskConfig config;
    config.name = name;
    config.process = process;
    config.period = timing.period;
    config.triggers = triggers;
    config.priority = policy == SchedulingPolicy::NORMAL ? 0 : timing.priority;
    config.execution = timing.execution;
    return config;
}

ProcessConfig build_process_config(const std::string &name, SchedulingPolicy policy, int_t priority)
{
    ProcessConfig config;
    config.name = name;
    config.core = "core0";
    config.policy = policy;
    config.priority = priority;
    return config;
}

TopicConfig build_topic_config(const std::string &name, const TopicTiming &timing)
{
    return {name,       timing.depth, timing.same_process, timing.same_core, timing.other_core,
            timing.loss};
}

// The Chrono system, with a floor, and the robot on it at the origin, heading along x
struct World
{
    explicit World(const std::string &robot_file);

    chrono::ChSystemNSC system;
    std::shared_ptr<CHRONO_DiffDriveRobot> robot{std::make_shared<CHRONO_DiffDriveRobot>()};
};

World::World(const std::string &robot_file)
{
    bitsim::systems::setup_chrono_system(system);
    bitsim::worlds::ChronoGroundConfig ground;
    ground.restitution = 0.4;
    bitsim::worlds::add_chrono_ground(system, ground);

    robot->load(bitsim::consts::build_robot_file_path(robot_file));
    robot->set_world_pose(0.0, 0.0, 0.0);
    robot->add_to_sys(system);
    robot->set_floor([](real_t, real_t) { return 0.9; });
}

// What a run gives
struct RunResult
{
    StackReport report;
    Pose estimate;
    Pose truth;
    real_t done_time;
    bool stopped;
};

// The tasks of processes_and_messages in one process, "robot", on core0, and the run's mapper
RunResult run(const ExampleConfig &config, const RunConfig &run_config)
{
    World world(config.robot);
    auto estimator = std::make_shared<EstimatorTask>(config.readings.gyro_z);
    auto controller = std::make_shared<ControllerTask>(config.square, config.readings.range);
    auto plant = std::make_shared<CHRONO_DiffDrivePlant>(world.system, world.robot);

    StackSimulation sim;
    sim.add_cores({"core0"})
        .add_topic(build_topic_config("/imu", config.topics))
        .add_topic(build_topic_config("/odom", config.topics))
        .add_topic(build_topic_config("/sonar", config.topics))
        .add_topic(build_topic_config("/pose", config.topics))
        .add_topic(build_topic_config("/cmd_vel", config.topics))
        .set_plant(plant, config.plant_step)
        .add_process(
            build_process_config("robot", run_config.stack_policy, config.process_priority));

    const auto sensor = [&](const std::string &name) { return world.robot->sensors().get(name); };
    const auto timing = [&](const std::string &task) { return config.tasks.at(task); };
    const auto stack = run_config.stack_policy;
    sim.add_task(
           build_task_config("motor_driver", "robot", timing("motor_driver"), stack, {"/cmd_vel"}),
           std::make_shared<DiffDriveCommandTask>(world.robot, "/cmd_vel"))
        .add_task(build_task_config("imu_driver", "robot", timing("imu_driver"), stack),
                  std::make_shared<SensorTask>(sensor("IMU"), "/imu"))
        .add_task(build_task_config("odometry", "robot", timing("odometry"), stack),
                  std::make_shared<DiffDriveOdometryTask>(world.robot, "/odom"))
        .add_task(build_task_config("sonar_driver", "robot", timing("sonar_driver"), stack),
                  std::make_shared<SensorTask>(sensor("FrontSonar"), "/sonar"))
        .add_task(build_task_config("estimator", "robot", timing("estimator"), stack, {"/imu"}),
                  estimator)
        .add_task(build_task_config("controller", "robot", timing("controller"), stack),
                  controller);

    // The mapper only computes: it reads and publishes nothing
    if (run_config.mapper)
    {
        sim.add_process(
               build_process_config("mapping", run_config.mapper->policy, config.process_priority))
            .add_task(build_task_config("mapper", "mapping", run_config.mapper->timing,
                                        run_config.mapper->policy));
    }

    while (!controller->done() && sim.now() < config.max_run_time)
    {
        sim.run_until(sim.now() + config.run_step);
    }
    const auto centre = world.robot->axle_center();
    return {sim.report(), estimator->pose(),
            Pose::planar(centre.x(), centre.y(), world.robot->heading()), controller->done_time(),
            controller->stopped()};
}

// For every command, the time from the release of the controller's job that published it to the
// finish of the motor driver's job that applied it [s]. Each job of the controller publishes one
// command, and the k-th command releases the motor driver's k-th job. A late job publishes after
// the next one is released, so a command is matched with its own job by the job's number
std::vector<real_t> command_to_wheels(const StackReport &report)
{
    std::map<uint_t, real_t> releases;
    std::vector<real_t> released;
    std::vector<real_t> applied;
    for (const auto &event : report.trace)
    {
        if (event.task == "controller" && event.type == TraceEventType::RELEASE)
        {
            releases[event.job] = event.time;
        }
        else if (event.task == "controller" && event.type == TraceEventType::PUBLISH)
        {
            released.push_back(releases.at(event.job));
        }
        else if (event.task == "motor_driver" && event.type == TraceEventType::FINISH)
        {
            applied.push_back(event.time);
        }
    }
    std::vector<real_t> times;
    for (uint_t k = 0; k < std::min(released.size(), applied.size()); ++k)
    {
        times.push_back(applied[k] - released[k]);
    }
    return times;
}

real_t yaw_of(const Pose &pose) { return bitsim::geometry::to_yaw_pitch_roll(pose.rotation).yaw; }

std::string age_line(const StackReport &report, const std::string &task, const std::string &topic)
{
    std::ostringstream text;
    text << "  " << std::left << std::setw(14) << task << std::setw(9) << topic << std::right
         << std::fixed << std::setprecision(2) << "mean " << std::setw(6)
         << 1000.0 * report.task(task).mean_input_age(topic) << "   max " << std::setw(6)
         << 1000.0 * report.task(task).max_input_age(topic) << '\n';
    return text.str();
}

std::string where_it_ended(const RunResult &result)
{
    std::ostringstream text;
    text << std::fixed << std::setprecision(2) << "The square "
         << (result.stopped ? "was cut short by the sonar" : "was done") << " at "
         << result.done_time << " s. Where the robot ended:\n"
         << std::setprecision(3) << "  truth      x = " << std::setw(7) << result.truth.position.x()
         << " m   y = " << std::setw(7) << result.truth.position.y()
         << " m   yaw = " << std::setw(7) << std::setprecision(2)
         << yaw_of(result.truth) * 180.0 / PI << " deg\n"
         << std::setprecision(3) << "  estimate   x = " << std::setw(7)
         << result.estimate.position.x() << " m   y = " << std::setw(7)
         << result.estimate.position.y() << " m   yaw = " << std::setw(7) << std::setprecision(2)
         << yaw_of(result.estimate) * 180.0 / PI << " deg\n"
         << "The estimate is " << std::setprecision(1)
         << 1000.0 * (result.estimate.position - result.truth.position).head<2>().norm()
         << " mm and " << std::setprecision(2)
         << wrap_angle(yaw_of(result.estimate) - yaw_of(result.truth)) * 180.0 / PI
         << " deg from the truth\n";
    return text.str();
}

// The periodic tasks of the stack, and the mapper: the ones with deadlines
const auto PERIODIC =
    std::vector<std::string>{"imu_driver", "odometry", "sonar_driver", "controller", "mapper"};

// When a task first missed a deadline [s], if it did
std::optional<real_t> first_miss(const StackReport &report, const std::string &task)
{
    for (const auto &event : report.trace)
    {
        if (event.task == task && event.type == TraceEventType::DEADLINE_MISS)
        {
            return event.time;
        }
    }
    return std::nullopt;
}

std::string deadline_line(const StackReport &report, const std::string &task)
{
    const auto &stats = report.task(task);
    const auto first = first_miss(report, task);
    std::ostringstream text;
    text << "  " << std::left << std::setw(14) << task << std::right << std::setw(6)
         << stats.n_deadline_misses << " of " << std::setw(5) << stats.n_released;
    if (first)
    {
        text << std::fixed << std::setprecision(3) << "   the first at " << *first << " s";
    }
    text << '\n';
    return text.str();
}

std::string deadline_lines(const StackReport &report, bool with_mapper)
{
    std::string text;
    for (const auto &task : PERIODIC)
    {
        if (task != "mapper" || with_mapper)
        {
            text += deadline_line(report, task);
        }
    }
    return text;
}

// The times between two commands reaching the wheels: the finishes of the motor driver's jobs [s]
std::vector<real_t> command_gaps(const StackReport &report)
{
    std::vector<real_t> applied;
    for (const auto &event : report.trace)
    {
        if (event.task == "motor_driver" && event.type == TraceEventType::FINISH)
        {
            applied.push_back(event.time);
        }
    }
    std::vector<real_t> gaps;
    for (uint_t k = 1; k < applied.size(); ++k)
    {
        gaps.push_back(applied[k] - applied[k - 1]);
    }
    return gaps;
}

void show(const ExampleConfig &config, const RunConfig &run_config)
{
    const auto result = run(config, run_config);
    const auto &report = result.report;
    const auto with_mapper = run_config.mapper.has_value();
    auto tasks = std::vector<std::string>{"motor_driver", "imu_driver", "odometry",
                                          "sonar_driver", "estimator",  "controller"};
    if (with_mapper)
    {
        tasks.push_back("mapper");
    }
    const auto wheels = command_to_wheels(report);
    const auto gaps = command_gaps(report);
    const auto &controller = report.task("controller");

    std::cout << run_config.title << "\n\n"
              << report.chart(tasks, config.chart_from, config.chart_to, config.chart_step) << '\n'
              << report.summary() << '\n'
              << "Deadlines missed:\n"
              << deadline_lines(report, with_mapper) << '\n'
              << std::fixed << std::setprecision(2) << "The controller's response [ms]: mean "
              << 1000.0 * controller.mean_response() << "   max "
              << 1000.0 * controller.max_response() << '\n'
              << "From the controller's release to the wheels [ms]: mean "
              << 1000.0 * bitsim::maths::mean(wheels) << "   max "
              << 1000.0 * bitsim::maths::max(wheels) << '\n'
              << "Between two commands at the wheels [ms]: mean "
              << 1000.0 * bitsim::maths::mean(gaps) << "   max "
              << 1000.0 * bitsim::maths::max(gaps)
              << "\n\nHow old the data behind each input was when it was used [ms]:\n"
              << age_line(report, "estimator", "/imu") << age_line(report, "estimator", "/odom")
              << age_line(report, "controller", "/pose") << age_line(report, "controller", "/sonar")
              << age_line(report, "motor_driver", "/cmd_vel") << '\n'
              << where_it_ended(result) << '\n';
}

// The file given with --config, or the example's own; none for other arguments
std::optional<std::filesystem::path> config_file(int argc, char **argv)
{
    if (argc == 1)
    {
        return std::filesystem::path(CONFIG_FILE);
    }
    if (argc == 3 && std::string(argv[1]) == "--config")
    {
        return std::filesystem::path(argv[2]);
    }
    return std::nullopt;
}

} // namespace

int main(int argc, char **argv)
{
    const auto file = config_file(argc, argv);
    if (!file)
    {
        std::cerr << "Usage: cpu_overload [--config <file>]" << std::endl;
        return 1;
    }
    const auto config = ExampleConfig::read_from_file(*file);
    for (const auto &run_config : config.runs)
    {
        show(config, run_config);
    }
    return 0;
}
