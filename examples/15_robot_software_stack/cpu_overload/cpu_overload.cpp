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
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/estimation/gyro_heading.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/geometry/rotations.h"
#include "bitsim/maths/math_utils.h"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/runtime/chrono_diff_drive_plant.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/diff_drive_tasks.h"
#include "bitsim/runtime/execution_time_base.h"
#include "bitsim/runtime/process_config.h"
#include "bitsim/runtime/sensor_task.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/sensors/messages/sensor_reading.h"
#include "bitsim/systems/chrono_system.h"
#include "bitsim/utils/io/json_file_reader.h"
#include "bitsim/worlds/chrono_ground.h"

#include <chrono/physics/ChSystemNSC.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using bitsim::int_t;
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::control::cmds::DiffDriveVelocityCmd;
using bitsim::geometry::Pose;
using bitsim::maths::wrap_angle;
using bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot;
using bitsim::runtime::CHRONO_DiffDrivePlant;
using bitsim::runtime::DiffDriveCommandTask;
using bitsim::runtime::DiffDriveInterfaceBase;
using bitsim::runtime::DiffDriveOdometryTask;
using bitsim::runtime::ExecutionTimeBase;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::Publisher;
using bitsim::runtime::SchedulingPolicy;
using bitsim::runtime::SensorTask;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::Subscription;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskConfig;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TopicConfig;
using bitsim::runtime::TraceEventType;
using bitsim::sensors::SensorReading;
using bitsim::utils::io::JSONFileReader;
using json = nlohmann::json;

// The example's parameters, in the working directory: the build copies it next to the executable
const std::string CONFIG_FILE = "cpu_overload.json";

void check_positive(const std::string &name, real_t value)
{
    if (value <= 0.0)
    {
        throw std::invalid_argument("cpu_overload: " + name + " must be positive");
    }
}

void check_not_negative(const std::string &name, real_t value)
{
    if (value < 0.0)
    {
        throw std::invalid_argument("cpu_overload: " + name + " must not be negative");
    }
}

// The value of key in an object of the configuration, checked
real_t read_positive(const json &object, const std::string &key)
{
    const auto value = object.at(key).get<real_t>();
    check_positive(key, value);
    return value;
}

real_t read_not_negative(const json &object, const std::string &key)
{
    const auto value = object.at(key).get<real_t>();
    check_not_negative(key, value);
    return value;
}

// The square, and how the controller drives it
struct SquareConfig
{
    explicit SquareConfig(const json &square);

    real_t side;              // [m]
    real_t speed;             // [m/s] along a side
    real_t heading_gain;      // [1/s] holding the heading of a side
    real_t turn_gain;         // [1/s] turning on the spot
    real_t max_turn_rate;     // [rad/s]
    real_t heading_tolerance; // [rad] when a turn is done
    real_t stop_distance;     // [m] the sonar stops the robot closer than this
};

SquareConfig::SquareConfig(const json &square)
    : side(read_positive(square, "side")), speed(read_positive(square, "speed")),
      heading_gain(read_positive(square, "heading_gain")),
      turn_gain(read_positive(square, "turn_gain")),
      max_turn_rate(read_positive(square, "max_turn_rate")),
      heading_tolerance(read_positive(square, "heading_tolerance")),
      stop_distance(read_not_negative(square, "stop_distance"))
{
}

// The time a message takes on every topic: a copy within a process, a context switch to another
// process on the same core, an inter-process transfer to another core [s]; how many messages a
// subscriber keeps, and the probability that one is lost
struct TopicTiming
{
    explicit TopicTiming(const json &topics);

    uint_t depth;
    real_t same_process;
    real_t same_core;
    real_t other_core;
    real_t loss;
};

TopicTiming::TopicTiming(const json &topics)
    : depth(topics.at("depth").get<uint_t>()),
      same_process(read_not_negative(topics, "same_process_latency")),
      same_core(read_not_negative(topics, "same_core_latency")),
      other_core(read_not_negative(topics, "other_core_latency")),
      loss(read_not_negative(topics, "loss"))
{
}

// The rate, the execution time and the priority of a task. A period of 0 releases the task by its
// triggers only; the execution time is any model ExecutionTimeBase builds from JSON
struct TaskTiming
{
    explicit TaskTiming(const json &task);

    real_t period; // [s]
    std::shared_ptr<ExecutionTimeBase> execution;
    int_t priority;
};

TaskTiming::TaskTiming(const json &task)
    : period(read_not_negative(task, "period")),
      execution(ExecutionTimeBase::create(task.at("execution"))),
      priority(task.at("priority").get<int_t>())
{
}

// The scheduling policies by the names a configuration gives them
const std::map<std::string, SchedulingPolicy> POLICIES{
    {"FIFO", SchedulingPolicy::FIFO},
    {"ROUND_ROBIN", SchedulingPolicy::ROUND_ROBIN},
    {"NORMAL", SchedulingPolicy::NORMAL}};

void check_policy(const std::string &name)
{
    if (POLICIES.count(name) == 0)
    {
        throw std::invalid_argument("cpu_overload: no scheduling policy " + name +
                                    "; FIFO, ROUND_ROBIN or NORMAL");
    }
}

SchedulingPolicy read_policy(const json &object, const std::string &key)
{
    const auto name = object.at(key).get<std::string>();
    check_policy(name);
    return POLICIES.at(name);
}

// The load a run adds: a periodic task, "mapper", in a process of its own, "mapping", on the core
// of the stack. Its priority counts only under FIFO and ROUND_ROBIN
struct LoadConfig
{
    explicit LoadConfig(const json &load);

    SchedulingPolicy policy;
    TaskTiming timing;
};

LoadConfig::LoadConfig(const json &load) : policy(read_policy(load, "policy")), timing(load) {}

// A run: the policy of the stack's process, and the mapper, if there is one
struct RunConfig
{
    explicit RunConfig(const json &run);

    std::string title;
    SchedulingPolicy stack_policy;
    std::optional<LoadConfig> mapper;
};

RunConfig::RunConfig(const json &run)
    : title(run.at("title").get<std::string>()), stack_policy(read_policy(run, "stack_policy"))
{
    if (run.contains("mapper"))
    {
        mapper.emplace(run.at("mapper"));
    }
}

// Everything in the configuration file
struct ExampleConfig
{
    explicit ExampleConfig(const JSONFileReader &file);

    std::string robot;   // a file in bitsim's robots directory
    real_t plant_step;   // [s] of Chrono
    real_t run_step;     // [s] between two checks of whether the square is done
    real_t max_run_time; // [s]
    real_t chart_from;   // [s]
    real_t chart_to;     // [s]
    real_t chart_step;   // [s] a column of the chart
    TopicTiming topics;
    int_t process_priority;
    std::map<std::string, TaskTiming> tasks;
    SquareConfig square;
    std::vector<RunConfig> runs;
};

ExampleConfig::ExampleConfig(const JSONFileReader &file)
    : robot(file.get("robot").get<std::string>()),
      plant_step(read_positive(file.get("simulation"), "plant_step")),
      run_step(read_positive(file.get("simulation"), "run_step")),
      max_run_time(read_positive(file.get("simulation"), "max_run_time")),
      chart_from(read_not_negative(file.get("chart"), "from")),
      chart_to(read_positive(file.get("chart"), "to")),
      chart_step(read_positive(file.get("chart"), "step")), topics(file.get("topics")),
      process_priority(file.get("process_priority").get<int_t>()), square(file.get("square"))
{
    for (const auto &[name, task] : file.get("tasks").items())
    {
        tasks.emplace(name, TaskTiming(task));
    }
    for (const auto &run : file.get("runs"))
    {
        runs.emplace_back(run);
    }
}

ExampleConfig read_config(const std::filesystem::path &path)
{
    JSONFileReader file(path);
    file.open();
    return ExampleConfig(file);
}

// The positions of the gyroscope's vertical axis and of the range in a SensorReading
const uint_t GYRO_Z = 5;
const uint_t RANGE = 0;

const real_t PI = bitsim::consts::maths::PI;

// Stand still: no speed, no turn
const DiffDriveVelocityCmd STOP{0.0, 0.0};

// Turns the gyroscope into a heading and the odometry's distance into a position. It integrates
// each sample over the time since the one before, by their stamps
class EstimatorTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    Pose pose() const { return Pose::planar(x_, y_, heading_.heading()); }

  private:
    Subscription<SensorReading> imu_;
    Subscription<DiffDriveInterfaceBase::Pose> odometry_;
    Publisher<Pose> pose_;
    bitsim::estimation::GyroHeading heading_{0.0, 0.0};
    std::optional<real_t> last_stamp_;
    std::optional<DiffDriveInterfaceBase::Pose> last_odometry_;
    real_t x_{0.0};
    real_t y_{0.0};
};

void EstimatorTask::setup(TaskContextBase &context)
{
    imu_ = context.subscribe<SensorReading>("/imu");
    odometry_ = context.subscribe<DiffDriveInterfaceBase::Pose>("/odom");
    pose_ = context.advertise<Pose>("/pose");
}

void EstimatorTask::run(TaskContextBase &context)
{
    for (const auto &sample : context.take(imu_))
    {
        if (last_stamp_)
        {
            heading_.update(sample.value().values.at(GYRO_Z), sample.stamp - *last_stamp_);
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
    explicit ControllerTask(const SquareConfig &square) : square_(square) {}

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    bool done() const noexcept { return stopped_ || (n_sides_ == 4 && !turning_); }
    bool stopped() const noexcept { return stopped_; }

    // When the controller found the square done [s, by its clock]
    real_t done_time() const noexcept { return done_time_; }

  private:
    DiffDriveVelocityCmd decide_(const Pose &pose);

    SquareConfig square_;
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

void ControllerTask::setup(TaskContextBase &context)
{
    pose_ = context.subscribe<Pose>("/pose");
    sonar_ = context.subscribe<SensorReading>("/sonar");
    command_ = context.advertise<DiffDriveVelocityCmd>("/cmd_vel");
}

void ControllerTask::run(TaskContextBase &context)
{
    if (done())
    {
        return;
    }
    if (const auto sonar = context.latest(sonar_))
    {
        stopped_ = sonar->value().values.at(RANGE) < square_.stop_distance;
    }
    const auto pose = context.latest(pose_);
    const auto command = stopped_ || !pose ? STOP : decide_(pose->value());
    context.publish(command_, command);
    if (done())
    {
        done_time_ = context.now();
    }
}

DiffDriveVelocityCmd ControllerTask::decide_(const Pose &pose)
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
        heading_ = wrap_angle(heading_ + PI / 2.0);
        turning_ = true;
        return STOP;
    }
    return {square_.speed, square_.heading_gain * wrap_angle(heading_ - yaw)};
}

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
    auto estimator = std::make_shared<EstimatorTask>();
    auto controller = std::make_shared<ControllerTask>(config.square);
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
const std::vector<std::string> PERIODIC{"imu_driver", "odometry", "sonar_driver", "controller",
                                        "mapper"};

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
    const auto config = read_config(*file);
    for (const auto &run_config : config.runs)
    {
        show(config, run_config);
    }
    return 0;
}
