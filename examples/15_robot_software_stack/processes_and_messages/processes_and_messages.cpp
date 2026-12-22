// The robot's software stack in processes, on one core and on two.
//
// The stack of multi_rate_sensors drives the Chrono robot round a square of 1 m sides: drivers
// for the IMU, the wheel encoders and the sonar, an estimator released by each IMU sample, a
// controller every 20 ms and a motor driver released by each command. Here it is split into the
// processes a robot would run, and each message takes the time its crossing takes: a copy within
// a process, a context switch to another process on the same core, a transfer to another core.
// Three runs:
//
// 1. One process on core0, as in multi_rate_sensors.
// 2. Three processes on core0: the drivers, the estimation and the control.
// 3. The drivers on core0, the estimation and the control on core1.
//
// Each run says what every crossing took, how old the data behind each input was, how long a
// command took from the controller's release to the wheels, and where the robot ended.
//
// Every parameter, the latencies, the tasks' rates, execution times and priorities, the square
// and the runs, is in processes_and_messages.json: change it there and run again.
//
// Usage: processes_and_messages [--config <file>]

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
const std::string CONFIG_FILE = "processes_and_messages.json";

void check_positive(const std::string &name, real_t value)
{
    if (value <= 0.0)
    {
        throw std::invalid_argument("processes_and_messages: " + name + " must be positive");
    }
}

void check_not_negative(const std::string &name, real_t value)
{
    if (value < 0.0)
    {
        throw std::invalid_argument("processes_and_messages: " + name + " must not be negative");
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

// Where the stack runs: all of it in one process, "robot", on core0, or in three processes, the
// drivers, the estimation and the control, each on its core. The tasks keep their priorities
struct Deployment
{
    explicit Deployment(const json &run);

    std::string title;
    bool one_process;
    std::string drivers_core;
    std::string estimation_core;
    std::string control_core;
};

Deployment::Deployment(const json &run)
    : title(run.at("title").get<std::string>()), one_process(run.at("one_process").get<bool>()),
      drivers_core(run.at("drivers_core").get<std::string>()),
      estimation_core(run.at("estimation_core").get<std::string>()),
      control_core(run.at("control_core").get<std::string>())
{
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
    std::vector<Deployment> runs;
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

TaskConfig build_task_config(const std::string &name, const std::string &process,
                             const TaskTiming &timing,
                             const std::vector<std::string> &triggers = {})
{
    TaskConfig config;
    config.name = name;
    config.process = process;
    config.period = timing.period;
    config.triggers = triggers;
    config.priority = timing.priority;
    config.execution = timing.execution;
    return config;
}

ProcessConfig build_process_config(const std::string &name, const std::string &core, int_t priority)
{
    ProcessConfig config;
    config.name = name;
    config.core = core;
    config.policy = SchedulingPolicy::FIFO;
    config.priority = priority;
    return config;
}

TopicConfig build_topic_config(const std::string &name, const TopicTiming &timing)
{
    return {name,       timing.depth, timing.same_process, timing.same_core, timing.other_core,
            timing.loss};
}

void add_processes(StackSimulation &sim, const Deployment &deployment, int_t priority)
{
    if (deployment.one_process)
    {
        sim.add_process(build_process_config("robot", "core0", priority));
        return;
    }
    sim.add_process(build_process_config("drivers", deployment.drivers_core, priority))
        .add_process(build_process_config("estimation", deployment.estimation_core, priority))
        .add_process(build_process_config("control", deployment.control_core, priority));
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

// The tasks of multi_rate_sensors, with their priorities, in the processes of the deployment
RunResult run(const ExampleConfig &config, const Deployment &deployment)
{
    World world(config.robot);
    auto estimator = std::make_shared<EstimatorTask>();
    auto controller = std::make_shared<ControllerTask>(config.square);
    auto plant = std::make_shared<CHRONO_DiffDrivePlant>(world.system, world.robot);

    StackSimulation sim;
    sim.add_cores({"core0", "core1"})
        .add_topic(build_topic_config("/imu", config.topics))
        .add_topic(build_topic_config("/odom", config.topics))
        .add_topic(build_topic_config("/sonar", config.topics))
        .add_topic(build_topic_config("/pose", config.topics))
        .add_topic(build_topic_config("/cmd_vel", config.topics))
        .set_plant(plant, config.plant_step);
    add_processes(sim, deployment, config.process_priority);

    const auto in = [&](const std::string &process)
    { return deployment.one_process ? std::string("robot") : process; };
    const auto sensor = [&](const std::string &name) { return world.robot->sensors().get(name); };
    const auto timing = [&](const std::string &task) { return config.tasks.at(task); };
    sim.add_task(
           build_task_config("motor_driver", in("drivers"), timing("motor_driver"), {"/cmd_vel"}),
           std::make_shared<DiffDriveCommandTask>(world.robot, "/cmd_vel"))
        .add_task(build_task_config("imu_driver", in("drivers"), timing("imu_driver")),
                  std::make_shared<SensorTask>(sensor("IMU"), "/imu"))
        .add_task(build_task_config("odometry", in("drivers"), timing("odometry")),
                  std::make_shared<DiffDriveOdometryTask>(world.robot, "/odom"))
        .add_task(build_task_config("sonar_driver", in("drivers"), timing("sonar_driver")),
                  std::make_shared<SensorTask>(sensor("FrontSonar"), "/sonar"))
        .add_task(build_task_config("estimator", in("estimation"), timing("estimator"), {"/imu"}),
                  estimator)
        .add_task(build_task_config("controller", in("control"), timing("controller")), controller);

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
// finish of the motor driver's job that applied it [s]. The k-th command the controller publishes
// releases the motor driver's k-th job
std::vector<real_t> command_to_wheels(const StackReport &report)
{
    std::vector<real_t> released;
    std::vector<real_t> applied;
    real_t last_release = 0.0;
    for (const auto &event : report.trace)
    {
        if (event.task == "controller" && event.type == TraceEventType::RELEASE)
        {
            last_release = event.time;
        }
        else if (event.task == "controller" && event.type == TraceEventType::PUBLISH)
        {
            released.push_back(last_release);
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

std::string latency_line(const StackReport &report, const std::string &topic,
                         const std::string &crossing)
{
    std::ostringstream text;
    text << "  " << std::left << std::setw(10) << topic << std::setw(44) << crossing << std::right
         << std::fixed << std::setprecision(2) << std::setw(6)
         << 1000.0 * report.topic(topic).max_latency() << '\n';
    return text.str();
}

std::string age_line(const StackReport &report, const std::string &task, const std::string &topic)
{
    std::ostringstream text;
    text << "  " << std::left << std::setw(14) << task << std::setw(9) << topic << std::right
         << std::fixed << std::setprecision(2) << "mean " << std::setw(6)
         << 1000.0 * report.task(task).mean_input_age(topic) << "   max " << std::setw(6)
         << 1000.0 * report.task(task).max_input_age(topic) << '\n';
    return text.str();
}

// Where the two ends of each topic are, in a deployment
std::string crossing(const Deployment &deployment, const std::string &from_process,
                     const std::string &from_core, const std::string &to_process,
                     const std::string &to_core)
{
    if (deployment.one_process)
    {
        return "within the process";
    }
    return from_process + " -> " + to_process +
           (from_core == to_core ? ", same core" : ", " + from_core + " -> " + to_core);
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

void show(const ExampleConfig &config, const Deployment &deployment)
{
    const auto result = run(config, deployment);
    const auto &report = result.report;
    const auto &d = deployment;
    const auto wheels = command_to_wheels(report);

    std::cout
        << deployment.title << "\n\n"
        << report.chart({"motor_driver", "imu_driver", "odometry", "sonar_driver", "estimator",
                         "controller"},
                        config.chart_from, config.chart_to, config.chart_step)
        << '\n'
        << report.summary() << '\n'
        << "What each crossing took [ms]:\n"
        << latency_line(report, "/imu",
                        crossing(d, "drivers", d.drivers_core, "estimation", d.estimation_core))
        << latency_line(report, "/odom",
                        crossing(d, "drivers", d.drivers_core, "estimation", d.estimation_core))
        << latency_line(report, "/sonar",
                        crossing(d, "drivers", d.drivers_core, "control", d.control_core))
        << latency_line(report, "/pose",
                        crossing(d, "estimation", d.estimation_core, "control", d.control_core))
        << latency_line(report, "/cmd_vel",
                        crossing(d, "control", d.control_core, "drivers", d.drivers_core))
        << "\nHow old the data behind each input was when it was used [ms]:\n"
        << age_line(report, "estimator", "/imu") << age_line(report, "estimator", "/odom")
        << age_line(report, "controller", "/pose") << age_line(report, "controller", "/sonar")
        << age_line(report, "motor_driver", "/cmd_vel") << '\n'
        << std::fixed << std::setprecision(2)
        << "From the controller's release to the wheels [ms]: mean "
        << 1000.0 * bitsim::maths::mean(wheels) << "   max " << 1000.0 * bitsim::maths::max(wheels)
        << "\n\n"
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
        std::cerr << "Usage: processes_and_messages [--config <file>]" << std::endl;
        return 1;
    }
    const auto config = read_config(*file);
    for (const auto &deployment : config.runs)
    {
        show(config, deployment);
    }
    return 0;
}
