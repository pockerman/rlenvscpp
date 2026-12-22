// Messages between tasks, and the clocks that stamp them.
//
// An IMU driver every 5 ms publishes its samples on /imu. An estimator, released by each sample,
// fuses it into a pose on /pose. A controller every 10 ms reads the latest pose and publishes a
// command on /cmd_vel; a planner every 100 ms reads the latest pose too, and computes for 30 ms.
// Every message carries its stamp, the publisher's clock when its job ran, and its origin, the
// true time of the IMU sample it comes from, so the simulation can tell how old the data behind
// each decision is. Three runs of a second:
//
// 1. All four tasks in one process on one core, real-time threads by rate, the planner NORMAL.
// 2. The drivers, the estimator and the planner in processes of their own on two cores, with the
//    times messages take between processes and cores.
// 3. As 2, with the drivers' clock 3 ms ahead and running 200 ppm fast: the estimator, which
//    judges the age of a sample by its own clock, is wrong by as much.
//
// Usage: messages_and_clocks

#include "bitsim/bitsim_types.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/geometry/pose.h"
#include "bitsim/geometry/rotations.h"
#include "bitsim/maths/math_utils.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/sensors/messages/imu.h"

#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::control::cmds::DiffDriveVelocityCmd;
using bitsim::geometry::Pose;
using bitsim::runtime::ClockConfig;
using bitsim::runtime::ConstantExecutionTime;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::Publisher;
using bitsim::runtime::SchedulingPolicy;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::Subscription;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskConfig;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TopicConfig;
using bitsim::sensors::IMUMessage;

const real_t RUN_TIME = 1.0;      // [s]
const real_t CHART_FROM = 0.200;  // [s]
const real_t CHART_TO = 0.250;    // [s]
const real_t CHART_STEP = 0.0005; // [s] a column of the chart

// The times a message takes between tasks: within a process, between processes on a core, and
// between cores
const real_t SAME_PROCESS = 0.00002; // [s]
const real_t SAME_CORE = 0.0001;     // [s]
const real_t OTHER_CORE = 0.0005;    // [s]

const real_t IMU_PERIOD = 0.005; // [s]
const real_t YAW_RATE = 0.1;     // [rad/s] the turn the gyroscope measures
const real_t TARGET_YAW = 1.0;   // [rad]
const real_t HEADING_GAIN = 2.0; // [1/s]

// The messages are the library's: an IMUMessage on /imu, a geometry::Pose on /pose and a
// control::cmds::DiffDriveVelocityCmd on /cmd_vel

// Reads the gyroscope, here a constant turn, and publishes it
class ImuTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override { imu_ = context.advertise<IMUMessage>("/imu"); }
    void run(TaskContextBase &context) override;

  private:
    Publisher<IMUMessage> imu_;
};

void ImuTask::run(TaskContextBase &context)
{
    IMUMessage sample;
    sample.seq = context.job();
    sample.t = context.now();
    sample.gyro = {0.0, 0.0, YAW_RATE};
    context.publish(imu_, sample);
}

// Integrates every sample into a heading. It judges how old each sample is by its own clock, now
// minus the sample's stamp, as a real estimator would.
//
// run() is one job: it neither loops nor sleeps. Between jobs the task's thread sleeps, waiting
// for a sample on /imu; when one arrives the simulation releases a job, as a ROS 2 executor calls
// a subscription's callback
class EstimatorTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    // How old the estimator believed each sample was when it used it [s]
    std::vector<real_t> believed_ages;

  private:
    Subscription<IMUMessage> imu_;
    Publisher<Pose> pose_;
    real_t yaw_{0.0};
};

void EstimatorTask::setup(TaskContextBase &context)
{
    imu_ = context.subscribe<IMUMessage>("/imu");
    pose_ = context.advertise<Pose>("/pose");
}

void EstimatorTask::run(TaskContextBase &context)
{
    for (const auto &sample : context.take(imu_))
    {
        yaw_ += sample.value().gyro[2] * IMU_PERIOD;
        believed_ages.push_back(context.now() - sample.stamp);
    }
    context.publish(pose_, Pose::planar(0.0, 0.0, yaw_));
}

// Turns on the spot towards the target heading, from the latest pose
class ControllerTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    Subscription<Pose> pose_;
    Publisher<DiffDriveVelocityCmd> command_;
};

void ControllerTask::setup(TaskContextBase &context)
{
    pose_ = context.subscribe<Pose>("/pose");
    command_ = context.advertise<DiffDriveVelocityCmd>("/cmd_vel");
}

void ControllerTask::run(TaskContextBase &context)
{
    if (const auto pose = context.latest(pose_))
    {
        const real_t yaw = bitsim::geometry::to_yaw_pitch_roll(pose->value().rotation).yaw;
        context.publish(command_, DiffDriveVelocityCmd{0.0, HEADING_GAIN * (TARGET_YAW - yaw)});
    }
}

// Reads the latest pose and computes for a long time
class PlannerTask final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override { pose_ = context.subscribe<Pose>("/pose"); }
    void run(TaskContextBase &context) override { context.latest(pose_); }

  private:
    Subscription<Pose> pose_;
};

// Where the software runs in a run: the core of each process, and the clock of the drivers'
// process. With one_process, the IMU task, the estimator and the controller share a process,
// "robot", on drivers_core, each on a thread of its own priority; otherwise each has a process
// of its own. The planner is always in a process of its own, "navigation"
struct Deployment
{
    std::string drivers_core;
    std::string estimation_core;
    std::string control_core;
    std::string navigation_core;
    bool one_process;
    ClockConfig drivers_clock;
};

TaskConfig task(const std::string &name, const std::string &process, real_t period,
                real_t execution, std::vector<std::string> triggers = {})
{
    TaskConfig config;
    config.name = name;
    config.process = process;
    config.period = period;
    config.triggers = std::move(triggers);
    config.execution = std::make_shared<ConstantExecutionTime>(execution);
    return config;
}

ProcessConfig process(const std::string &name, const std::string &core, SchedulingPolicy policy,
                      bitsim::int_t priority, ClockConfig clock = {})
{
    ProcessConfig config;
    config.name = name;
    config.core = core;
    config.policy = policy;
    config.priority = priority;
    config.clock = clock;
    return config;
}

TopicConfig topic(const std::string &name)
{
    return {name, 10, SAME_PROCESS, SAME_CORE, OTHER_CORE, 0.0};
}

// Real-time threads by rate: the IMU task above the estimator above the controller
void add_processes(StackSimulation &sim, const Deployment &deployment)
{
    if (deployment.one_process)
    {
        sim.add_process(
            process("robot", "core0", SchedulingPolicy::FIFO, 80, deployment.drivers_clock));
    }
    else
    {
        sim.add_process(process("drivers", deployment.drivers_core, SchedulingPolicy::FIFO, 90,
                                deployment.drivers_clock))
            .add_process(
                process("estimation", deployment.estimation_core, SchedulingPolicy::FIFO, 85))
            .add_process(process("control", deployment.control_core, SchedulingPolicy::FIFO, 80));
    }
    sim.add_process(process("navigation", deployment.navigation_core, SchedulingPolicy::NORMAL, 0));
}

StackSimulation build(const Deployment &deployment, std::shared_ptr<EstimatorTask> estimator)
{
    StackSimulation sim;
    sim.add_cores({"core0", "core1"})
        .add_topic(topic("/imu"))
        .add_topic(topic("/pose"))
        .add_topic(topic("/cmd_vel"));
    add_processes(sim, deployment);

    const auto in = [&](const std::string &name)
    { return deployment.one_process ? std::string("robot") : name; };
    auto driver = task("imu_driver", in("drivers"), IMU_PERIOD, 0.0005);
    auto estimate = task("estimator", in("estimation"), 0.0, 0.001, {"/imu"});
    auto control = task("controller", in("control"), 0.010, 0.002);
    if (deployment.one_process)
    {
        driver.priority = 90;
        estimate.priority = 85;
        control.priority = 80;
    }
    sim.add_task(driver, std::make_shared<ImuTask>())
        .add_task(estimate, std::move(estimator))
        .add_task(control, std::make_shared<ControllerTask>())
        .add_task(task("planner", "navigation", 0.100, 0.030), std::make_shared<PlannerTask>());
    return sim;
}

void show(const std::string &title, const Deployment &deployment)
{
    auto estimator = std::make_shared<EstimatorTask>();
    const auto report = build(deployment, estimator).run(RUN_TIME);
    const auto &estimator_stats = report.task("estimator");
    const auto &controller_stats = report.task("controller");
    const auto &planner_stats = report.task("planner");
    std::cout << title << "\n\n"
              << report.chart({"imu_driver", "estimator", "controller", "planner"}, CHART_FROM,
                              CHART_TO, CHART_STEP)
              << '\n'
              << report.summary() << '\n'
              << std::fixed << std::setprecision(3) << "How old the IMU data behind each input was "
              << "when it was used [ms]:\n"
              << "  estimator   /imu    mean " << std::setw(6)
              << 1000.0 * estimator_stats.mean_input_age("/imu") << "   max " << std::setw(6)
              << 1000.0 * estimator_stats.max_input_age("/imu") << "   believed, by its clock "
              << std::setw(6) << 1000.0 * bitsim::maths::mean(estimator->believed_ages) << '\n'
              << "  controller  /pose   mean " << std::setw(6)
              << 1000.0 * controller_stats.mean_input_age("/pose") << "   max " << std::setw(6)
              << 1000.0 * controller_stats.max_input_age("/pose") << '\n'
              << "  planner     /pose   mean " << std::setw(6)
              << 1000.0 * planner_stats.mean_input_age("/pose") << "   max " << std::setw(6)
              << 1000.0 * planner_stats.max_input_age("/pose") << "\n\n";
}

} // namespace

int main()
{
    show("1. One process on core0, its threads FIFO by rate; the planner NORMAL on core1",
         {"core0", "core0", "core0", "core1", true, {}});
    show("2. A process each: the drivers and the controller on core0, the estimator and the "
         "planner on core1",
         {"core0", "core1", "core0", "core1", false, {}});
    show("3. As 2, the drivers' clock 3 ms ahead and 200 ppm fast",
         {"core0", "core1", "core0", "core1", false, {0.003, 200.0, 0.0}});
    return 0;
}
