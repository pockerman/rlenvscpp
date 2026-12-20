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
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"
#include "bitsim/runtime/task_base.h"

#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::runtime::ClockConfig;
using bitsim::runtime::ConstantExecutionTime;
using bitsim::runtime::Executor;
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

const real_t RUN_TIME = 1.0;      // [s]
const real_t CHART_FROM = 0.200;  // [s]
const real_t CHART_TO = 0.250;    // [s]
const real_t CHART_STEP = 0.0005; // [s] a column of the chart

// The times a message takes between tasks: within a process, between processes on a core, and
// between cores
const real_t SAME_PROCESS = 0.00002; // [s]
const real_t SAME_CORE = 0.0001;     // [s]
const real_t OTHER_CORE = 0.0005;    // [s]

// The messages
struct ImuSample
{
    real_t yaw_rate; // [rad/s]
};

struct Pose
{
    real_t yaw; // [rad]
};

struct VelocityCommand
{
    real_t omega; // [rad/s]
};

// Reads the gyroscope, here a constant turn, and publishes it
class ImuDriver final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override { imu_ = context.advertise<ImuSample>("/imu"); }
    void run(TaskContextBase &context) override { context.publish(imu_, ImuSample{0.1}); }

  private:
    Publisher<ImuSample> imu_;
};

// Integrates every sample into a heading. It judges how old each sample is by its own clock, now
// minus the sample's stamp, as a real estimator would
class Estimator final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override
    {
        imu_ = context.subscribe<ImuSample>("/imu");
        pose_ = context.advertise<Pose>("/pose");
    }

    void run(TaskContextBase &context) override
    {
        for (const auto &sample : context.take(imu_))
        {
            yaw_ += sample.value().yaw_rate * 0.005;
            believed_ages.push_back(context.now() - sample.stamp);
        }
        context.publish(pose_, Pose{yaw_});
    }

    // How old the estimator believed each sample was when it used it [s]
    std::vector<real_t> believed_ages;

  private:
    Subscription<ImuSample> imu_;
    Publisher<Pose> pose_;
    real_t yaw_{0.0};
};

// Steers towards a heading of 1 rad from the latest pose
class Controller final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override
    {
        pose_ = context.subscribe<Pose>("/pose");
        command_ = context.advertise<VelocityCommand>("/cmd_vel");
    }

    void run(TaskContextBase &context) override
    {
        if (const auto pose = context.latest(pose_))
        {
            context.publish(command_, VelocityCommand{2.0 * (1.0 - pose->value().yaw)});
        }
    }

  private:
    Subscription<Pose> pose_;
    Publisher<VelocityCommand> command_;
};

// Reads the latest pose and computes for a long time
class Planner final : public TaskBase
{
  public:
    void setup(TaskContextBase &context) override { pose_ = context.subscribe<Pose>("/pose"); }
    void run(TaskContextBase &context) override { context.latest(pose_); }

  private:
    Subscription<Pose> pose_;
};

struct Placement
{
    // the process and core of the drivers, the estimator, the controller and the planner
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

StackReport run(const Placement &placement, std::shared_ptr<Estimator> estimator)
{
    StackSimulation sim;
    sim.add_core({"core0"});
    sim.add_core({"core1"});
    for (const auto *topic : {"/imu", "/pose", "/cmd_vel"})
    {
        sim.add_topic({topic, 10, SAME_PROCESS, SAME_CORE, OTHER_CORE, 0.0});
    }

    // Real-time threads by rate: the driver above the estimator above the controller
    if (placement.one_process)
    {
        sim.add_process(
            process("robot", "core0", SchedulingPolicy::FIFO, 80, placement.drivers_clock));
    }
    else
    {
        sim.add_process(process("drivers", placement.drivers_core, SchedulingPolicy::FIFO, 90,
                                placement.drivers_clock));
        sim.add_process(
            process("estimation", placement.estimation_core, SchedulingPolicy::FIFO, 85));
        sim.add_process(process("control", placement.control_core, SchedulingPolicy::FIFO, 80));
    }
    sim.add_process(process("navigation", placement.navigation_core, SchedulingPolicy::NORMAL, 0));

    const auto in = [&](const std::string &name)
    { return placement.one_process ? std::string("robot") : name; };
    auto driver = task("imu_driver", in("drivers"), 0.005, 0.0005);
    auto estimate = task("estimator", in("estimation"), 0.0, 0.001, {"/imu"});
    auto control = task("controller", in("control"), 0.010, 0.002);
    if (placement.one_process)
    {
        driver.priority = 90;
        estimate.priority = 85;
        control.priority = 80;
    }
    sim.add_task(driver, std::make_shared<ImuDriver>());
    sim.add_task(estimate, estimator);
    sim.add_task(control, std::make_shared<Controller>());
    sim.add_task(task("planner", "navigation", 0.100, 0.030), std::make_shared<Planner>());
    return sim.run(RUN_TIME);
}

real_t mean(const std::vector<real_t> &values)
{
    return values.empty() ? 0.0
                          : std::accumulate(values.begin(), values.end(), 0.0) /
                                static_cast<real_t>(values.size());
}

void show(const std::string &title, const Placement &placement)
{
    auto estimator = std::make_shared<Estimator>();
    const auto report = run(placement, estimator);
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
              << std::setw(6) << 1000.0 * mean(estimator->believed_ages) << '\n'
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
