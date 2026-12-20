// Processes, executors, policies and cores.
//
// The same three tasks as task_scheduling, an IMU driver (every 5 ms, 0.5 ms), a controller
// (every 10 ms, 2 ms) and a planner (every 100 ms, 30 ms), now placed as a robot's software is:
// in processes, pinned to cores, with the policy a process gets unless it asks for another. Four
// placements, each run for a second, the first three on one core and the last on two:
//
// 1. Each task a process of its own, all at the default NORMAL policy: the fair scheduler shares
//    the core, and the short tasks, which sleep between their jobs, get ahead of the planner when
//    they wake.
// 2. The controller and the planner in one process with a single-threaded executor, as two
//    callbacks of one ROS 2 node: the controller waits behind 30 ms of planning.
// 3. The IMU driver and the controller made real-time, FIFO, the planner left NORMAL.
// 4. The planner moved to a second core.
//
// Each run is drawn as a chart from 200 to 250 ms, after the planner's third release: a column is
// 0.5 ms, '#' the task runs, '-' it is ready and waiting for the core, '.' it sleeps, '!' a
// deadline passed.
//
// Usage: processes_and_policies

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"

#include <iostream>
#include <memory>
#include <string>

namespace
{

using bitsim::real_t;
using bitsim::runtime::ConstantExecutionTime;
using bitsim::runtime::Executor;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::SchedulingPolicy;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::TaskConfig;

const real_t RUN_TIME = 1.0; // [s]
// The chart shows 200 to 250 ms, after the planner's third release: at 0 every thread starts level,
// and the fair scheduler has not yet had a chance to tell them apart
const real_t CHART_FROM = 0.200;  // [s]
const real_t CHART_TO = 0.250;    // [s]
const real_t CHART_STEP = 0.0005; // [s] a column of the chart

TaskConfig task(const std::string &name, const std::string &process, real_t period,
                real_t execution)
{
    TaskConfig config;
    config.name = name;
    config.process = process;
    config.period = period;
    config.execution = std::make_shared<ConstantExecutionTime>(execution);
    return config;
}

void add_tasks(StackSimulation &sim, const std::string &imu_process,
               const std::string &controller_process, const std::string &planner_process)
{
    sim.add_task(task("imu_driver", imu_process, 0.005, 0.0005));
    sim.add_task(task("controller", controller_process, 0.010, 0.002));
    sim.add_task(task("planner", planner_process, 0.100, 0.030));
}

// 1. A process each, NORMAL
StackReport all_normal()
{
    StackSimulation sim;
    sim.add_core({"core0"});
    for (const auto *name : {"drivers", "control", "navigation"})
    {
        ProcessConfig process;
        process.name = name;
        process.core = "core0";
        sim.add_process(process);
    }
    add_tasks(sim, "drivers", "control", "navigation");
    return sim.run(RUN_TIME);
}

// 2. The controller and the planner as two callbacks of one single-threaded node
StackReport one_node()
{
    StackSimulation sim;
    sim.add_core({"core0"});
    ProcessConfig drivers;
    drivers.name = "drivers";
    drivers.core = "core0";
    sim.add_process(drivers);
    ProcessConfig node;
    node.name = "robot_node";
    node.core = "core0";
    node.executor = Executor::SINGLE_THREADED;
    sim.add_process(node);
    add_tasks(sim, "drivers", "robot_node", "robot_node");
    return sim.run(RUN_TIME);
}

// 3. The drivers and the controller real-time, rate-monotonic, the planner NORMAL
StackReport real_time_control()
{
    StackSimulation sim;
    sim.add_core({"core0"});
    ProcessConfig drivers;
    drivers.name = "drivers";
    drivers.core = "core0";
    drivers.policy = SchedulingPolicy::FIFO;
    drivers.priority = 90;
    sim.add_process(drivers);
    ProcessConfig control = drivers;
    control.name = "control";
    control.priority = 80;
    sim.add_process(control);
    ProcessConfig navigation;
    navigation.name = "navigation";
    navigation.core = "core0";
    sim.add_process(navigation);
    add_tasks(sim, "drivers", "control", "navigation");
    return sim.run(RUN_TIME);
}

// 4. As 1, with the planner on a core of its own
StackReport two_cores()
{
    StackSimulation sim;
    sim.add_core({"core0"});
    sim.add_core({"core1"});
    for (const auto *name : {"drivers", "control"})
    {
        ProcessConfig process;
        process.name = name;
        process.core = "core0";
        sim.add_process(process);
    }
    ProcessConfig navigation;
    navigation.name = "navigation";
    navigation.core = "core1";
    sim.add_process(navigation);
    add_tasks(sim, "drivers", "control", "navigation");
    return sim.run(RUN_TIME);
}

void show(const std::string &title, const StackReport &report)
{
    std::cout << title << "\n\n"
              << report.chart({"imu_driver", "controller", "planner"}, CHART_FROM, CHART_TO,
                              CHART_STEP)
              << '\n'
              << report.summary() << '\n';
}

} // namespace

int main()
{
    show("1. A process each, all NORMAL, all on core0", all_normal());
    show("2. The controller and the planner in one single-threaded process, all on core0",
         one_node());
    show("3. The IMU driver and the controller FIFO, the planner NORMAL, all on core0",
         real_time_control());
    show("4. As 1, but on two cores: the IMU driver and the controller on core0, the planner on "
         "core1",
         two_cores());
    return 0;
}
