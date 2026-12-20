// Scheduling a robot's tasks on one core.
//
// Three tasks share a core: an IMU driver every 5 ms that computes for 0.5 ms, a controller every
// 10 ms that computes for 2 ms, and a planner every 100 ms that computes for 30 ms. A
// StackSimulation runs them for a second, scheduled as Linux schedules real-time threads, and
// reports when every job ran and how long each task took to respond.
//
// First with rate-monotonic priorities, the shorter the period the higher the priority: every
// deadline is met, and the worst response times are those response-time analysis gives by hand,
// 0.5, 2.5 and 44.5 ms. Then with the planner above the controller: the controller waits behind 30
// ms of planning and misses its deadlines, although the core is no busier.
//
// Each run is drawn as a chart of the first 50 ms from the report's task states: a column is
// 0.5 ms, '#' the task runs, '-' it is ready, a job released and waiting for the core, '.' it
// sleeps, with nothing to do, '!' a deadline passed. Each task is a process of its own, its thread
// FIFO at the task's priority.
//
// Usage: task_scheduling [--trace <file>]
//
// --trace writes the trace of the second run, every release, start, preemption, resumption, finish
// and missed deadline, to a CSV file.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/execution_time_models.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"

#include <iostream>
#include <string>

namespace
{

using bitsim::real_t;
using bitsim::runtime::ConstantExecutionTime;
using bitsim::runtime::ProcessConfig;
using bitsim::runtime::SchedulingPolicy;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::TaskConfig;

const std::string CORE = "core0";
const real_t RUN_TIME = 1.0;      // [s]
const real_t CHART_END = 0.050;   // [s] of the run in the chart
const real_t CHART_STEP = 0.0005; // [s] a column of the chart

struct Priorities
{
    bitsim::int_t imu_driver;
    bitsim::int_t controller;
    bitsim::int_t planner;
};

// A task in a process of its own, whose thread is FIFO at the priority
TaskConfig task(StackSimulation &sim, const std::string &name, real_t period, real_t execution,
                bitsim::int_t priority)
{
    ProcessConfig process;
    process.name = name;
    process.core = CORE;
    process.policy = SchedulingPolicy::FIFO;
    process.priority = priority;
    sim.add_process(process);

    TaskConfig config;
    config.name = name;
    config.process = name;
    config.period = period;
    config.execution = std::make_shared<ConstantExecutionTime>(execution);
    return config;
}

StackReport run(const Priorities &priorities)
{
    StackSimulation sim;
    sim.add_core({CORE});
    sim.add_task(task(sim, "imu_driver", 0.005, 0.0005, priorities.imu_driver));
    sim.add_task(task(sim, "controller", 0.010, 0.002, priorities.controller));
    sim.add_task(task(sim, "planner", 0.100, 0.030, priorities.planner));
    return sim.run(RUN_TIME);
}

void show(const std::string &title, const StackReport &report)
{
    std::cout << title << "\n\n"
              << report.chart({"imu_driver", "controller", "planner"}, 0.0, CHART_END, CHART_STEP)
              << '\n'
              << report.summary() << '\n';
}

} // namespace

int main(int argc, char **argv)
{
    std::string trace;
    for (int i = 1; i < argc; ++i)
    {
        const std::string option = argv[i];
        if (option == "--trace" && i + 1 < argc)
        {
            trace = argv[++i];
        }
        else
        {
            std::cerr << "Usage: task_scheduling [--trace <file>]\n";
            return 1;
        }
    }

    std::cout << "Three tasks on one core: utilisation 0.5/5 + 2/10 + 30/100 = 0.6\n\n";

    const auto rate_monotonic = run({3, 2, 1});
    show("1. Rate-monotonic priorities: imu_driver 3, controller 2, planner 1", rate_monotonic);

    const auto planner_first = run({3, 1, 2});
    show("2. The planner above the controller: imu_driver 3, planner 2, controller 1",
         planner_first);

    if (!trace.empty())
    {
        planner_first.write_trace(trace);
        std::cout << "The trace of the second run is in " << trace << '\n';
    }
    return 0;
}
