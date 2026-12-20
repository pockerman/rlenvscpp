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
// Each run is drawn as a chart of the first 50 ms: a column is 0.5 ms, '#' the task runs, '-' it
// has a job released and waiting for the core, '.' it has nothing to do, '!' a deadline passed.
//
// Usage: task_scheduling [--trace <file>]
//
// --trace writes the trace of the second run, every release, start, preemption, resumption, finish
// and missed deadline, to a CSV file.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/execution_time.h"
#include "bitsim/runtime/stack_report.h"
#include "bitsim/runtime/stack_simulation.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>

namespace
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::runtime::ExecutionTime;
using bitsim::runtime::StackReport;
using bitsim::runtime::StackSimulation;
using bitsim::runtime::TaskConfig;
using bitsim::runtime::TraceEventType;

const std::string CORE = "core0";
const real_t RUN_TIME = 1.0;      // [s]
const real_t CHART_END = 0.050;   // [s] of the run in the chart
const real_t CHART_STEP = 0.0005; // [s] a column of the chart

struct Priorities
{
    int imu_driver;
    int controller;
    int planner;
};

TaskConfig task(const std::string &name, real_t period, real_t execution, int priority)
{
    TaskConfig config;
    config.name = name;
    config.core = CORE;
    config.period = period;
    config.priority = priority;
    config.execution = ExecutionTime::constant(execution);
    return config;
}

StackReport run(const Priorities &priorities)
{
    StackSimulation sim;
    sim.add_core({CORE});
    sim.add_task(task("imu_driver", 0.005, 0.0005, priorities.imu_driver));
    sim.add_task(task("controller", 0.010, 0.002, priorities.controller));
    sim.add_task(task("planner", 0.100, 0.030, priorities.planner));
    return sim.run(RUN_TIME);
}

// What a task is doing from a time on
enum class State
{
    IDLE,
    WAITING,
    RUNNING
};

// The times a task's state changed, and its deadline misses, from the trace
struct Timeline
{
    std::vector<std::pair<real_t, State>> changes{{0.0, State::IDLE}};
    std::vector<real_t> misses;

    State at(real_t t) const
    {
        State state = State::IDLE;
        for (const auto &[time, next] : changes)
        {
            if (time > t)
            {
                break;
            }
            state = next;
        }
        return state;
    }
};

std::map<std::string, Timeline> timelines(const StackReport &report)
{
    std::map<std::string, Timeline> lines;
    std::map<std::string, uint_t> n_pending;
    for (const auto &event : report.trace)
    {
        auto &line = lines[event.task];
        auto &pending = n_pending[event.task];
        switch (event.type)
        {
        case TraceEventType::RELEASE:
            if (pending++ == 0)
            {
                line.changes.emplace_back(event.time, State::WAITING);
            }
            break;
        case TraceEventType::START:
        case TraceEventType::RESUME:
            line.changes.emplace_back(event.time, State::RUNNING);
            break;
        case TraceEventType::PREEMPT:
            line.changes.emplace_back(event.time, State::WAITING);
            break;
        case TraceEventType::FINISH:
            line.changes.emplace_back(event.time, --pending > 0 ? State::WAITING : State::IDLE);
            break;
        case TraceEventType::DEADLINE_MISS:
        default:
            line.misses.push_back(event.time);
            break;
        }
    }
    return lines;
}

void draw_chart(const StackReport &report)
{
    const auto lines = timelines(report);
    const auto n_columns = static_cast<int>(std::lround(CHART_END / CHART_STEP));

    // A mark every 5 ms
    std::cout << std::left << std::setw(13) << "t [ms]";
    for (int column = 0; column < n_columns; column += 10)
    {
        std::cout << std::left << std::setw(10) << static_cast<int>(column * CHART_STEP * 1000.0);
    }
    std::cout << std::right << '\n';

    // The column a time falls in; the small margin keeps a time on a column's edge in that column
    const auto column_of = [](real_t time)
    { return static_cast<int>(std::floor(time / CHART_STEP + 1.0e-9)); };

    for (const auto &name : {"imu_driver", "controller", "planner"})
    {
        const auto &line = lines.at(name);
        std::cout << std::left << std::setw(13) << name << std::right;
        for (int column = 0; column < n_columns; ++column)
        {
            bool missed = false;
            for (const real_t time : line.misses)
            {
                missed = missed || column_of(time) == column;
            }
            const State state = line.at((column + 0.5) * CHART_STEP);
            std::cout << (missed                    ? '!'
                          : state == State::RUNNING ? '#'
                          : state == State::WAITING ? '-'
                                                    : '.');
        }
        std::cout << '\n';
    }
}

void show(const std::string &title, const StackReport &report)
{
    std::cout << title << "\n\n";
    draw_chart(report);
    std::cout << '\n' << report.summary() << '\n';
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
