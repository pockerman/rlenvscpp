#include "bitsim/runtime/stack_report.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>
#include <stdexcept>

namespace bitsim
{
namespace runtime
{

std::string to_string(TraceEventType type)
{
    switch (type)
    {
    case TraceEventType::RELEASE:
        return "release";
    case TraceEventType::START:
        return "start";
    case TraceEventType::PREEMPT:
        return "preempt";
    case TraceEventType::RESUME:
        return "resume";
    case TraceEventType::FINISH:
        return "finish";
    case TraceEventType::DEADLINE_MISS:
    default:
        return "deadline_miss";
    }
}

real_t TaskStats::min_response() const
{
    return response_times.empty() ? 0.0
                                  : *std::min_element(response_times.begin(), response_times.end());
}

real_t TaskStats::mean_response() const
{
    return response_times.empty()
               ? 0.0
               : std::accumulate(response_times.begin(), response_times.end(), 0.0) /
                     static_cast<real_t>(response_times.size());
}

real_t TaskStats::max_response() const
{
    return response_times.empty() ? 0.0
                                  : *std::max_element(response_times.begin(), response_times.end());
}

real_t TaskStats::response_percentile(real_t p) const
{
    if (response_times.empty())
    {
        return 0.0;
    }
    auto sorted = response_times;
    std::sort(sorted.begin(), sorted.end());
    const auto rank = static_cast<std::size_t>(
        std::ceil(std::clamp(p, 0.0, 1.0) * static_cast<real_t>(sorted.size())));
    return sorted[rank == 0 ? 0 : rank - 1];
}

real_t TaskStats::max_start_delay() const
{
    return start_delays.empty() ? 0.0 : *std::max_element(start_delays.begin(), start_delays.end());
}

const TaskStats &StackReport::task(const std::string &name) const
{
    const auto it = std::find_if(tasks.begin(), tasks.end(),
                                 [&](const TaskStats &stats) { return stats.name == name; });
    if (it == tasks.end())
    {
        throw std::out_of_range("StackReport: no task " + name);
    }
    return *it;
}

const CoreStats &StackReport::core(const std::string &name) const
{
    const auto it = std::find_if(cores.begin(), cores.end(),
                                 [&](const CoreStats &stats) { return stats.name == name; });
    if (it == cores.end())
    {
        throw std::out_of_range("StackReport: no core " + name);
    }
    return *it;
}

real_t StackReport::load(const std::string &name) const
{
    return duration > 0.0 ? core(name).busy_time / duration : 0.0;
}

void StackReport::write_trace(const std::string &filename) const
{
    // Times to the nanosecond, the simulation's resolution
    std::ofstream file(filename);
    if (!file)
    {
        throw std::runtime_error("StackReport: cannot write " + filename);
    }
    file << "time,event,task,job,core\n" << std::fixed << std::setprecision(9);
    for (const auto &event : trace)
    {
        file << event.time << ',' << to_string(event.type) << ',' << event.task << ',' << event.job
             << ',' << event.core << '\n';
    }
}

std::string StackReport::summary() const
{
    std::ostringstream text;
    text << std::fixed << std::setprecision(2) << "The run: " << duration << " s\n\n"
         << "task                 core       jobs  done  late   response [ms]: min    mean     max"
            "     cpu [%]\n";
    for (const auto &stats : tasks)
    {
        text << std::left << std::setw(20) << stats.name << ' ' << std::setw(10) << stats.core
             << std::right << std::setw(5) << stats.n_released << std::setw(6) << stats.n_finished
             << std::setw(6) << stats.n_deadline_misses << std::setprecision(3) << std::setw(22)
             << 1000.0 * stats.min_response() << std::setw(8) << 1000.0 * stats.mean_response()
             << std::setw(8) << 1000.0 * stats.max_response() << std::setprecision(1)
             << std::setw(12) << (duration > 0.0 ? 100.0 * stats.cpu_time / duration : 0.0) << '\n';
    }
    text << "\ncore       load [%]  context switches\n";
    for (const auto &stats : cores)
    {
        text << std::left << std::setw(10) << stats.name << std::right << std::setw(9)
             << 100.0 * load(stats.name) << std::setw(18) << stats.n_context_switches << '\n';
    }
    return text.str();
}

} // namespace runtime
} // namespace bitsim
