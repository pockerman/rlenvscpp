#include "bitsim/runtime/stack_report.h"
#include "bitsim/maths/math_utils.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace runtime
{

std::string to_string(TraceEventType type)
{
    // In the order of TraceEventType
    static const std::array<std::string, 10> names{"release", "start",         "preempt", "resume",
                                                   "finish",  "deadline_miss", "publish", "deliver",
                                                   "drop",    "loss"};
    return names.at(static_cast<uint_t>(type));
}

std::string to_string(TaskState state)
{
    // In the order of TaskState
    static const std::array<std::string, 3> names{"sleeping", "ready", "running"};
    return names.at(static_cast<uint_t>(state));
}

namespace
{
// The percentile of a chain's latencies and ages the summary shows
const auto SUMMARY_PERCENTILE = 0.95;

// The least, the largest and the mean of values; 0 for none
real_t min_of(const std::vector<real_t> &values)
{
    return values.empty() ? 0.0 : maths::min(values);
}

real_t max_of(const std::vector<real_t> &values)
{
    return values.empty() ? 0.0 : maths::max(values);
}

real_t mean_of(const std::vector<real_t> &values)
{
    return values.empty() ? 0.0 : maths::mean(values);
}

// The value a fraction p of values do not exceed, by the nearest rank; 0 for none
real_t percentile_of(std::vector<real_t> values, real_t p)
{
    if (values.empty())
    {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    const auto rank = static_cast<uint_t>(
        std::ceil(std::clamp(p, 0.0, 1.0) * static_cast<real_t>(values.size())));
    return values[rank == 0 ? 0 : rank - 1];
}
// The summary's table of the topics; none without topics
std::string topic_table(const std::vector<TopicStats> &topics)
{
    if (topics.empty())
    {
        return {};
    }
    std::ostringstream text;
    text << std::fixed << std::setprecision(3)
         << "\ntopic                published  delivered  lost  dropped   latency [ms]: max"
            "   age [ms]: mean     max\n";
    for (const auto &stats : topics)
    {
        text << std::left << std::setw(20) << stats.name << std::right << std::setw(11)
             << stats.n_published << std::setw(11) << stats.n_delivered << std::setw(6)
             << stats.n_lost << std::setw(9) << stats.n_dropped << std::setw(21)
             << 1000.0 * stats.max_latency() << std::setw(17) << 1000.0 * stats.mean_age() << ' '
             << std::setw(7) << 1000.0 * stats.max_age() << '\n';
    }
    return text.str();
}

// The summary's table of the chains; none without chains
std::string chain_table(const std::vector<ChainStats> &chains)
{
    if (chains.empty())
    {
        return {};
    }
    std::ostringstream text;
    text << std::fixed << std::setprecision(3)
         << "\nchain                readings  ends   latency [ms]: mean     p95     max"
            "   age [ms]: mean     p95     max\n";
    for (const auto &stats : chains)
    {
        text << std::left << std::setw(20) << stats.name << std::right << std::setw(10)
             << stats.n_entered << std::setw(6) << stats.n_ends << std::setw(20)
             << 1000.0 * stats.mean_latency() << ' ' << std::setw(7)
             << 1000.0 * stats.latency_percentile(SUMMARY_PERCENTILE) << ' ' << std::setw(7)
             << 1000.0 * stats.max_latency() << std::setw(17) << 1000.0 * stats.mean_age() << ' '
             << std::setw(7) << 1000.0 * stats.age_percentile(SUMMARY_PERCENTILE) << ' '
             << std::setw(7) << 1000.0 * stats.max_age() << '\n';
    }
    return text.str();
}

// The summary's table of the processes' clocks at the end of the run; none if no clock was
// corrected
std::string clock_table(const std::vector<ProcessStats> &processes, real_t duration)
{
    const auto corrected =
        std::any_of(processes.begin(), processes.end(),
                    [](const ProcessStats &stats) { return !stats.clock.corrections().empty(); });
    if (!corrected)
    {
        return {};
    }
    std::ostringstream text;
    text << std::fixed << std::setprecision(3)
         << "\nprocess         corrections   drift [ppm]   error at the end [ms]\n";
    for (const auto &stats : processes)
    {
        text << std::left << std::setw(15) << stats.name << std::right << std::setw(12)
             << stats.clock.corrections().size() << std::setw(14) << stats.clock.drift_ppm()
             << std::setw(24) << 1000.0 * (stats.clock.at(duration) - duration) << '\n';
    }
    return text.str();
}

} // namespace

ProcessStats::ProcessStats(std::string name, std::string core, ProcessClock clock)
    : name(std::move(name)), core(std::move(core)), clock(std::move(clock))
{
}

real_t TaskStats::min_response() const { return min_of(response_times); }

real_t TaskStats::mean_response() const { return mean_of(response_times); }

real_t TaskStats::max_response() const { return max_of(response_times); }

real_t TaskStats::response_percentile(real_t p) const { return percentile_of(response_times, p); }

real_t TaskStats::max_start_delay() const { return max_of(start_delays); }

real_t ChainStats::mean_latency() const { return mean_of(latencies); }

real_t ChainStats::max_latency() const { return max_of(latencies); }

real_t ChainStats::mean_age() const { return mean_of(ages); }

real_t ChainStats::max_age() const { return max_of(ages); }

real_t ChainStats::latency_percentile(real_t p) const { return percentile_of(latencies, p); }

real_t ChainStats::age_percentile(real_t p) const { return percentile_of(ages, p); }

real_t TopicStats::max_latency() const { return max_of(latencies); }

real_t TopicStats::max_age() const { return max_of(ages); }

real_t TopicStats::mean_age() const { return mean_of(ages); }

real_t TaskStats::mean_input_age(const std::string &topic) const
{
    const auto found = input_ages.find(topic);
    return found == input_ages.end() ? 0.0 : mean_of(found->second);
}

real_t TaskStats::max_input_age(const std::string &topic) const
{
    const auto found = input_ages.find(topic);
    return found == input_ages.end() ? 0.0 : max_of(found->second);
}

const TopicStats &StackReport::topic(const std::string &name) const
{
    const auto it = std::find_if(topics.begin(), topics.end(),
                                 [&](const TopicStats &stats) { return stats.name == name; });
    if (it == topics.end())
    {
        throw std::out_of_range("StackReport: no topic " + name);
    }
    return *it;
}

const ChainStats &StackReport::chain(const std::string &name) const
{
    const auto it = std::find_if(chains.begin(), chains.end(),
                                 [&](const ChainStats &stats) { return stats.name == name; });
    if (it == chains.end())
    {
        throw std::out_of_range("StackReport: no chain " + name);
    }
    return *it;
}

const ProcessStats &StackReport::process(const std::string &name) const
{
    const auto it = std::find_if(processes.begin(), processes.end(),
                                 [&](const ProcessStats &stats) { return stats.name == name; });
    if (it == processes.end())
    {
        throw std::out_of_range("StackReport: no process " + name);
    }
    return *it;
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

std::vector<StateChange> StackReport::timeline(const std::string &name) const
{
    task(name);
    if (trace.empty() && duration > 0.0)
    {
        throw std::logic_error("StackReport: the simulation kept no trace to make a timeline from");
    }
    std::vector<StateChange> changes{{0.0, TaskState::SLEEPING}};
    uint_t n_pending = 0;
    const auto change = [&](real_t time, TaskState state)
    {
        if (changes.back().state == state)
        {
            return;
        }
        if (changes.back().time == time)
        {
            changes.back().state = state;
        }
        else
        {
            changes.push_back({time, state});
        }
    };
    for (const auto &event : trace)
    {
        if (event.task != name)
        {
            continue;
        }
        switch (event.type)
        {
        case TraceEventType::RELEASE:
            if (n_pending++ == 0)
            {
                change(event.time, TaskState::READY);
            }
            break;
        case TraceEventType::START:
        case TraceEventType::RESUME:
            change(event.time, TaskState::RUNNING);
            break;
        case TraceEventType::PREEMPT:
            change(event.time, TaskState::READY);
            break;
        case TraceEventType::FINISH:
            change(event.time, --n_pending > 0 ? TaskState::READY : TaskState::SLEEPING);
            break;
        case TraceEventType::DEADLINE_MISS:
        default:
            break;
        }
    }
    return changes;
}

TaskState StackReport::state_at(const std::string &name, real_t t) const
{
    TaskState state = TaskState::SLEEPING;
    for (const auto &change : timeline(name))
    {
        if (change.time > t)
        {
            break;
        }
        state = change.state;
    }
    return state;
}

void StackReport::write_trace(const std::filesystem::path &filename) const
{
    // A plain stream, to the nanosecond, the simulation's resolution, until CSVWriter can: see
    // issue #406
    std::ofstream file(filename);
    if (!file)
    {
        throw std::runtime_error("StackReport: cannot write " + filename.string());
    }
    file << "time,event,task,job,process,core,topic\n" << std::fixed << std::setprecision(9);
    for (const auto &event : trace)
    {
        file << event.time << ',' << to_string(event.type) << ',' << event.task << ',' << event.job
             << ',' << event.process << ',' << event.core << ',' << event.topic << '\n';
    }
}

std::string StackReport::chart(const std::vector<std::string> &names, real_t from, real_t to,
                               real_t step) const
{
    // The column a time falls in; the small margin keeps a time on a column's edge in that column
    const auto column_of = [from, step](real_t time)
    { return static_cast<int_t>(std::floor((time - from) / step + 1.0e-9)); };
    const int_t n_columns = static_cast<int_t>(std::lround((to - from) / step));
    // In the order of TaskState
    static const std::array<char, 3> marks{'.', '-', '#'};

    // Each line labelled with its task and its core
    std::vector<std::string> labels;
    uint_t width = 6;
    for (const auto &name : names)
    {
        labels.push_back(name + " (" + task(name).core + ")");
        width = std::max<uint_t>(width, labels.back().size());
    }
    width += 2;

    std::ostringstream text;
    text << std::left << std::setw(static_cast<int>(width)) << "t [ms]";
    for (int_t column = 0; column < n_columns; column += 10)
    {
        text << std::setw(10) << static_cast<int_t>(std::lround((from + column * step) * 1000.0));
    }
    text << '\n';

    for (uint_t i = 0; i < names.size(); ++i)
    {
        const auto &name = names[i];
        // The state in the middle of each column, walking along the timeline once
        const auto changes = timeline(name);
        uint_t next = 0;
        TaskState state = TaskState::SLEEPING;
        std::vector<char> line(static_cast<uint_t>(n_columns));
        for (int_t column = 0; column < n_columns; ++column)
        {
            const real_t middle = from + (column + 0.5) * step;
            while (next < changes.size() && changes[next].time <= middle)
            {
                state = changes[next++].state;
            }
            line[static_cast<uint_t>(column)] = marks.at(static_cast<uint_t>(state));
        }
        for (const auto &event : trace)
        {
            const int_t column = column_of(event.time);
            if (event.task == name && event.type == TraceEventType::DEADLINE_MISS && column >= 0 &&
                column < n_columns)
            {
                line[static_cast<uint_t>(column)] = '!';
            }
        }
        text << std::setw(static_cast<int>(width)) << labels[i]
             << std::string(line.begin(), line.end()) << '\n';
    }
    return text.str();
}

std::string StackReport::summary() const
{
    // A space before each column of times keeps them apart when one passes 1000 ms
    std::ostringstream text;
    text << std::fixed << std::setprecision(2) << "The run: " << duration << " s\n\n"
         << "task                 process         core       jobs  done  late   response [ms]: min"
            "    mean     max     cpu [%]\n";
    for (const auto &stats : tasks)
    {
        text << std::left << std::setw(20) << stats.name << ' ' << std::setw(15) << stats.process
             << ' ' << std::setw(10) << stats.core << std::right << std::setw(5) << stats.n_released
             << std::setw(6) << stats.n_finished << std::setw(6) << stats.n_deadline_misses
             << std::setprecision(3) << std::setw(22) << 1000.0 * stats.min_response() << ' '
             << std::setw(7) << 1000.0 * stats.mean_response() << ' ' << std::setw(7)
             << 1000.0 * stats.max_response() << std::setprecision(1) << std::setw(12)
             << (duration > 0.0 ? 100.0 * stats.cpu_time / duration : 0.0) << '\n';
    }
    text << "\ncore       load [%]  context switches\n";
    for (const auto &stats : cores)
    {
        text << std::left << std::setw(10) << stats.name << std::right << std::setw(9)
             << 100.0 * load(stats.name) << std::setw(18) << stats.n_context_switches << '\n';
    }
    text << topic_table(topics) << chain_table(chains) << clock_table(processes, duration);
    return text.str();
}

} // namespace runtime
} // namespace bitsim
