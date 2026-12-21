#include "bitsim/runtime/impl/stack_scheduling.h"

#include <array>

namespace bitsim
{
namespace runtime
{
namespace impl
{

namespace
{

// The weight of a NORMAL thread by its nice value, from -20 to 19: Linux's sched_prio_to_weight,
// in kernel/sched/core.c. Nice 0 weighs 1024 and each step about 1.25 times, so that one step of
// nice moves about 10 % of the CPU between two competing threads. The values are copied, not
// computed, so that the shares are the kernel's
constexpr std::array<Time, 40> NICE_TO_WEIGHT{
    88761, 71755, 56483, 46273, 36291, 29154, 23254, 18705, 14949, 11916, 9548, 7620, 6100, 4904,
    3906,  3121,  2501,  1991,  1586,  1277,  1024,  820,   655,   526,   423,  335,  272,  215,
    172,   137,   110,   87,    70,    56,    45,    36,    29,    23,    18,   15};

} // namespace

Time weight_of(int_t nice) { return NICE_TO_WEIGHT.at(static_cast<uint_t>(nice - MIN_NICE)); }

Process::Process(const ProcessConfig &config, uint_t core)
    : config(config), core(core), clock(config.clock)
{
}

Thread::Thread(const Process &process, uint_t process_index, int_t priority, Time slice)
    : process(process_index), core(process.core), policy(process.config.policy), priority(priority),
      weight(weight_of(process.config.nice)), slice_left(slice)
{
}

Core::Core(const CoreConfig &config)
    : config(config), round_robin_slice(to_time(config.round_robin_slice)),
      latency(to_time(config.normal_latency)),
      min_granularity(to_time(config.normal_min_granularity)),
      wakeup_granularity(to_time(config.normal_wakeup_granularity))
{
    stats.name = config.name;
}

Task::Task(const TaskConfig &config, std::shared_ptr<TaskBase> code, uint_t process, uint_t thread,
           const std::string &core)
    : config(config), code(std::move(code)), process(process), thread(thread),
      periodic(config.period > 0.0),
      deadline(config.deadline == 0.0 ? to_time(config.period) : to_time(config.deadline))
{
    stats.name = config.name;
    stats.process = config.process;
    stats.core = core;
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
