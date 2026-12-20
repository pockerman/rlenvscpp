#ifndef BITSIM_RUNTIME_CORE_CONFIG_H
#define BITSIM_RUNTIME_CORE_CONFIG_H

#include "bitsim/bitsim_types.h"

#include <string>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A core of the robot's computer
///
/// @details NORMAL threads are scheduled as Linux's fair scheduler, CFS, schedules them: each
/// accumulates a virtual runtime, its time on the core weighted by its nice value, and the thread
/// with the least runs. It runs for its share of the latency, weighted, but at least the minimum
/// granularity. A thread that wakes from sleep is placed half a latency behind the others, and
/// preempts the running thread if its virtual runtime is behind by more than the wakeup
/// granularity. The defaults are those of Linux before 6.6.
///
struct CoreConfig
{
    std::string name;

    /// @brief The time slice of ROUND_ROBIN threads [s]; Linux's default is 100 ms
    real_t round_robin_slice{0.1};

    /// @brief The period in which every ready NORMAL thread runs once [s]
    real_t normal_latency{0.006};

    /// @brief The shortest slice of a NORMAL thread [s]
    real_t normal_min_granularity{0.00075};

    /// @brief How far behind in virtual runtime a waking NORMAL thread must be to preempt the
    /// running one [s]
    real_t normal_wakeup_granularity{0.001};
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_CORE_CONFIG_H
