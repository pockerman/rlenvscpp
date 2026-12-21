#ifndef BITSIM_RUNTIME_IMPL_STACK_TIME_H
#define BITSIM_RUNTIME_IMPL_STACK_TIME_H

#include "bitsim/bitsim_types.h"

#include <cmath>
#include <cstdint>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief A StackSimulation's time, in whole nanoseconds
///
using Time = std::int64_t;

inline constexpr real_t NANOSECONDS = 1.0e9;

inline Time to_time(real_t seconds)
{
    return static_cast<Time>(std::llround(seconds * NANOSECONDS));
}

inline real_t to_seconds(Time time) { return static_cast<real_t>(time) / NANOSECONDS; }

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_STACK_TIME_H
