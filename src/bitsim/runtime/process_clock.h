#ifndef BITSIM_RUNTIME_PROCESS_CLOCK_H
#define BITSIM_RUNTIME_PROCESS_CLOCK_H

#include "bitsim/bitsim_types.h"

#include <random>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief The clock of a process: c(t) = offset + (1 + drift) t + jitter, at the true time t
///
/// @details Each process reads its own clock. Its periodic tasks are released by it, and the
/// messages it publishes are stamped with it, so two processes whose clocks differ disagree on
/// when things happened, as on a real robot. The defaults are a perfect clock.
///
struct ClockConfig
{
    /// @brief What the clock reads at the true time 0 [s]
    real_t offset{0.0};

    /// @brief How much faster than the true time the clock runs, in parts per million
    real_t drift_ppm{0.0};

    /// @brief The standard deviation of the noise on each reading [s]
    real_t jitter{0.0};
};

///
/// @ingroup bitsim_runtime
/// @brief The clock of a process in a StackSimulation, as a function of the simulation's true time
///
/// @details Clock is what an application reads the time through, and waits with. A ProcessClock
/// is not one: a StackSimulation never waits, it moves from event to event, so it needs to ask
/// what a process's clock shows at a true time, and when it will show a time, which a Clock does
/// not say.
///
class ProcessClock
{
  public:
    explicit ProcessClock(const ClockConfig &config);

    ///
    /// @brief What the clock shows at the true time t, without noise [s]
    ///
    real_t at(real_t t) const noexcept { return offset_ + rate_ * t; }

    ///
    /// @brief A reading of the clock at the true time t, with its noise [s]
    ///
    real_t read(real_t t, std::mt19937_64 &generator) const;

    ///
    /// @brief The true time at which the clock shows c [s]
    ///
    real_t when(real_t c) const noexcept { return (c - offset_) / rate_; }

  private:
    real_t offset_;
    // the clock's seconds in a true second
    real_t rate_;
    real_t jitter_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_PROCESS_CLOCK_H
