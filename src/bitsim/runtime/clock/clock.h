#ifndef BITSIM_RUNTIME_CLOCK_CLOCK_H
#define BITSIM_RUNTIME_CLOCK_CLOCK_H

#include "bitsim/bitsim_types.h"

#include <chrono>
#include <functional>
#include <optional>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief Time as a robot application sees it, in seconds
///
/// @details An application reads the time and waits only through a Clock, so it does not know
/// whether it runs in a simulation or on a board: in a simulation, waiting steps the simulation
/// (SimulationClock); on a board, it sleeps (RealTimeClock). A Runner does the waiting; the
/// application only reads now().
///
class Clock
{
  public:
    virtual ~Clock() = default;

    ///
    /// @brief The time now [s]
    ///
    virtual real_t now() const = 0;

    ///
    /// @brief Return once the time is t [s]; return at once if it already is
    ///
    virtual void wait_until(real_t t) = 0;
};

///
/// @ingroup bitsim_runtime
/// @brief The time of a simulation: waiting steps the simulation
///
/// @details The simulation moves in steps of step_size seconds, and wait_until(t) takes as many as
/// it needs for the time to reach t: the time is always a whole number of steps, the first one
/// at or after t. The stepper does a step: for a Chrono simulation, it steps the robot's motors
/// and then the system.
///
/// By default the simulation runs as fast as it can. With a real-time factor it keeps pace with
/// the wall clock, for live inputs such as a camera stream: a factor of 1 is real time, 2 twice as
/// fast. The pace is kept from the first wait_until() on.
///
class SimulationClock final : public Clock
{
  public:
    ///
    /// @brief Does one step of the simulation, of dt seconds
    ///
    using Stepper = std::function<void(real_t dt)>;

    ///
    /// @param step_size The size of a step [s], positive
    /// @param stepper What does a step
    /// @param real_time_factor How fast to run against the wall clock; 0 for as fast as possible
    /// @throws std::invalid_argument for a step size that is not positive, no stepper, or a
    /// negative factor
    ///
    SimulationClock(real_t step_size, Stepper stepper, real_t real_time_factor = 0.0);

    real_t now() const override { return step_size_ * static_cast<real_t>(n_steps_); }

    void wait_until(real_t t) override;

    real_t step_size() const noexcept { return step_size_; }

    ///
    /// @brief How many steps the simulation has taken
    ///
    uint_t n_steps() const noexcept { return n_steps_; }

    real_t real_time_factor() const noexcept { return real_time_factor_; }

  private:
    real_t step_size_;
    Stepper stepper_;
    real_t real_time_factor_;
    uint_t n_steps_{0};

    // Where the pace starts, the first time wait_until() is called
    std::optional<std::chrono::steady_clock::time_point> wall_start_;
    real_t sim_start_{0.0};
};

///
/// @ingroup bitsim_runtime
/// @brief The wall clock, for an application on a board: waiting sleeps
///
/// @details The time is 0 when the clock is made, or restarted. When asked to wait for a time that
/// has already passed, the caller is late: the clock counts it as an overrun and keeps the
/// largest lateness, which says whether the board keeps up with the application's rates.
///
class RealTimeClock final : public Clock
{
  public:
    RealTimeClock();

    real_t now() const override;

    void wait_until(real_t t) override;

    ///
    /// @brief Start the time from 0 again, and forget the overruns
    ///
    void restart();

    ///
    /// @brief How many times wait_until() was called for a time that had passed
    ///
    uint_t n_overruns() const noexcept { return n_overruns_; }

    ///
    /// @brief The most wait_until() was called after its time [s]
    ///
    real_t max_lateness() const noexcept { return max_lateness_; }

  private:
    std::chrono::steady_clock::time_point start_;
    uint_t n_overruns_{0};
    real_t max_lateness_{0.0};
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_CLOCK_CLOCK_H
