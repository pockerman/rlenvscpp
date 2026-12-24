#include "bitsim/runtime/clock/clock.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <thread>

namespace bitsim
{
namespace runtime
{

namespace
{

std::chrono::steady_clock::duration to_duration(real_t seconds)
{
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<real_t>(seconds));
}

} // namespace

SimulationClock::SimulationClock(real_t step_size, Stepper stepper, real_t real_time_factor)
    : step_size_(step_size), stepper_(std::move(stepper)), real_time_factor_(real_time_factor)
{
    if (!(step_size_ > 0.0))
    {
        throw std::invalid_argument("SimulationClock: the step size must be positive");
    }
    if (!stepper_)
    {
        throw std::invalid_argument("SimulationClock: no stepper");
    }
    if (!(real_time_factor_ >= 0.0))
    {
        throw std::invalid_argument("SimulationClock: the real-time factor must not be negative");
    }
}

void SimulationClock::wait_until(real_t t)
{
    if (real_time_factor_ > 0.0 && !wall_start_)
    {
        wall_start_ = std::chrono::steady_clock::now();
        sim_start_ = now();
    }

    // A tolerance, so that a time a rounding error past a step does not take one more step
    const real_t tolerance = 1.0e-6 * step_size_;
    while (now() < t - tolerance)
    {
        stepper_(step_size_);
        ++n_steps_;
    }

    if (real_time_factor_ > 0.0)
    {
        std::this_thread::sleep_until(*wall_start_ +
                                      to_duration((now() - sim_start_) / real_time_factor_));
    }
}

RealTimeClock::RealTimeClock() : start_(std::chrono::steady_clock::now()) {}

real_t RealTimeClock::now() const
{
    return std::chrono::duration<real_t>(std::chrono::steady_clock::now() - start_).count();
}

void RealTimeClock::wait_until(real_t t)
{
    const real_t lateness = now() - t;
    if (lateness > 0.0)
    {
        ++n_overruns_;
        max_lateness_ = std::max(max_lateness_, lateness);
        return;
    }
    std::this_thread::sleep_until(start_ + to_duration(t));
}

void RealTimeClock::restart()
{
    start_ = std::chrono::steady_clock::now();
    n_overruns_ = 0;
    max_lateness_ = 0.0;
}

} // namespace runtime
} // namespace bitsim
