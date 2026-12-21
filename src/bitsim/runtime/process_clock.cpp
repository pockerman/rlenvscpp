#include "bitsim/runtime/process_clock.h"

namespace bitsim
{
namespace runtime
{

namespace
{
// Parts in a part per million
constexpr real_t PPM = 1.0e-6;
} // namespace

ProcessClock::ProcessClock(const ClockConfig &config)
    : offset_(config.offset), rate_(1.0 + PPM * config.drift_ppm), jitter_(config.jitter)
{
}

real_t ProcessClock::read(real_t t, std::mt19937_64 &generator) const
{
    if (jitter_ <= 0.0)
    {
        return at(t);
    }
    return at(t) + std::normal_distribution<real_t>(0.0, jitter_)(generator);
}

} // namespace runtime
} // namespace bitsim
