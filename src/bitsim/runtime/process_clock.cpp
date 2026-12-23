#include "bitsim/runtime/process_clock.h"

#include <algorithm>
#include <iterator>
#include <stdexcept>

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
    : pieces_{{0.0, config.offset, 1.0 + PPM * config.drift_ppm}}, jitter_(config.jitter)
{
}

real_t ProcessClock::at(real_t t) const
{
    const auto &piece = piece_at(t);
    return piece.offset + piece.rate * t;
}

real_t ProcessClock::read(real_t t, std::mt19937_64 &generator) const
{
    if (jitter_ <= 0.0)
    {
        return at(t);
    }
    return at(t) + std::normal_distribution<real_t>(0.0, jitter_)(generator);
}

real_t ProcessClock::when(real_t c) const
{
    const auto &piece = pieces_.back();
    return (c - piece.offset) / piece.rate;
}

void ProcessClock::correct(real_t t, const ClockCorrection &correction)
{
    const auto &last = pieces_.back();
    const auto rate = last.rate + PPM * correction.rate_ppm;
    if (t < last.from || !(rate > 0.0))
    {
        throw std::invalid_argument("ProcessClock: a correction before the last one, or one that "
                                    "would stop the clock");
    }
    // The clock shows its old reading plus the step at t, and runs at the new rate from there
    const auto offset = at(t) + correction.step - rate * t;
    if (t == last.from)
    {
        pieces_.back() = Piece{t, offset, rate};
    }
    else
    {
        pieces_.push_back(Piece{t, offset, rate});
    }
    corrections_.push_back(ClockCorrectionRecord{t, correction});
}

real_t ProcessClock::drift_ppm() const { return (pieces_.back().rate - 1.0) / PPM; }

// The last piece that starts at or before t; the first for a time before it
auto ProcessClock::piece_at(real_t t) const -> const Piece &
{
    const auto after =
        std::upper_bound(pieces_.begin(), pieces_.end(), t,
                         [](real_t time, const Piece &piece) { return time < piece.from; });
    return after == pieces_.begin() ? pieces_.front() : *std::prev(after);
}

} // namespace runtime
} // namespace bitsim
