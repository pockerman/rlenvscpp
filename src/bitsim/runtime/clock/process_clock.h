#ifndef BITSIM_RUNTIME_CLOCK_PROCESS_CLOCK_H
#define BITSIM_RUNTIME_CLOCK_PROCESS_CLOCK_H

#include "bitsim/bitsim_types.h"

#include <random>
#include <vector>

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
/// @brief A correction of a process's clock, as a synchronisation task makes it
///
/// @details The clock jumps by the step and from then on runs faster by rate_ppm parts per million,
/// or slower for a negative one. NTP and PTP correct a clock in both ways: the step removes the
/// offset measured, the rate the drift that would build it up again.
///
struct ClockCorrection
{
    /// @brief How much the clock jumps: positive forward, negative back [s]
    real_t step{0.0};

    /// @brief How much faster the clock runs from then on, in parts per million
    real_t rate_ppm{0.0};
};

///
/// @ingroup bitsim_runtime
/// @brief A correction made to a clock, and when
///
struct ClockCorrectionRecord
{
    /// @brief The true time of the correction [s]
    real_t time{0.0};

    ClockCorrection correction;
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
/// The clock can be corrected, correct(), which makes it a line in pieces: between two corrections
/// it shows offset + rate t, each piece with its own offset and rate. The clock keeps every piece,
/// so at() says what it showed at any time, before or after a correction.
///
class ProcessClock
{
  public:
    explicit ProcessClock(const ClockConfig &config);

    ///
    /// @brief What the clock shows at the true time t, without noise, with the corrections made
    /// by then [s]
    ///
    real_t at(real_t t) const;

    ///
    /// @brief A reading of the clock at the true time t, with its noise [s]
    ///
    real_t read(real_t t, std::mt19937_64 &generator) const;

    ///
    /// @brief The true time at which the clock, as corrected so far, shows c [s]
    ///
    real_t when(real_t c) const;

    ///
    /// @brief Correct the clock at the true time t: from t it shows its old reading plus the step,
    /// and runs faster by the correction's rate
    /// @throws std::invalid_argument for a time before the last correction, or a rate that would
    /// stop the clock or run it backwards
    ///
    void correct(real_t t, const ClockCorrection &correction);

    ///
    /// @brief The corrections made, in order
    ///
    const std::vector<ClockCorrectionRecord> &corrections() const noexcept { return corrections_; }

    ///
    /// @brief How much faster than the true time the clock runs now, in parts per million
    ///
    real_t drift_ppm() const;

  private:
    // A piece of the clock: from the true time from on, it shows offset + rate t
    struct Piece
    {
        real_t from;
        real_t offset;
        // the clock's seconds in a true second
        real_t rate;
    };

    const Piece &piece_at(real_t t) const;

    std::vector<Piece> pieces_;
    real_t jitter_;
    std::vector<ClockCorrectionRecord> corrections_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_CLOCK_PROCESS_CLOCK_H
