#ifndef BITSIM_RUNTIME_EXECUTION_TIME_H
#define BITSIM_RUNTIME_EXECUTION_TIME_H

#include "bitsim/bitsim_types.h"

#include <cstddef>
#include <random>
#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief How long a job of a task computes [s]: the model a StackSimulation draws from once per
/// job
///
/// @details A task's code runs instantly on the computer that simulates it; how long it would take
/// on the robot's computer is modelled. The model is one of
/// - a constant;
/// - a uniform distribution between two bounds;
/// - a normal distribution, clipped to bounds, since a job neither takes a negative time nor
///   forever;
/// - samples, measured on a board, replayed in order and from the start again when used up.
///
/// The random models draw from the generator they are given, the simulation's, seeded once: the
/// same seed gives the same execution times.
///
class ExecutionTime
{
  public:
    using generator_type = std::mt19937_64;

    ///
    /// @brief Every job takes time seconds
    /// @throws std::invalid_argument for a negative time
    ///
    static ExecutionTime constant(real_t time);

    ///
    /// @brief Each job takes a time drawn uniformly from [min, max]
    /// @throws std::invalid_argument for a negative min, or a max below min
    ///
    static ExecutionTime uniform(real_t min, real_t max);

    ///
    /// @brief Each job takes a time drawn from a normal distribution of the given mean and standard
    /// deviation, clipped to [min, max]
    /// @throws std::invalid_argument for a negative min, a max below min, a negative standard
    /// deviation, or a mean outside [min, max]
    ///
    static ExecutionTime normal(real_t mean, real_t std_dev, real_t min, real_t max);

    ///
    /// @brief Job k takes samples[k % samples.size()]: times measured on a board, replayed
    /// @throws std::invalid_argument for no samples, or a negative one
    ///
    static ExecutionTime samples(std::vector<real_t> samples);

    ///
    /// @brief The time of the next job [s]
    ///
    real_t draw(generator_type &generator);

    ///
    /// @brief The shortest and the longest time a job can take [s]
    ///
    real_t min() const noexcept { return min_; }
    real_t max() const noexcept { return max_; }

  private:
    enum class Kind
    {
        CONSTANT,
        UNIFORM,
        NORMAL,
        SAMPLES
    };

    ExecutionTime(Kind kind, real_t min, real_t max);

    Kind kind_;
    real_t min_;
    real_t max_;
    real_t mean_{0.0};
    real_t std_dev_{0.0};
    std::vector<real_t> samples_;
    std::size_t next_sample_{0};
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_EXECUTION_TIME_H
