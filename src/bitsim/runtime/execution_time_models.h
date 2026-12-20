#ifndef BITSIM_RUNTIME_EXECUTION_TIME_MODELS_H
#define BITSIM_RUNTIME_EXECUTION_TIME_MODELS_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/execution_time_base.h"

#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief Every job takes the same time
///
class ConstantExecutionTime final : public ExecutionTimeBase
{
  public:
    ///
    /// @throws std::invalid_argument for a negative time
    ///
    explicit ConstantExecutionTime(real_t time);

    real_t draw(generator_type &generator) override;
};

///
/// @ingroup bitsim_runtime
/// @brief Each job takes a time drawn uniformly from [min, max]
///
class UniformExecutionTime final : public ExecutionTimeBase
{
  public:
    ///
    /// @throws std::invalid_argument for a negative min, or a max below min
    ///
    UniformExecutionTime(real_t min, real_t max);

    real_t draw(generator_type &generator) override;
};

///
/// @ingroup bitsim_runtime
/// @brief Each job takes a time drawn from a normal distribution, clipped to [min, max], since a
/// job neither takes a negative time nor forever
///
class NormalExecutionTime final : public ExecutionTimeBase
{
  public:
    ///
    /// @throws std::invalid_argument for a negative min, a max below min, a negative standard
    /// deviation, or a mean outside [min, max]
    ///
    NormalExecutionTime(real_t mean, real_t std_dev, real_t min, real_t max);

    real_t draw(generator_type &generator) override;

    real_t mean() const noexcept { return mean_; }
    real_t std_dev() const noexcept { return std_dev_; }

  private:
    real_t mean_;
    real_t std_dev_;
};

///
/// @ingroup bitsim_runtime
/// @brief Job k takes samples[k % samples.size()]: times measured on a board, replayed in order and
/// from the start again when used up
///
class SampledExecutionTime final : public ExecutionTimeBase
{
  public:
    ///
    /// @throws std::invalid_argument for no samples, or a negative one
    ///
    explicit SampledExecutionTime(std::vector<real_t> samples);

    real_t draw(generator_type &generator) override;

  private:
    // The bounds of the samples, once they are known not to be empty
    SampledExecutionTime(std::vector<real_t> samples, std::pair<real_t, real_t> bounds);

    std::vector<real_t> samples_;
    uint_t next_{0};
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_EXECUTION_TIME_MODELS_H
