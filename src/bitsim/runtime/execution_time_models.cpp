#include "bitsim/runtime/execution_time_models.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace runtime
{

namespace
{

// The checks of a normal model the bounds do not cover; returns min, for the base's constructor
real_t check_normal(real_t mean, real_t std_dev, real_t min, real_t max)
{
    if (!(std_dev >= 0.0))
    {
        throw std::invalid_argument("NormalExecutionTime: a negative standard deviation");
    }
    if (mean < min || mean > max)
    {
        throw std::invalid_argument("NormalExecutionTime: the mean is outside [min, max]");
    }
    return min;
}

std::pair<real_t, real_t> bounds_of(const std::vector<real_t> &samples)
{
    if (samples.empty())
    {
        throw std::invalid_argument("SampledExecutionTime: no samples");
    }
    const auto [min, max] = std::minmax_element(samples.begin(), samples.end());
    return {*min, *max};
}

} // namespace

ConstantExecutionTime::ConstantExecutionTime(real_t time) : ExecutionTimeBase(time, time) {}

real_t ConstantExecutionTime::draw(generator_type &) { return min(); }

UniformExecutionTime::UniformExecutionTime(real_t min, real_t max) : ExecutionTimeBase(min, max) {}

real_t UniformExecutionTime::draw(generator_type &generator)
{
    if (min() == max())
    {
        return min();
    }
    return std::uniform_real_distribution<real_t>(min(), max())(generator);
}

NormalExecutionTime::NormalExecutionTime(real_t mean, real_t std_dev, real_t min, real_t max)
    : ExecutionTimeBase(check_normal(mean, std_dev, min, max), max), mean_(mean), std_dev_(std_dev)
{
}

real_t NormalExecutionTime::draw(generator_type &generator)
{
    if (std_dev_ == 0.0 || min() == max())
    {
        return mean_;
    }
    return std::clamp(std::normal_distribution<real_t>(mean_, std_dev_)(generator), min(), max());
}

SampledExecutionTime::SampledExecutionTime(std::vector<real_t> samples)
    : SampledExecutionTime(samples, bounds_of(samples))
{
}

SampledExecutionTime::SampledExecutionTime(std::vector<real_t> samples,
                                           std::pair<real_t, real_t> bounds)
    : ExecutionTimeBase(bounds.first, bounds.second), samples_(std::move(samples))
{
}

real_t SampledExecutionTime::draw(generator_type &)
{
    const real_t time = samples_[next_];
    next_ = (next_ + 1) % samples_.size();
    return time;
}

} // namespace runtime
} // namespace bitsim
