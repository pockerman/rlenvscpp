#include "bitsim/runtime/execution_time.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace runtime
{

namespace
{
void check_bounds(real_t min, real_t max)
{
    if (!(min >= 0.0))
    {
        throw std::invalid_argument("ExecutionTime: a job cannot take a negative time");
    }
    if (!(max >= min))
    {
        throw std::invalid_argument("ExecutionTime: the longest time is below the shortest");
    }
}
} // namespace

ExecutionTime::ExecutionTime(Kind kind, real_t min, real_t max) : kind_(kind), min_(min), max_(max)
{
    check_bounds(min_, max_);
}

ExecutionTime ExecutionTime::constant(real_t time)
{
    return ExecutionTime(Kind::CONSTANT, time, time);
}

ExecutionTime ExecutionTime::uniform(real_t min, real_t max)
{
    return ExecutionTime(Kind::UNIFORM, min, max);
}

ExecutionTime ExecutionTime::normal(real_t mean, real_t std_dev, real_t min, real_t max)
{
    ExecutionTime model(Kind::NORMAL, min, max);
    if (!(std_dev >= 0.0))
    {
        throw std::invalid_argument("ExecutionTime: a negative standard deviation");
    }
    if (mean < min || mean > max)
    {
        throw std::invalid_argument("ExecutionTime: the mean is outside the bounds");
    }
    model.mean_ = mean;
    model.std_dev_ = std_dev;
    return model;
}

ExecutionTime ExecutionTime::samples(std::vector<real_t> samples)
{
    if (samples.empty())
    {
        throw std::invalid_argument("ExecutionTime: no samples");
    }
    const auto [min, max] = std::minmax_element(samples.begin(), samples.end());
    ExecutionTime model(Kind::SAMPLES, *min, *max);
    model.samples_ = std::move(samples);
    return model;
}

real_t ExecutionTime::draw(generator_type &generator)
{
    switch (kind_)
    {
    case Kind::UNIFORM:
        return std::uniform_real_distribution<real_t>(min_, max_)(generator);
    case Kind::NORMAL:
        if (std_dev_ == 0.0)
        {
            return mean_;
        }
        return std::clamp(std::normal_distribution<real_t>(mean_, std_dev_)(generator), min_, max_);
    case Kind::SAMPLES:
    {
        const real_t time = samples_[next_sample_];
        next_sample_ = (next_sample_ + 1) % samples_.size();
        return time;
    }
    case Kind::CONSTANT:
    default:
        return min_;
    }
}

} // namespace runtime
} // namespace bitsim
