#include "bitsim/runtime/execution_time_base.h"
#include "bitsim/runtime/execution_time_models.h"

#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace bitsim
{
namespace runtime
{

namespace
{

using json = ExecutionTimeBase::json;

std::shared_ptr<ExecutionTimeBase> build_constant(const json &parameters)
{
    return std::make_shared<ConstantExecutionTime>(parameters.get<real_t>());
}

std::shared_ptr<ExecutionTimeBase> build_uniform(const json &parameters)
{
    const auto bounds = parameters.get<std::vector<real_t>>();
    if (bounds.size() != 2)
    {
        throw std::invalid_argument("ExecutionTimeBase: \"uniform\" takes [min, max]");
    }
    return std::make_shared<UniformExecutionTime>(bounds[0], bounds[1]);
}

std::shared_ptr<ExecutionTimeBase> build_normal(const json &parameters)
{
    return std::make_shared<NormalExecutionTime>(
        parameters.at("mean").get<real_t>(), parameters.at("std_dev").get<real_t>(),
        parameters.at("min").get<real_t>(), parameters.at("max").get<real_t>());
}

std::shared_ptr<ExecutionTimeBase> build_samples(const json &parameters)
{
    return std::make_shared<SampledExecutionTime>(parameters.get<std::vector<real_t>>());
}

// The builders by name, the built-in ones first
std::unordered_map<std::string, ExecutionTimeBase::Builder> &builders()
{
    static std::unordered_map<std::string, ExecutionTimeBase::Builder> builders{
        {"constant", build_constant},
        {"uniform", build_uniform},
        {"normal", build_normal},
        {"samples", build_samples}};
    return builders;
}

} // namespace

ExecutionTimeBase::ExecutionTimeBase(real_t min, real_t max) : min_(min), max_(max)
{
    if (!(min_ >= 0.0))
    {
        throw std::invalid_argument("ExecutionTimeBase: a job cannot take a negative time");
    }
    if (!(max_ >= min_))
    {
        throw std::invalid_argument("ExecutionTimeBase: the longest time is below the shortest");
    }
}

std::shared_ptr<ExecutionTimeBase> ExecutionTimeBase::create(const json &model)
{
    if (!model.is_object() || model.size() != 1)
    {
        throw std::invalid_argument("ExecutionTimeBase: a model is an object with one key, its "
                                    "name, such as {\"constant\": 0.002}; got " +
                                    model.dump());
    }
    const auto entry = model.begin();
    const std::string &name = entry.key();
    const json &parameters = entry.value();
    const auto builder = builders().find(name);
    if (builder == builders().end())
    {
        throw std::invalid_argument("ExecutionTimeBase: no model named " + name);
    }
    try
    {
        return builder->second(parameters);
    }
    catch (const json::exception &error)
    {
        throw std::invalid_argument("ExecutionTimeBase: the parameters of " + name + ", " +
                                    parameters.dump() + ", are not what it takes: " + error.what());
    }
}

void ExecutionTimeBase::register_type(const std::string &name, Builder builder)
{
    if (name.empty() || !builder)
    {
        throw std::invalid_argument("ExecutionTimeBase: a model needs a name and a builder");
    }
    builders()[name] = std::move(builder);
}

bool ExecutionTimeBase::is_registered(const std::string &name)
{
    return builders().count(name) > 0;
}

} // namespace runtime
} // namespace bitsim
