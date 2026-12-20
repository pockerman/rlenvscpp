#ifndef BITSIM_RUNTIME_EXECUTION_TIME_BASE_H
#define BITSIM_RUNTIME_EXECUTION_TIME_BASE_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <functional>
#include <memory>
#include <random>
#include <string>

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
/// on the robot's computer is modelled. A random model draws from the generator it is given, the
/// simulation's, seeded once: the same seed gives the same execution times.
///
/// Models are built by name from JSON, as a stack file describes them: an object with one key, the
/// model's name, whose value holds its parameters. The built-in models:
///
/// | JSON | Model |
/// | ---- | ----- |
/// | `{"constant": 0.002}` | ConstantExecutionTime |
/// | `{"uniform": [0.001, 0.003]}` | UniformExecutionTime |
/// | `{"normal": {"mean": 0.08, "std_dev": 0.02, "min": 0.0, "max": 0.2}}` | NormalExecutionTime |
/// | `{"samples": [0.0031, 0.0029, 0.0035]}` | SampledExecutionTime |
///
/// register_type() adds a model of one's own.
///
/// A model may keep state between draws, as SampledExecutionTime does: two tasks given the same
/// model share it.
///
class ExecutionTimeBase
{
  public:
    using generator_type = std::mt19937_64;
    using json = nlohmann::json;

    ///
    /// @brief Builds a model from its parameters, the value of its name in the JSON
    ///
    using Builder = std::function<std::shared_ptr<ExecutionTimeBase>(const json &parameters)>;

    virtual ~ExecutionTimeBase() = default;

    ///
    /// @brief Build a model from JSON: an object with one key, the model's name
    /// @throws std::invalid_argument for JSON of another shape, a name with no builder, or
    /// parameters the model rejects
    ///
    static std::shared_ptr<ExecutionTimeBase> create(const json &model);

    ///
    /// @brief Add a model, or replace the builder of one
    /// @throws std::invalid_argument for an empty name or no builder
    ///
    static void register_type(const std::string &name, Builder builder);

    static bool is_registered(const std::string &name);

    ///
    /// @brief The time of the next job [s], within [min(), max()]
    ///
    virtual real_t draw(generator_type &generator) = 0;

    ///
    /// @brief The shortest and the longest time a job can take [s]
    ///
    real_t min() const noexcept { return min_; }
    real_t max() const noexcept { return max_; }

  protected:
    ///
    /// @throws std::invalid_argument for a negative min, or a max below min
    ///
    ExecutionTimeBase(real_t min, real_t max);

  private:
    real_t min_;
    real_t max_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_EXECUTION_TIME_BASE_H
