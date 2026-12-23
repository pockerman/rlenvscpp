#ifndef BITSIM_EXAMPLES_END_TO_END_LATENCY_TASKS_H
#define BITSIM_EXAMPLES_END_TO_END_LATENCY_TASKS_H

// The tasks of end_to_end_latency: stand-ins for the drivers, the estimator and the controller,
// which only pass data on. The time they take is the stack file's; what they compute does not
// matter here.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/stack_context.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/task_context_base.h"
#include "bitsim/runtime/task_registry.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace end_to_end_latency
{

using bitsim::real_t;
using bitsim::runtime::StackContext;
using bitsim::runtime::TaskBase;
using bitsim::runtime::TaskContextBase;
using bitsim::runtime::TaskRegistry;
using json = nlohmann::json;

// A stage of the stack: it reads the latest message on its input and publishes one on its output.
// One without an input is a driver: it publishes at every job. One without an output only reads,
// as a motor driver applies a command
class StageTask final : public TaskBase
{
  public:
    StageTask(std::optional<std::string> input, std::optional<std::string> output);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    std::optional<std::string> input_name_;
    std::optional<std::string> output_name_;
    bitsim::runtime::Subscription<real_t> input_;
    bitsim::runtime::Publisher<real_t> output_;
};

inline StageTask::StageTask(std::optional<std::string> input, std::optional<std::string> output)
    : input_name_(std::move(input)), output_name_(std::move(output))
{
}

inline void StageTask::setup(TaskContextBase &context)
{
    if (input_name_)
    {
        input_ = context.subscribe<real_t>(*input_name_);
    }
    if (output_name_)
    {
        output_ = context.advertise<real_t>(*output_name_);
    }
}

inline void StageTask::run(TaskContextBase &context)
{
    const bool has_input = !input_name_ || context.latest(input_).has_value();
    if (has_input && output_name_)
    {
        context.publish(output_, 0.0);
    }
}

// The task type "stage" of the stack files, with its keys "input" and "output", both optional
inline void register_stage_type()
{
    TaskRegistry::register_type(
        "stage", {[](const json &task, const StackContext &)
                  {
                      return std::make_shared<StageTask>(
                          bitsim::utils::io::get_optional<std::string>(task, "input"),
                          bitsim::utils::io::get_optional<std::string>(task, "output"));
                  },
                  {"input", "output"}});
}

} // namespace end_to_end_latency
#endif // BITSIM_EXAMPLES_END_TO_END_LATENCY_TASKS_H
