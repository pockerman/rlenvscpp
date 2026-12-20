#ifndef BITSIM_RUNTIME_TASK_CONFIG_H
#define BITSIM_RUNTIME_TASK_CONFIG_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/execution_time_base.h"
#include "bitsim/runtime/execution_time_models.h"

#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A task: its process, when its jobs are released and how long they take
///
/// @details A task is periodic or triggered. A periodic task's job k is released when its
/// process's clock reads offset + k period. A triggered task's job is released each time a message
/// arrives on one of its triggers. A job should finish by its release plus the deadline.
///
struct TaskConfig
{
    std::string name;

    /// @brief The process the task runs in
    std::string process;

    /// @brief The time between two releases on the process's clock [s]; positive for a periodic
    /// task, 0 for a triggered one
    real_t period{0.0};

    /// @brief When the first job is released, on the process's clock [s]
    real_t offset{0.0};

    /// @brief The topics whose messages release a job; empty for a periodic task
    std::vector<std::string> triggers;

    /// @brief The time a job has from its release to finish [s]; 0 for the period, or for a
    /// triggered task, no deadline
    real_t deadline{0.0};

    /// @brief A priority of the task's own thread, in a THREAD_PER_TASK process of a real-time
    /// policy; 0 for the process's
    int_t priority{0};

    /// @brief How long a job computes; built in C++ or from JSON with ExecutionTimeBase::create()
    std::shared_ptr<ExecutionTimeBase> execution{std::make_shared<ConstantExecutionTime>(0.0)};
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_TASK_CONFIG_H
