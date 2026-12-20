#ifndef BITSIM_RUNTIME_TASK_BASE_H
#define BITSIM_RUNTIME_TASK_BASE_H

#include "bitsim/bitsim_types.h"

#include <string>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief What a task's code sees of where it runs: the time and the job
///
/// @details A task sees nothing else of the computer it runs on, so the same task can run in a
/// StackSimulation, where the time is simulated, or for real. Topics, to subscribe and publish,
/// come with them.
///
class TaskContextBase
{
  public:
    virtual ~TaskContextBase() = default;

    ///
    /// @brief The time now, when the job starts [s]
    ///
    virtual real_t now() const = 0;

    ///
    /// @brief The job's number: 0 for the task's first job, then 1, 2, ...
    ///
    virtual uint_t job() const = 0;

    ///
    /// @brief When the job was released [s]: now() minus the time it waited for the core
    ///
    virtual real_t release_time() const = 0;

    ///
    /// @brief The name of the task
    ///
    virtual const std::string &task_name() const = 0;

  protected:
    TaskContextBase() = default;
};

///
/// @ingroup bitsim_runtime
/// @brief A task's code: a driver, an estimator, a planner, a controller
///
/// @details setup() runs once, before the first job; run() once a job, when the job starts. A job
/// reads its inputs when it starts and its outputs appear when it finishes, after its execution
/// time: the code itself takes no simulated time, the task's ExecutionTime does.
///
class TaskBase
{
  public:
    virtual ~TaskBase() = default;

    ///
    /// @brief Called once, before the task's first job
    ///
    virtual void setup(TaskContextBase & /*context*/) {}

    ///
    /// @brief One job of the task
    ///
    virtual void run(TaskContextBase &context) = 0;

  protected:
    TaskBase() = default;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_TASK_BASE_H
