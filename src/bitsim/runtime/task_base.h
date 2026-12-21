#ifndef BITSIM_RUNTIME_TASK_BASE_H
#define BITSIM_RUNTIME_TASK_BASE_H

#include "bitsim/runtime/task_context_base.h"

#include <boost/noncopyable.hpp>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A task's code: a driver, an estimator, a planner, a controller
///
/// @details setup() runs once, before the first job: it subscribes and advertises. run() runs
/// once a job, when the job starts: it reads, computes and publishes. The code itself takes no
/// simulated time; the task's ExecutionTimeBase model does.
///
/// run() neither loops nor sleeps: between jobs the task's thread sleeps, and the StackSimulation
/// releases the next job when its period comes, or when a message arrives on one of its triggers,
/// as a ROS 2 executor calls a timer's or a subscription's callback.
///
/// A task is added to a StackSimulation by shared pointer and never copied.
///
class TaskBase : private boost::noncopyable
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
