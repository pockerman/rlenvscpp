#ifndef BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_REQUEST_TASK_H
#define BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_REQUEST_TASK_H

/**
 * \file
 * \brief The timer of clock synchronisation over topics: it sends the requests.
 */

#include "bitsim/runtime/clock/clock_sync_messages.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/topic_endpoints.h"

#include <string>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief The topic of a ClockSyncRequestTask, and the client it asks for
///
struct ClockSyncRequestConfig
{
    /// @brief The topic of its ClockSyncRequest
    std::string request;

    /// @brief The name of the client the answers go to, ClockSyncClientConfig::client
    std::string client;
};

///
/// @ingroup bitsim_runtime
/// @brief The timer of an NTP style synchronisation: each job asks the server for the time, with a
/// ClockSyncRequest stamped t1, its clock now
///
/// @details Give it a period, and put it in the process whose clock its ClockSyncClientTask
/// corrects: a real client sends its requests from a timer and takes the answers as they arrive,
/// and so do the two tasks.
///
class ClockSyncRequestTask final : public TaskBase
{
  public:
    ///
    /// @throws std::invalid_argument for an empty topic or client
    ///
    explicit ClockSyncRequestTask(const ClockSyncRequestConfig &config);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    ClockSyncRequestConfig config_;
    Publisher<ClockSyncRequest> request_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_REQUEST_TASK_H
