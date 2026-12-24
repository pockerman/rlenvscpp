#ifndef BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_SERVER_TASK_H
#define BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_SERVER_TASK_H

/**
 * \file
 * \brief The server of clock synchronisation over topics: it answers the requests.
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
/// @brief The server of an NTP style synchronisation: answers each ClockSyncRequest with a
/// ClockSyncResponse
///
/// @details Release it by its request topic, TaskConfig::triggers, so that it answers each request
/// as it arrives; the time from the arrival to the start of the job is in the answer, between t2
/// and t3, and so does not bias the client's offset. One server answers every client.
///
class ClockSyncServerTask final : public TaskBase
{
  public:
    ///
    /// @throws std::invalid_argument for an empty topic
    ///
    ClockSyncServerTask(std::string request, std::string response);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

  private:
    std::string request_topic_;
    std::string response_topic_;
    Subscription<ClockSyncRequest> request_;
    Publisher<ClockSyncResponse> response_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_SERVER_TASK_H
