#include "bitsim/runtime/clock/tasks/clock_sync_server_task.h"
#include "bitsim/runtime/clock/tasks/clock_sync_checks.h"

#include <utility>

namespace bitsim
{
namespace runtime
{

ClockSyncServerTask::ClockSyncServerTask(std::string request, std::string response)
    : request_topic_(std::move(request)), response_topic_(std::move(response))
{
    impl::check_clock_sync_names("ClockSyncServerTask", request_topic_, response_topic_);
}

void ClockSyncServerTask::setup(TaskContextBase &context)
{
    request_ = context.subscribe<ClockSyncRequest>(request_topic_);
    response_ = context.advertise<ClockSyncResponse>(response_topic_);
}

void ClockSyncServerTask::run(TaskContextBase &context)
{
    for (const auto &message : context.take(request_))
    {
        const auto &request = message.value();
        context.publish(response_, ClockSyncResponse{request.client, request.t1, message.received,
                                                     context.now()});
    }
}

} // namespace runtime
} // namespace bitsim
