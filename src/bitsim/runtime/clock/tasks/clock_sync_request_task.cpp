#include "bitsim/runtime/clock/tasks/clock_sync_request_task.h"
#include "bitsim/runtime/clock/tasks/clock_sync_checks.h"

namespace bitsim
{
namespace runtime
{

namespace
{

const ClockSyncRequestConfig &checked(const ClockSyncRequestConfig &config)
{
    impl::check_clock_sync_names("ClockSyncRequestTask", config.request, config.client);
    return config;
}

} // namespace

ClockSyncRequestTask::ClockSyncRequestTask(const ClockSyncRequestConfig &config)
    : config_(checked(config))
{
}

void ClockSyncRequestTask::setup(TaskContextBase &context)
{
    request_ = context.advertise<ClockSyncRequest>(config_.request);
}

void ClockSyncRequestTask::run(TaskContextBase &context)
{
    context.publish(request_, ClockSyncRequest{config_.client, context.now()});
}

} // namespace runtime
} // namespace bitsim
