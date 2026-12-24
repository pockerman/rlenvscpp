#include "bitsim/runtime/clock/tasks/clock_sync_client_task.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/runtime/clock/tasks/clock_sync_checks.h"

#include <algorithm>
#include <utility>

namespace bitsim
{
namespace runtime
{

namespace
{

using consts::PPM;

const ClockSyncClientConfig &checked(const ClockSyncClientConfig &config)
{
    impl::check_clock_sync_names("ClockSyncClientTask", config.response, config.client);
    return config;
}

} // namespace

ClockSyncClientTask::ClockSyncClientTask(const ClockSyncClientConfig &config)
    : config_(checked(config))
{
}

void ClockSyncClientTask::setup(TaskContextBase &context)
{
    response_ = context.subscribe<ClockSyncResponse>(config_.response);
}

void ClockSyncClientTask::run(TaskContextBase &context)
{
    // The newest answer to its own requests sent since the last correction; one is enough
    std::optional<std::pair<ClockSyncResponse, real_t>> newest;
    for (const auto &message : context.take(response_))
    {
        const auto &response = message.value();
        if (response.client == config_.client && (!corrected_at_ || response.t1 > *corrected_at_))
        {
            newest.emplace(response, message.received);
        }
    }
    if (newest)
    {
        measure(context, newest->first, newest->second);
    }
}

void ClockSyncClientTask::measure(TaskContextBase &context, const ClockSyncResponse &response,
                                  real_t t4)
{
    const auto offset = 0.5 * ((response.t2 - response.t1) + (response.t3 - t4));
    const auto delay = (t4 - response.t1) - (response.t3 - response.t2);
    ClockCorrection correction{offset, 0.0};
    if (config_.correct_rate && !measurements_.empty())
    {
        // The last step took the offset out: what is measured since is the drift. The clock ran
        // from the last answer to this one, less the step it made in between
        const auto &last = measurements_.back();
        const auto elapsed = t4 - last.time - last.offset;
        if (elapsed > 0.0)
        {
            correction.rate_ppm = offset / elapsed / PPM;
        }
    }
    measurements_.push_back(ClockSyncMeasurement{t4, offset, delay});
    context.correct_clock(correction);
    // A request is sent after the step if its stamp is past the clock both before and after it
    corrected_at_ = context.now() + std::max(0.0, offset);
}

} // namespace runtime
} // namespace bitsim
