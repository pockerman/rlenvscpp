#ifndef BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_CLIENT_TASK_H
#define BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_CLIENT_TASK_H

/**
 * \file
 * \brief The client of clock synchronisation over topics: it measures its process's clock from the
 * server's answers, and corrects it.
 */

#include "bitsim/runtime/clock/clock_sync_messages.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/topic_endpoints.h"

#include <optional>
#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief The topic of a ClockSyncClientTask, its name, and whether it corrects its clock's rate
///
struct ClockSyncClientConfig
{
    /// @brief The topic of the server's ClockSyncResponse
    std::string response;

    /// @brief Its name, which the requests carry, ClockSyncRequestConfig::client: it takes only
    /// the answers to them, so clients in several processes can share a server and its topics
    std::string client;

    /// @brief Whether it corrects the rate of its clock from the offsets it measures, as well as
    /// stepping out each offset
    bool correct_rate{false};
};

///
/// @ingroup bitsim_runtime
/// @brief The client of an NTP style synchronisation: from each answer of the server, it measures
/// the offset of its process's clock, and corrects the clock
///
/// @details The ClockSyncRequestTask stamps a request t1; the server stamps its arrival t2 and its
/// answer t3, and the client the answer's arrival t4, all by the senders' clocks and
/// Message::received. If the two topics take as long, the server's clock is ahead of the client's
/// by
///
/// \f[ \theta = \frac{(t_2 - t_1) + (t_3 - t_4)}{2} \f]
///
/// and the request and the answer took \f$ \delta = (t_4 - t_1) - (t_3 - t_2) \f$ between them.
/// The client steps its clock by \f$\theta\f$. With ClockSyncClientConfig::correct_rate, it also
/// takes the offset measured after a step for the drift since, and changes the clock's rate by
/// \f$\theta\f$ over the time its clock ran since the step.
///
/// What NTP gets wrong, so does the task: a request that takes longer than the answer shifts
/// \f$\theta\f$ by half the difference; so does the time between the stamps and when the
/// messages leave, which is the execution time of the jobs, since t1 and t3 are read when the jobs
/// start and the messages leave when they finish; and the client corrects the clock when its job
/// finishes, after the answer arrived.
///
/// Release it by its response topic, TaskConfig::triggers, so that it takes each answer as it
/// arrives. It drops the answers to requests sent before its last correction, which would measure
/// the step too: those whose t1 is not past the clock both before and after the step.
///
class ClockSyncClientTask final : public TaskBase
{
  public:
    ///
    /// @throws std::invalid_argument for an empty topic or client
    ///
    explicit ClockSyncClientTask(const ClockSyncClientConfig &config);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    ///
    /// @brief What it measured from each answer it took, in order
    ///
    const std::vector<ClockSyncMeasurement> &measurements() const noexcept { return measurements_; }

  private:
    void measure(TaskContextBase &context, const ClockSyncResponse &response, real_t t4);

    ClockSyncClientConfig config_;
    Subscription<ClockSyncResponse> response_;
    // the requests stamped before this, on the clock, were sent before the last correction
    std::optional<real_t> corrected_at_;
    std::vector<ClockSyncMeasurement> measurements_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_CLIENT_TASK_H
