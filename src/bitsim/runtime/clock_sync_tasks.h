#ifndef BITSIM_RUNTIME_CLOCK_SYNC_TASKS_H
#define BITSIM_RUNTIME_CLOCK_SYNC_TASKS_H

/**
 * \file
 * \brief Clock synchronisation over topics, as NTP does it over a network: a timer that sends
 * requests, a server that answers them, and a client that measures its process's clock from the
 * answers against the server's and corrects it.
 */

#include "bitsim/bitsim_types.h"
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
/// @brief A client's request for the time: who asks, and its clock when it asked, t1 [s]
///
struct ClockSyncRequest
{
    std::string client;
    real_t t1{0.0};
};

///
/// @ingroup bitsim_runtime
/// @brief The server's answer to a request: the request's t1, the server's clock when the request
/// arrived, t2, and when it answered, t3 [s]
///
struct ClockSyncResponse
{
    std::string client;
    real_t t1{0.0};
    real_t t2{0.0};
    real_t t3{0.0};
};

///
/// @ingroup bitsim_runtime
/// @brief What a client measured from one answer
///
struct ClockSyncMeasurement
{
    /// @brief The client's clock when the answer arrived, t4 [s]
    real_t time{0.0};

    /// @brief How far the server's clock was ahead of the client's [s]
    real_t offset{0.0};

    /// @brief The time the request and the answer took on their topics, together [s]
    real_t delay{0.0};
};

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

#endif // BITSIM_RUNTIME_CLOCK_SYNC_TASKS_H
