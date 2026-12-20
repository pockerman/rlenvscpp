#ifndef BITSIM_RUNTIME_TOPIC_CONFIG_H
#define BITSIM_RUNTIME_TOPIC_CONFIG_H

#include "bitsim/bitsim_types.h"

#include <string>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A topic: how many messages a subscriber queues, how long they take to arrive, and how
/// many are lost
///
/// @details A message takes the time to its subscriber that the two tasks' places give: a copy
/// within a process, a context switch between processes on one core, an inter-process or network
/// transfer between cores. A subscriber queues at most depth messages; when the queue is full
/// the oldest is dropped. A topic that is not added has the defaults: a depth of 10, no latency,
/// no losses.
///
struct TopicConfig
{
    std::string name;

    /// @brief The messages a subscriber queues, at least 1
    uint_t depth{10};

    /// @brief The time a message takes to a subscriber in the same process [s]
    real_t same_process_latency{0.0};

    /// @brief ... in another process on the same core [s]
    real_t same_core_latency{0.0};

    /// @brief ... in a process on another core [s]
    real_t other_core_latency{0.0};

    /// @brief The probability that a message to a subscriber is lost, in [0, 1)
    real_t loss{0.0};
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_TOPIC_CONFIG_H
