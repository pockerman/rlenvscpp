#ifndef BITSIM_RUNTIME_IMPL_STACK_MESSAGES_H
#define BITSIM_RUNTIME_IMPL_STACK_MESSAGES_H

/**
 * \file
 * \brief The messages as a StackSimulation keeps them, without their type: a topic checks the
 * type when a task subscribes or advertises.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/impl/stack_chains.h"
#include "bitsim/runtime/impl/stack_time.h"

#include <memory>
#include <utility>
#include <vector>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief A message published on a topic, as a subscriber's queue keeps it
///
struct StoredMessage
{
    StoredMessage(std::shared_ptr<const void> data, real_t stamp, Time origin, uint_t sequence)
        : data(std::move(data)), stamp(stamp), origin(origin), sequence(sequence)
    {
    }

    std::shared_ptr<const void> data;
    // the publisher's clock when its job ran [s]
    real_t stamp;
    // the true time of the oldest sensor reading behind the value
    Time origin;
    // the message's number on its topic
    uint_t sequence;
    // the subscriber's clock when it arrived, set when it is delivered [s]
    real_t received{0.0};
    // the readings behind it of each chain its topic is on
    std::vector<ChainMark> chains;
};

///
/// @brief A message a job has published, held until the job finishes, when it leaves
///
struct PendingMessage
{
    PendingMessage(uint_t publisher, std::shared_ptr<const void> data, real_t stamp, Time origin)
        : publisher(publisher), data(std::move(data)), stamp(stamp), origin(origin)
    {
    }

    // the TopicPublisher it is published with
    uint_t publisher;
    std::shared_ptr<const void> data;
    real_t stamp;
    Time origin;
    std::vector<ChainMark> chains;
};

///
/// @brief A message on its way to one subscriber, from when it was published until it arrives
///
struct MessageInTransit
{
    MessageInTransit(uint_t subscriber, StoredMessage message, Time published)
        : subscriber(subscriber), message(std::move(message)), published(published)
    {
    }

    // the TopicSubscriber it goes to
    uint_t subscriber;
    StoredMessage message;
    Time published;
};

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_STACK_MESSAGES_H
