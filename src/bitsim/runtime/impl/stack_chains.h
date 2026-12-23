#ifndef BITSIM_RUNTIME_IMPL_STACK_CHAINS_H
#define BITSIM_RUNTIME_IMPL_STACK_CHAINS_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/chain_config.h"
#include "bitsim/runtime/impl/stack_time.h"
#include "bitsim/runtime/stack_report.h"

#include <vector>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief What a message carries for a chain whose topic it is on: the oldest and the newest of the
/// chain's readings behind it, as true times
///
struct ChainMark
{
    ChainMark(uint_t chain, uint_t position, Time oldest, Time newest)
        : chain(chain), position(position), oldest(oldest), newest(newest)
    {
    }

    uint_t chain;
    // the position of the message's topic in the chain
    uint_t position;
    Time oldest;
    Time newest;
};

///
/// @brief Where a topic is in a chain
///
struct ChainLink
{
    ChainLink(uint_t chain, uint_t position) : chain(chain), position(position) {}

    uint_t chain;
    uint_t position;
};

///
/// @brief A chain: its configuration, its topics, the readings that have not reached its end yet
/// and what went through it
///
struct Chain
{
    explicit Chain(const ChainConfig &config);

    ChainConfig config;
    // the readings on the first topic that no end has acted on yet, their origins in order
    std::vector<Time> waiting;
    ChainStats stats;
};

///
/// @brief Record that a job read a message on a chain's topic that is not the chain's last.
///
/// A job keeps one mark for each chain and position it read from; the job's messages on the
/// chain's next topic carry it on. When the job reads several messages on the same topic, as a
/// task that reads all its queue does, their marks are folded into one: the oldest of their
/// oldest readings and the newest of their newest.
///
/// @param marks The marks the job has read so far
/// @param mark The mark of the message read
///
void add_read_mark(std::vector<ChainMark> &marks, const ChainMark &mark);

///
/// @brief A message was published on the chain's first topic: a sensor reading enters the chain.
///
/// The reading waits, by its origin, until a job reads the chain's last topic with a message that
/// carries it or a newer reading; that read gives the reading's latency. Readings from several
/// publishers may come out of order, so the waiting list is kept sorted.
///
/// @param chain The chain
/// @param origin The true time of the reading behind the message
///
void enter(Chain &chain, Time origin);

///
/// @brief A job read a message on the chain's last topic: the chain reached an end.
///
/// The read gives one data age, the time now less the oldest reading behind the message. Every
/// reading still waiting whose origin is no newer than the newest behind the message has now been
/// acted on: it gives a latency, the time now less its origin, and stops waiting. A reading the
/// stack skipped, as a slower task does when it reads only the latest message, thus counts once
/// a newer reading reaches the end.
///
/// @param chain The chain
/// @param mark The mark of the message read
/// @param now The true time of the read
///
void reach_end(Chain &chain, const ChainMark &mark, Time now);

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_STACK_CHAINS_H
