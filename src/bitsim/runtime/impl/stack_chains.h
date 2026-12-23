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
/// @brief Add a mark to the marks a job has read: one per chain and position, which keeps the
/// oldest and the newest reading of all those read
///
void merge(std::vector<ChainMark> &marks, const ChainMark &mark);

///
/// @brief A reading entered the chain: a message on its first topic, from its origin
///
void enter(Chain &chain, Time origin);

///
/// @brief The chain's last topic was read at the time now, with the mark: its data age, and the
/// latency of each reading waiting that is no newer than the newest behind the mark
///
void reach_end(Chain &chain, const ChainMark &mark, Time now);

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_STACK_CHAINS_H
