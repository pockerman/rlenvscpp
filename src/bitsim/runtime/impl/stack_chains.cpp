#include "bitsim/runtime/impl/stack_chains.h"

#include <algorithm>

namespace bitsim
{
namespace runtime
{
namespace impl
{

Chain::Chain(const ChainConfig &config) : config(config)
{
    stats.name = config.name;
    stats.topics = config.topics;
}

void add_read_mark(std::vector<ChainMark> &marks, const ChainMark &mark)
{
    const auto found =
        std::find_if(marks.begin(), marks.end(),
                     [&](const ChainMark &other)
                     { return other.chain == mark.chain && other.position == mark.position; });
    if (found == marks.end())
    {
        marks.push_back(mark);
        return;
    }
    found->oldest = std::min(found->oldest, mark.oldest);
    found->newest = std::max(found->newest, mark.newest);
}

void enter(Chain &chain, Time origin)
{
    // Readings of one publisher come in order; those of several may not
    chain.waiting.insert(std::upper_bound(chain.waiting.begin(), chain.waiting.end(), origin),
                         origin);
    ++chain.stats.n_entered;
}

void reach_end(Chain &chain, const ChainMark &mark, Time now)
{
    ++chain.stats.n_ends;
    chain.stats.ages.push_back(to_seconds(now - mark.oldest));
    const auto acted_on = std::upper_bound(chain.waiting.begin(), chain.waiting.end(), mark.newest);
    for (auto reading = chain.waiting.begin(); reading != acted_on; ++reading)
    {
        chain.stats.latencies.push_back(to_seconds(now - *reading));
    }
    chain.waiting.erase(chain.waiting.begin(), acted_on);
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
