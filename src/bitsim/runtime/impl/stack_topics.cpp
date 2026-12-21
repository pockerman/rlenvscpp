#include "bitsim/runtime/impl/stack_topics.h"

namespace bitsim
{
namespace runtime
{
namespace impl
{

Topic::Topic(const TopicConfig &config, bool configured)
    : config(config), configured(configured), same_process(to_time(config.same_process_latency)),
      same_core(to_time(config.same_core_latency)), other_core(to_time(config.other_core_latency))
{
    stats.name = config.name;
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
