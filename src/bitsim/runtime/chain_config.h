#ifndef BITSIM_RUNTIME_CHAIN_CONFIG_H
#define BITSIM_RUNTIME_CHAIN_CONFIG_H

#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A chain: a path of topics the data takes through the stack, from a sensor to what acts on
/// it, such as "/imu", "/pose", "/cmd_vel"
///
/// @details A chain follows the readings of its first topic. A job that reads a message on one of
/// its topics passes the readings behind it to what it publishes on the next; a read of the last
/// topic is the end of the chain. StackReport gives, for every chain, the time from a reading to
/// the first end that acts on it or on a newer one, the end-to-end latency, and the age of the
/// oldest reading behind each end, the data age. ChainStats says how they are counted.
///
struct ChainConfig
{
    std::string name;

    /// @brief The topics, in the order the data goes through them: at least two, none twice
    std::vector<std::string> topics;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_CHAIN_CONFIG_H
