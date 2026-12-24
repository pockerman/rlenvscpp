#include "bitsim/runtime/clock/tasks/clock_sync_checks.h"

#include <stdexcept>

namespace bitsim
{
namespace runtime
{
namespace impl
{

void check_clock_sync_names(const std::string &what, const std::string &first,
                            const std::string &second)
{
    if (first.empty() || second.empty())
    {
        throw std::invalid_argument(what + ": the task needs its topics and client named");
    }
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
