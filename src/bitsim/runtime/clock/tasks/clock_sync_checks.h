#ifndef BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_CHECKS_H
#define BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_CHECKS_H

#include <string>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief Check that a clock synchronisation task has its two names, topics or client
/// @throws std::invalid_argument, naming the task, what, if either is empty
///
void check_clock_sync_names(const std::string &what, const std::string &first,
                            const std::string &second);

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_CLOCK_TASKS_CLOCK_SYNC_CHECKS_H
