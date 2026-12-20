#include "bitsim/runtime/impl/stack_events.h"

namespace bitsim
{
namespace runtime
{
namespace impl
{

void EventQueue::push(Time time, EventKind kind, uint_t index, uint_t value)
{
    events_.push({time, kind, n_pushed_++, index, value});
}

Event EventQueue::pop()
{
    const Event event = events_.top();
    events_.pop();
    return event;
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
