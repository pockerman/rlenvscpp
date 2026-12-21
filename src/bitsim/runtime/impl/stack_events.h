#ifndef BITSIM_RUNTIME_IMPL_STACK_EVENTS_H
#define BITSIM_RUNTIME_IMPL_STACK_EVENTS_H

/**
 * \file
 * \brief The events of a StackSimulation, and the queue that orders them.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/impl/stack_time.h"

#include <functional>
#include <queue>
#include <tuple>
#include <vector>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief What can happen at a time, in the order it is handled when several happen at once
///
enum class EventKind : uint_t
{
    FINISH,
    SLICE_END,
    DELIVER,
    DEADLINE,
    RELEASE
};

inline constexpr uint_t N_EVENT_KINDS = 5;

struct Event
{
    Time time;
    EventKind kind;
    // the order events were queued in, so that equal times are always handled in the same order
    uint_t sequence;
    // the core of a FINISH or SLICE_END, the message in transit of a DELIVER, the task of a
    // DEADLINE or RELEASE
    uint_t index;
    // the core's dispatch of a FINISH or SLICE_END, the job of a DEADLINE or RELEASE
    uint_t value;

    bool operator>(const Event &other) const
    {
        return std::tie(time, kind, sequence) > std::tie(other.time, other.kind, other.sequence);
    }
};

///
/// @brief The events to come, the earliest first
///
class EventQueue
{
  public:
    void push(Time time, EventKind kind, uint_t index, uint_t value);

    bool empty() const noexcept { return events_.empty(); }

    // The time of the next event; call only when not empty
    Time next_time() const { return events_.top().time; }

    // Take the next event out of the queue
    Event pop();

  private:
    std::priority_queue<Event, std::vector<Event>, std::greater<Event>> events_;
    uint_t n_pushed_{0};
};

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_STACK_EVENTS_H
