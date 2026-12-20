#ifndef BITSIM_RUNTIME_TOPIC_ENDPOINTS_H
#define BITSIM_RUNTIME_TOPIC_ENDPOINTS_H

/**
 * \file
 * \brief The two ends of a topic, as a task holds them: a Subscription to read its messages and a
 * Publisher to send them. Both are handles that TaskContextBase hands out.
 */

#include "bitsim/bitsim_types.h"

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A task's subscription to a topic of messages of type T, from
/// TaskContextBase::subscribe()
///
template <typename T> class Subscription
{
  public:
    Subscription() = default;
    explicit Subscription(uint_t id) : id_(id) {}
    uint_t id() const noexcept { return id_; }

  private:
    uint_t id_{0};
};

///
/// @ingroup bitsim_runtime
/// @brief What a task publishes messages of type T on a topic with, from
/// TaskContextBase::advertise()
///
template <typename T> class Publisher
{
  public:
    Publisher() = default;
    explicit Publisher(uint_t id) : id_(id) {}
    uint_t id() const noexcept { return id_; }

  private:
    uint_t id_{0};
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_TOPIC_ENDPOINTS_H
