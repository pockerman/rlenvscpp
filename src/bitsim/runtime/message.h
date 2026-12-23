#ifndef BITSIM_RUNTIME_MESSAGE_H
#define BITSIM_RUNTIME_MESSAGE_H

#include "bitsim/bitsim_types.h"

#include <memory>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A message on a topic: its value, and when the data behind it was produced
///
/// @details T is any type: a sensor's message, such as sensors::IMUMessage, a geometry::Pose, a
/// control::cmds::DiffDriveVelocityCmd. The value is shared, not copied, by the subscribers that
/// receive it.
///
template <typename T> struct Message
{
    /// @brief The value, shared by every subscriber that receives it
    std::shared_ptr<const T> data;

    /// @brief The publisher's clock when its job produced the value [s]: for a sensor driver,
    /// when it read the sensor. Each process has its own clock, so stamps from two processes may
    /// not agree
    real_t stamp{0.0};

    /// @brief The true time of the oldest sensor reading the value comes from [s]. A task's outputs
    /// inherit the oldest origin of the messages its job read; a job that read none is the origin
    /// of what it publishes. The time from the origin to when the value is used is the data's age
    real_t origin{0.0};

    /// @brief The message's number on its topic: 0, 1, 2, ... in the order they were published
    uint_t sequence{0};
    /// @brief The subscriber's clock when the message arrived in its queue, without the clock's
    /// noise [s]: the receive timestamp a network stack gives a packet. With the publisher's stamp
    /// it is what a synchronisation task measures a clock's offset from
    real_t received{0.0};

    const T &value() const { return *data; }
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_MESSAGE_H
