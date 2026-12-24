#ifndef BITSIM_RUNTIME_CLOCK_CLOCK_SYNC_MESSAGES_H
#define BITSIM_RUNTIME_CLOCK_CLOCK_SYNC_MESSAGES_H

/**
 * \file
 * \brief The messages of clock synchronisation over topics, as NTP does it over a network: a
 * request, its answer, and what a client measures from it.
 */

#include "bitsim/bitsim_types.h"

#include <string>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A client's request for the time: who asks, and its clock when it asked, t1 [s]
///
struct ClockSyncRequest
{
    std::string client;
    real_t t1{0.0};
};

///
/// @ingroup bitsim_runtime
/// @brief The server's answer to a request: the request's t1, the server's clock when the request
/// arrived, t2, and when it answered, t3 [s]
///
struct ClockSyncResponse
{
    std::string client;
    real_t t1{0.0};
    real_t t2{0.0};
    real_t t3{0.0};
};

///
/// @ingroup bitsim_runtime
/// @brief What a client measured from one answer
///
struct ClockSyncMeasurement
{
    /// @brief The client's clock when the answer arrived, t4 [s]
    real_t time{0.0};

    /// @brief How far the server's clock was ahead of the client's [s]
    real_t offset{0.0};

    /// @brief The time the request and the answer took on their topics, together [s]
    real_t delay{0.0};
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_CLOCK_CLOCK_SYNC_MESSAGES_H
