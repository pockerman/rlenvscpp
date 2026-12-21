#ifndef BITSIM_SENSORS_MESSAGES_SENSOR_READING_H
#define BITSIM_SENSORS_MESSAGES_SENSOR_READING_H

#include "bitsim/bitsim_types.h"

#include <vector>

namespace bitsim
{
namespace sensors
{

///
/// @ingroup bitsim_sensors
/// @brief What a sensor read: the values of SensorBase::read_values(), in the order and units
/// its sensor documents, such as an IMU's specific force and angular velocity
///
struct SensorReading
{
    std::vector<real_t> values;
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_MESSAGES_SENSOR_READING_H
