#include "bitsim/sensors/sensor_base.h"

#include <stdexcept>
#include <string>
#include <utility>

namespace bitsim
{
namespace sensors
{

std::string SensorBase::backend_type_str() const { return bitsim::consts::INVALID_STR; }
std::string SensorBase::sensor_units() const { return bitsim::consts::INVALID_STR; }

void SensorBase::set_values(std::vector<real_t> values)
{
    if (!values_.empty() && values.size() != values_.size())
    {
        throw std::invalid_argument("SensorBase " + sensor_name_ + ": " +
                                    std::to_string(values.size()) + " values, not " +
                                    std::to_string(values_.size()));
    }
    values_ = std::move(values);
}

} // namespace sensors
} // namespace bitsim