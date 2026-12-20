#include "bitsim/sensors/lidar_sensor.h"

#include <stdexcept>
#include <string>

namespace bitsim
{
namespace sensors
{

const std::string LidarSensor::SENSOR_TYPE = "LidarSensor";

std::shared_ptr<LidarSensor> LidarSensor::create(const std::string &backend_type,
                                                 const std::string &name,
                                                 std::shared_ptr<const worlds::WorldBase> world,
                                                 const std::string &body_name)
{
    return std::make_shared<LidarSensor>(
        backends::LidarBackendBase::create(backend_type, std::move(world), body_name), name);
}

LidarSensor::LidarSensor(std::shared_ptr<backends::LidarBackendBase> backend,
                         const std::string &name)
    : SensorBase(LidarSensor::SENSOR_TYPE, name), backend_(std::move(backend))
{
    if (!backend_)
    {
        throw std::invalid_argument("LidarSensor: no backend");
    }
}

void LidarSensor::init()
{
    values_.assign(backend_->n_beams(), 0.0);
    enable();
}

const std::vector<real_t> &LidarSensor::read_values()
{
    if (!is_enabled())
    {
        return values_;
    }
    auto ranges = backend_->read_values();
    if (ranges.size() != backend_->n_beams())
    {
        throw std::logic_error("The lidar backend read " + std::to_string(ranges.size()) +
                               " ranges, not " + std::to_string(backend_->n_beams()));
    }
    values_ = std::move(ranges);
    return values_;
}

std::vector<real_t> LidarSensor::bearings() const
{
    std::vector<real_t> angles(backend_->n_beams());
    for (uint_t i = 0; i < angles.size(); ++i)
    {
        angles[i] = backend_->angle(i);
    }
    return angles;
}

} // namespace sensors
} // namespace bitsim
