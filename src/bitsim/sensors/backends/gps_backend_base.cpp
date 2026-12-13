#include "bitsim/sensors/backends/gps_backend_base.h"
#include "bitsim/bitsim_config.h"

#include "bitsim/sensors/backends/mqtt_gps_backend.h"
#include "bitsim/sensors/backends/sim_gps_backend.h"

#include <stdexcept>

namespace bitsim
{
namespace sensors
{

std::vector<real_t> GPSFix::values() const
{
    return {valid ? 1.0 : 0.0, position.latitude, position.longitude, position.altitude,
            velocity[0],       velocity[1],       velocity[2]};
}

GPSFix GPSFix::from_values(const std::vector<real_t> &values, real_t time)
{
    if (values.size() != 7)
    {
        throw std::invalid_argument("GPSFix: a fix is seven values");
    }
    GPSFix fix;
    fix.valid = values[0] > 0.5;
    fix.time = time;
    fix.position = {values[1], values[2], values[3]};
    fix.velocity = {values[4], values[5], values[6]};
    return fix;
}

namespace backends
{

GPSBackendBase::GPSBackendBase(const std::string &backend_type) : SensorBackendBase(backend_type)
{
    set_n_read_values(7);
}

std::shared_ptr<GPSBackendBase> GPSBackendBase::create(const std::string &backend_type)
{
    if (backend_type == SIM_GPSBackend::BACKEND_TYPE)
    {
        return std::make_shared<SIM_GPSBackend>();
    }
    if (backend_type == "MQTT")
    {
#ifdef BITSIM_MQTT
        return std::make_shared<MQTT_GPSBackend>();
#else
        throw std::runtime_error("The MQTT GPS backend needs bitsim built with MQTT");
#endif
    }
    throw std::runtime_error("Unknown GPS backend type: " + backend_type);
}

} // namespace backends
} // namespace sensors
} // namespace bitsim
