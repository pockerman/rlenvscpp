#include "bitsim/sensors/backends/magnetometer_backend_base.h"
#include "bitsim/bitsim_config.h"

#include "bitsim/sensors/backends/mqtt_magnetometer_backend.h"
#include "bitsim/sensors/backends/sim_magnetometer_backend.h"

#include <stdexcept>

namespace bitsim
{
namespace sensors::backends
{

MagnetometerBackendBase::MagnetometerBackendBase(const std::string &backend_type)
    : SensorBackendBase(backend_type)
{
    set_n_read_values(3);
}

std::shared_ptr<MagnetometerBackendBase>
MagnetometerBackendBase::create(const std::string &backend_type)
{
    if (backend_type == SIM_MagnetometerBackend::BACKEND_TYPE)
    {
        return std::make_shared<SIM_MagnetometerBackend>();
    }
    if (backend_type == "MQTT")
    {
#ifdef BITSIM_MQTT
        return std::make_shared<MQTT_MagnetometerBackend>();
#else
        throw std::runtime_error("The MQTT magnetometer backend needs bitsim built with MQTT");
#endif
    }
    throw std::runtime_error("Unknown magnetometer backend type: " + backend_type);
}

void MagnetometerBackendBase::load(const nlohmann::json &j)
{
    if (j.contains("update_rate"))
    {
        const auto rate = j.at("update_rate").get<real_t>();
        if (rate <= 0.0)
        {
            throw std::logic_error("A magnetometer needs a positive update_rate");
        }
        set_sampling_period(1.0 / rate);
    }
}

} // namespace sensors::backends
} // namespace bitsim
