#include "bitsim/sensors/backends/battery_monitor_backend_base.h"

#include "bitsim/bitsim_config.h"
#include "bitsim/sensors/backends/mqtt_battery_monitor_backend.h"
#include "bitsim/sensors/backends/sim_battery_monitor_backend.h"

#include <stdexcept>

namespace bitsim
{
namespace sensors::backends
{

BatteryMonitorBackendBase::BatteryMonitorBackendBase(const std::string &backend_type)
    : SensorBackendBase(backend_type)
{
    set_n_read_values(4);
}

std::shared_ptr<BatteryMonitorBackendBase>
BatteryMonitorBackendBase::create(const std::string &backend_type)
{
    if (backend_type == SIM_BatteryMonitorBackend::BACKEND_TYPE)
    {
        return std::make_shared<SIM_BatteryMonitorBackend>();
    }
    if (backend_type == "MQTT")
    {
#ifdef BITSIM_MQTT
        return std::make_shared<MQTT_BatteryMonitorBackend>();
#else
        throw std::runtime_error("The MQTT battery monitor backend needs bitsim built with MQTT");
#endif
    }
    throw std::runtime_error("Unknown battery monitor backend type: " + backend_type);
}

void BatteryMonitorBackendBase::load(const nlohmann::json &j)
{
    if (j.contains("update_rate"))
    {
        const auto rate = j.at("update_rate").get<real_t>();
        if (!(rate > 0.0))
        {
            throw std::logic_error("A battery monitor needs a positive update_rate");
        }
        set_sampling_period(1.0 / rate);
    }
}

} // namespace sensors::backends
} // namespace bitsim
