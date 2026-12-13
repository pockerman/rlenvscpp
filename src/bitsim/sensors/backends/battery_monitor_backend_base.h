#ifndef BITSIM_SENSORS_BACKENDS_BATTERY_MONITOR_BACKEND_BASE_H
#define BITSIM_SENSORS_BACKENDS_BATTERY_MONITOR_BACKEND_BASE_H

#include "bitsim/bitsim_config.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/backends/sensor_backend_base.h"

#include <memory>
#include <string>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class BatteryMonitorBackendBase
 * @ingroup bitsim_sensors_backends
 * @brief Base class for battery monitors, such as an INA219, that measure the voltage at the
 * terminals of a battery and the current drawn from it.
 *
 * A backend reads four values: the voltage [V], the current [A], negative while the battery
 * charges, the state of charge, from 0 empty to 1 full, or NaN if the monitor does not know it, and
 * 1 if the protection has cut the battery off, else 0.
 */
class BatteryMonitorBackendBase : public SensorBackendBase
{
  public:
    ///
    /// @brief A backend of the given type: SIMULATION, or MQTT for a monitor on a board
    /// @throws std::runtime_error For another type, or MQTT without bitsim built with MQTT
    ///
    static std::shared_ptr<BatteryMonitorBackendBase> create(const std::string &backend_type);

    std::string sensor_units() const override { return "V,A,1,1"; }

    ///
    /// @brief Read the settings: `update_rate` [Hz], optional
    ///
    virtual void load(const nlohmann::json &j);

#ifdef BITSIM_CHRONO
    void add_visual_shape(const std::unordered_map<std::string, std::any> &) override {}
#endif

  protected:
    explicit BatteryMonitorBackendBase(const std::string &backend_type);
};

} // namespace sensors::backends
} // namespace bitsim

#endif // BITSIM_SENSORS_BACKENDS_BATTERY_MONITOR_BACKEND_BASE_H
