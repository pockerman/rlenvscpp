#ifndef BITSIM_SENSORS_BACKENDS_MAGNETOMETER_BACKEND_BASE_H
#define BITSIM_SENSORS_BACKENDS_MAGNETOMETER_BACKEND_BASE_H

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
 * @class MagnetometerBackendBase
 * @ingroup bitsim_sensors_backends
 * @brief Base class for three axis magnetometers, such as a QMC5883L or the magnetometer of an
 * MPU-9250.
 *
 * A backend reads three values: the magnetic field along the axes of the body the magnetometer is
 * on [uT]. Where nothing near it distorts the field, that is the Earth's field, about 25 to 65 uT,
 * whose horizontal part points to magnetic north: see estimation::magnetic_heading().
 */
class MagnetometerBackendBase : public SensorBackendBase
{
  public:
    ///
    /// @brief Create a backend by the name a robot file gives it
    /// @param backend_type SIMULATION for a simulated magnetometer
    /// @throws std::runtime_error If the type is unknown
    ///
    static std::shared_ptr<MagnetometerBackendBase> create(const std::string &backend_type);

    /// UT: micro tesla
    std::string sensor_units() const override { return "UT"; }

    ///
    /// @brief Read the settings of the magnetometer from its section of a robot file,
    /// all optional: `update_rate`, readings per second [1/s]. Backends read their own keys as
    /// well
    ///
    virtual void load(const nlohmann::json &j);

#ifdef BITSIM_CHRONO
    /// A magnetometer is not drawn
    void add_visual_shape(const std::unordered_map<std::string, std::any> &) override {}
#endif

  protected:
    explicit MagnetometerBackendBase(const std::string &backend_type);
};

} // namespace sensors::backends
} // namespace bitsim

#endif // BITSIM_SENSORS_BACKENDS_MAGNETOMETER_BACKEND_BASE_H
