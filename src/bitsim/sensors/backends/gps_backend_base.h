#ifndef BITSIM_SENSORS_BACKENDS_GPS_BACKEND_BASE_H
#define BITSIM_SENSORS_BACKENDS_GPS_BACKEND_BASE_H

#include "bitsim/bitsim_config.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/geometry/geodetic.h"
#include "bitsim/sensors/backends/sensor_backend_base.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{

///
/// @ingroup bitsim_sensors
/// @brief A fix of a GPS receiver: where it was, and how fast it was moving, at a time
///
struct GPSFix
{
    bool valid{false};           ///< false with no fix, as in a tunnel
    real_t time{0.0};            ///< when the receiver measured it [s]
    geometry::Geodetic position; ///< latitude and longitude [degrees], altitude [m]
    std::array<real_t, 3> velocity{0.0, 0.0, 0.0}; ///< east, north and up [m/s]

    /// The fix as the seven values a GPS backend reads
    std::vector<real_t> values() const;

    /// The fix from the seven values a GPS backend reads, with the time
    static GPSFix from_values(const std::vector<real_t> &values, real_t time = 0.0);
};

namespace backends
{

/**
 * @class GPSBackendBase
 * @ingroup bitsim_sensors_backends
 * @brief Base class for GPS receivers, such as a u-blox NEO-M8N.
 *
 * A backend reads seven values: 1 if it has a fix and 0 if not, the latitude and the longitude
 * [degrees], the altitude [m], and the velocity east, north and up [m/s]; see GPSFix.
 */
class GPSBackendBase : public SensorBackendBase
{
  public:
    ///
    /// @brief Create a backend by the name a robot file gives it
    /// @param backend_type SIMULATION for a simulated receiver
    /// @throws std::runtime_error If the type is unknown
    ///
    static std::shared_ptr<GPSBackendBase> create(const std::string &backend_type);

    /// The units of the seven values
    std::string sensor_units() const override { return "FIX,DEG,DEG,M,M/S,M/S,M/S"; }

    /// The last fix
    virtual const GPSFix &fix() const = 0;

    ///
    /// @brief Read the settings from its section of a robot file. Backends read their
    /// own keys
    ///
    virtual void load(const nlohmann::json &j) = 0;

#ifdef BITSIM_CHRONO
    /// A GPS receiver is not drawn
    void add_visual_shape(const std::unordered_map<std::string, std::any> &) override {}
#endif

  protected:
    explicit GPSBackendBase(const std::string &backend_type);
};

} // namespace backends
} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_BACKENDS_GPS_BACKEND_BASE_H
