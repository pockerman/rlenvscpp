#ifndef BITSIM_SENSORS_SENSOR_BASE_H
#define BITSIM_SENSORS_SENSOR_BASE_H

#include "../bitsim_consts.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/backends/sensor_backend_base.h"

#include <stdexcept>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{
/**
 * @class SensorBase
 * @ingroup bitsim_sensors
 * @brief Class for modelling sensors. A sensor is a device and has:
 * - a sampling period, how often a SensorManager reads it
 * - enabled/disabled
 * - Last value
 * - Sensor units
 * Implementations can utilize noise and resolution.
 *
 * read_values() reads the sensor whenever it is called. The sampling period only tells a
 * SensorManager how often to call it; see SensorManager::update.
 */
class SensorBase
{
  public:
    /**
     * @brief Destructor
     */
    virtual ~SensorBase() = default;

    /**
     * @brief Initialize the sensor. Set the is is_enabled_ flag to true.
     * and performs any other initializations required by the sensor
     */
    virtual void init() = 0;

    /**
     * @return Reads the sensor values and updates the values held internally
     */
    virtual const std::vector<real_t> &read_values() = 0;

    /**
     * @return An instance of std::string of the backend type. If the implementation
     * does not use a specific backend returns bitsim::consts::INVALID_STR
     */
    virtual std::string backend_type_str() const = 0;

    /**
     * @return An instance of std::string indicating the units the sensor is using.
     * If units have not been established this returns bitsim::consts::INVALID_STR
     */
    virtual std::string sensor_units() const = 0;

    /**
     * @brief Returns true if the sensor is enabled
     * @return
     */
    bool is_enabled() const noexcept { return is_enabled_; }

    /**
     * @brief Set the is_enabled_ flag to true
     */
    void enable() noexcept { is_enabled_ = true; }

    /**
     * @brief Disable the sensor
     */
    void disable() noexcept { is_enabled_ = false; }

    ///
    /// @return How long a SensorManager waits between reads [s]. Zero, the default, means a read
    /// at every SensorManager::update
    ///
    real_t sampling_period() const noexcept { return sampling_period_; }

    ///
    /// @brief Set how long a SensorManager waits between reads [s], zero or positive
    ///
    void set_sampling_period(real_t period)
    {
        if (!(period >= 0.0))
        {
            throw std::invalid_argument("SensorBase: the sampling period must not be negative");
        }
        sampling_period_ = period;
    }

    ///
    /// @return The reads per second, the inverse of the sampling period; zero if the sensor is
    /// read at every SensorManager::update [Hz]
    ///
    real_t update_rate() const noexcept
    {
        return sampling_period_ > 0.0 ? 1.0 / sampling_period_ : 0.0;
    }

    ///
    /// @brief Set the reads per second [Hz], zero or positive. Zero means a read at every
    /// SensorManager::update
    ///
    void set_update_rate(real_t rate)
    {
        if (!(rate >= 0.0))
        {
            throw std::invalid_argument("SensorBase: the update rate must not be negative");
        }
        sampling_period_ = rate > 0.0 ? 1.0 / rate : 0.0;
    }

    /**
     * @return Read reference to the last values read by the sensor
     */
    const std::vector<real_t> &last_read_values() const noexcept { return values_; }

    ///
    /// @brief Take values as if the sensor had read them, so that last_read_values() and the
    /// sensor's own getters return them
    ///
    /// @details For a reading that arrived in a message: in a StackSimulation, a SensorTask reads
    /// the sensor and publishes the values, and runtime::DiffDriveAppTasks puts them back in the
    /// sensor before the application sees it. The sensor's next read replaces them, as a read does;
    /// a sensor whose read builds on its last values would build on these.
    ///
    /// @throws std::invalid_argument if the sensor has values and these are not as many
    ///
    void set_values(std::vector<real_t> values);

    /**
     * @return An instance of std::string with the name of the sensor
     */
    std::string sensor_name() const noexcept { return sensor_name_; }

    /**
     * @brief Set the sensor name
     * @param sensor_name The sensor name to set
     */
    void set_sensor_name(const std::string &sensor_name) noexcept { sensor_name_ = sensor_name; }

    /**
     * @return An instance of std::string with the type of the sensor
     */
    std::string sensor_type() const noexcept { return sensor_type_; }

    virtual std::shared_ptr<backends::SensorBackendBase> backend_ptr() const
    {
        return backend_ptr_;
    }

  protected:
    /**
     * @param sensor_type The type of the sensor
     * @param sensor_name The name of the sensor
     */
    explicit SensorBase(const std::string &sensor_type,
                        const std::string &sensor_name = bitsim::consts::INVALID_STR);

    /**
     * @brief The values last read by the sensor
     */
    std::vector<real_t> values_;

    ///
    /// @brief Pointer to backend tha actually handles the sensor
    ///
    std::shared_ptr<backends::SensorBackendBase> backend_ptr_;

  private:
    /**
     * @brief The type of the sensor
     */
    const std::string sensor_type_;

    /**
     * @brief The name of the sensor
     */
    std::string sensor_name_{bitsim::consts::INVALID_STR};

    /**
     * @brief Flag indicating if the sensor is enabled
     */
    bool is_enabled_{false};

    /**
     * @brief How long a SensorManager waits between reads [s]; zero reads at every update
     */
    real_t sampling_period_{0.0};
};

inline SensorBase::SensorBase(const std::string &sensor_type, const std::string &sensor_name)
    : values_(), sensor_type_(sensor_type), sensor_name_(sensor_name)
{
}

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_SENSOR_BASE_H
