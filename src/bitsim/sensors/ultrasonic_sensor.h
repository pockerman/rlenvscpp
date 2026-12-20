#ifndef BITSIM_SENSORS_ULTRASONIC_SENSOR_H
#define BITSIM_SENSORS_ULTRASONIC_SENSOR_H

#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/backends/range_sensor_backend_base.h"
#include "bitsim/sensors/sensor_base.h"

#include <memory>
#include <vector>

namespace bitsim
{
namespace sensors
{
/**
 * @class UltrasonicSensor
 * @ingroup bitsim_sensors
 * @brief Class for modelling ultrasonic sensors
 */
class UltrasonicSensor final : public SensorBase
{
  public:
    /**
     * @brief The type of the sensor
     */
    static const std::string SENSOR_TYPE;

    ///
    /// @brief A sensor with a new backend of the given type, see
    /// backends::RangeSensorBackendBase::create
    ///
    static std::shared_ptr<UltrasonicSensor>
    create(const std::string &backend_type, const std::string &name,
           std::shared_ptr<const worlds::WorldBase> world = nullptr,
           const std::string &body_name = "");

    /**
     * @brief Constructor
     * @param backend The backend that measures the range
     * @param name The name of the sensor
     */
    explicit UltrasonicSensor(
        std::shared_ptr<bitsim::sensors::backends::RangeSensorBackendBase> backend,
        const std::string name = bitsim::consts::INVALID_STR);

    /**
     * @brief Initialize the sensor. Set the is is_enabled_ flag to true.
     * and performs any other initializations required by the sensor
     */
    virtual void init();

    /**
     * @brief Reads the sensor values and updates the values held internally
     * @return An instance of str::vector<real_t>
     */
    virtual const std::vector<real_t> &read_values();

    /**
     * @return An instance of std::string of the backend type. If the implementation
     * does not use a specific backend returns bitsim::consts::INVALID_STR
     */
    virtual std::string backend_type_str() const;

    /**
     * @return An instance of std::string indicating the units the sensor is using.
     * If units have not been established this returns bitsim::consts::INVALID_STR
     */
    virtual std::string sensor_units() const;

    virtual std::shared_ptr<backends::SensorBackendBase> backend_ptr() const override
    {
        return backend_;
    }

    ///
    /// @return The backend, with the range of the sensor
    ///
    std::shared_ptr<backends::RangeSensorBackendBase> range_backend() const noexcept
    {
        return backend_;
    }

    ///
    /// @return The distance read last [m]
    ///
    real_t distance() const { return values_.at(0); }

  private:
    /**
     * @brief The backend used for this sensor
     */
    std::shared_ptr<bitsim::sensors::backends::RangeSensorBackendBase> backend_;
};

inline UltrasonicSensor::UltrasonicSensor(
    std::shared_ptr<bitsim::sensors::backends::RangeSensorBackendBase> backend,
    const std::string name)
    : SensorBase(UltrasonicSensor::SENSOR_TYPE, name), backend_(backend)
{
}

inline std::string UltrasonicSensor::backend_type_str() const
{
    return backend_->backend_type_str();
}

inline std::string UltrasonicSensor::sensor_units() const { return backend_->sensor_units(); }

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_ULTRASONIC_SENSOR_H
