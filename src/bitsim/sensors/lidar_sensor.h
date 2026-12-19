#ifndef BITSIM_SENSORS_LIDAR_SENSOR_H
#define BITSIM_SENSORS_LIDAR_SENSOR_H

#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/backends/lidar_backend_base.h"
#include "bitsim/sensors/sensor_base.h"

#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{

/**
 * @class LidarSensor
 * @ingroup bitsim_sensors
 * @brief A 2D scanning lidar: each read is one scan of n_beams() ranges.
 *
 * The beams, their angles and the meaning of the readings are those of its backend, see
 * backends::LidarBackendBase: a range in metres, max_range() when a beam strikes nothing, and 0
 * when it has no valid return. bearings() gives the angle of every beam, for example for
 * planning::ProbabilityGrid::integrate_scan().
 */
class LidarSensor final : public SensorBase
{
  public:
    /// @brief The type of the sensor
    static const std::string SENSOR_TYPE;

    ///
    /// @brief Create a lidar with a backend of the given type, see
    /// backends::LidarBackendBase::create()
    ///
    static std::shared_ptr<LidarSensor>
    create(const std::string &backend_type, const std::string &name,
           std::shared_ptr<const worlds::WorldBase> world = nullptr,
           const std::string &body_name = "");

    ///
    /// @param backend The backend that scans
    /// @param name The name of the sensor
    ///
    LidarSensor(std::shared_ptr<backends::LidarBackendBase> backend, const std::string &name);

    /// @brief Size the readings to the backend's beams, and enable the sensor
    void init() override;

    ///
    /// @brief Scan
    /// @return n_beams() ranges; the last ones if the sensor is not enabled
    ///
    const std::vector<real_t> &read_values() override;

    std::string backend_type_str() const override { return backend_->backend_type_str(); }

    std::string sensor_units() const override { return backend_->sensor_units(); }

    std::shared_ptr<backends::SensorBackendBase> backend_ptr() const override { return backend_; }

    /// @return The backend, with the beams and the range limits of the lidar
    std::shared_ptr<backends::LidarBackendBase> lidar_backend() const noexcept { return backend_; }

    /// @return How many beams a scan has
    uint_t n_beams() const noexcept { return backend_->n_beams(); }

    /// @return The angle of every beam from the body's x axis [rad]
    std::vector<real_t> bearings() const;

  private:
    std::shared_ptr<backends::LidarBackendBase> backend_;
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_LIDAR_SENSOR_H
