#ifndef BITSIM_SENSORS_BACKENDS_SIM_IMU_BACKEND_H
#define BITSIM_SENSORS_BACKENDS_SIM_IMU_BACKEND_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/backends/imu_backend_base.h"
#include "bitsim/sensors/backends/sensor_errors.h"
#include "bitsim/worlds/world_base.h"

#include <memory>
#include <random>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class SIM_IMUBackend
 * @ingroup bitsim_sensors_backends
 * @brief A simulated IMU, mounted on a body of a world.
 *
 * The accelerometer reads the specific force at the point where the IMU sits, the acceleration
 * of that point minus gravity, and the gyroscope the angular velocity of the body, both along the
 * body's axes. With the body at rest on level ground the accelerometer reads +g along z.
 *
 * A real gyroscope has a bias, a small rate it reads when it is still, and noise. Integrated over
 * time, the bias makes a heading drift by bias x time. The backend adds both, see IMUErrors.
 */
class SIM_IMUBackend final : public IMUBackendBase
{
  public:
    using errors_type = IMUErrors;

    static const std::string BACKEND_TYPE;

    ///
    /// @param world The world the IMU measures
    /// @param body_name The body of the world it is mounted on
    /// @throws std::invalid_argument With no world
    ///
    SIM_IMUBackend(std::shared_ptr<const worlds::WorldBase> world, const std::string &body_name);

    const errors_type &errors() const noexcept { return errors_; }

    ///
    /// @brief Set the errors, and restart the noise generator from their seed
    /// @throws std::logic_error For a negative noise
    ///
    void set_errors(const errors_type &errors);

    ///
    /// @brief Read the settings, see IMUBackendBase::load(), and the errors, see IMUErrors::read()
    ///
    void load(const nlohmann::json &j) override;

    ///
    /// @return The specific force [m/s^2] and the angular velocity [rad/s], along the body's axes
    ///
    std::vector<real_t> read_values() override;

    const worlds::SensorMount &mount() const noexcept { return mount_; }

  private:
    worlds::SensorMount mount_;
    errors_type errors_;
    std::mt19937 generator_;
};

} // namespace sensors::backends
} // namespace bitsim

#endif // BITSIM_SENSORS_BACKENDS_SIM_IMU_BACKEND_H
