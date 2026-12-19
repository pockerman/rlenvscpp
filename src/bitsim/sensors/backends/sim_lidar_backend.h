#ifndef BITSIM_SENSORS_BACKENDS_SIM_LIDAR_BACKEND_H
#define BITSIM_SENSORS_BACKENDS_SIM_LIDAR_BACKEND_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/backends/lidar_backend_base.h"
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
 * @class SIM_LidarBackend
 * @ingroup bitsim_sensors_backends
 * @brief A simulated 2D lidar, mounted on a body of a world: it casts one ray per beam into the
 * world.
 *
 * The lidar sits at position() on its body and scans in the body's x-y plane, see
 * LidarBackendBase for the beams and what the readings mean. The body it is mounted on never
 * reflects the rays, so they may start inside it; other bodies of the robot, such as its wheels,
 * do: mount the lidar above them.
 *
 * Until the world is ready, worlds::WorldBase::is_ready(), every beam reads 0, no return: a Chrono
 * world takes its bodies into its collision system at its first step.
 *
 * A real lidar is not exact: see LidarErrors for the noise on each range and the returns lost.
 */
class SIM_LidarBackend final : public LidarBackendBase
{
  public:
    using errors_type = LidarErrors;

    static const std::string BACKEND_TYPE;

    ///
    /// @param world The world the lidar scans
    /// @param body_name The body of the world it is mounted on
    /// @throws std::invalid_argument With no world
    ///
    SIM_LidarBackend(std::shared_ptr<const worlds::WorldBase> world, const std::string &body_name);

    const errors_type &errors() const noexcept { return errors_; }

    ///
    /// @brief Set the errors, and restart the noise generator from their seed
    /// @throws std::logic_error For a negative noise or a dropout outside [0, 1]
    ///
    void set_errors(const errors_type &errors);

    ///
    /// @brief Read the settings, see LidarBackendBase::load(), and the errors, see
    /// LidarErrors::read()
    ///
    void load(const nlohmann::json &j) override;

    ///
    /// @return n_beams() ranges, see LidarBackendBase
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

#endif // BITSIM_SENSORS_BACKENDS_SIM_LIDAR_BACKEND_H
