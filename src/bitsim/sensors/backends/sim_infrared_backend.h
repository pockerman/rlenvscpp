#ifndef BITSIM_SENSORS_BACKENDS_SIM_INFRARED_BACKEND_H
#define BITSIM_SENSORS_BACKENDS_SIM_INFRARED_BACKEND_H

#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/backends/infrared_backend_base.h"
#include "bitsim/worlds/world_base.h"

#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class SIM_InfraredBackend
 * @ingroup bitsim_sensors_backends
 * @brief Simulated infrared reflectance elements, mounted on a body of a world.
 *
 * Each element reads the reflectance of the floor straight below where the body carries it,
 * worlds::WorldBase::floor_reflectance, clamped to [0, 1]. Give the world a floor such as
 * sensors::FloorImage::reflectance.
 */
class SIM_InfraredBackend final : public InfraredBackendBase
{
  public:
    /// It has no errors of its own
    using errors_type = Null;

    static const std::string BACKEND_TYPE;

    ///
    /// @param world The world whose floor the elements read
    /// @param body_name The body of the world they are mounted on
    /// @throws std::invalid_argument With no world
    ///
    SIM_InfraredBackend(std::shared_ptr<const worlds::WorldBase> world,
                        const std::string &body_name);

    ///
    /// @return The reflectance under every element, in [0, 1]
    ///
    std::vector<real_t> read_values() override;

    const worlds::SensorMount &mount() const noexcept { return mount_; }

  private:
    worlds::SensorMount mount_;
};

} // namespace sensors::backends
} // namespace bitsim

#endif // BITSIM_SENSORS_BACKENDS_SIM_INFRARED_BACKEND_H
