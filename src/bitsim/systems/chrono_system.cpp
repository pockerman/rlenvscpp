#include "bitsim/systems/chrono_system.h"

#ifdef BITSIM_CHRONO

namespace bitsim
{
namespace systems
{

void setup_chrono_system(chrono::ChSystem &system, const ChronoSystemConfig &config)
{
    system.SetGravitationalAcceleration(
        chrono::ChVector3d(config.gravity.x(), config.gravity.y(), config.gravity.z()));
    if (config.collision_system)
    {
        system.SetCollisionSystemType(*config.collision_system);
    }
}

} // namespace systems
} // namespace bitsim

#endif // BITSIM_CHRONO
