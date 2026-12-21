#ifndef BITSIM_SYSTEMS_CHRONO_SYSTEM_H
#define BITSIM_SYSTEMS_CHRONO_SYSTEM_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"

#include <chrono/collision/ChCollisionSystem.h>
#include <chrono/physics/ChSystem.h>

#include <optional>

namespace bitsim
{
namespace systems
{

///
/// @ingroup bitsim_systems
/// @brief How setup_chrono_system() sets up a Chrono system
///
/// @details The defaults are for a robot on the ground: gravity along -z, and the Bullet collision
/// system, without which no wheel touches the ground and no ray strikes anything.
///
struct ChronoSystemConfig
{
    ///
    /// The gravitational acceleration [m/s^2]
    ///
    RealColVec3d gravity{0.0, 0.0, -consts::maths::G};

    ///
    /// The collision system; none for a system whose bodies never touch, which no ray is cast in
    ///
    std::optional<chrono::ChCollisionSystem::Type> collision_system{
        chrono::ChCollisionSystem::Type::BULLET};
};

///
/// @ingroup bitsim_systems
/// @brief Set the system's gravity and collision system as the config says
///
void setup_chrono_system(chrono::ChSystem &system, const ChronoSystemConfig &config = {});

} // namespace systems
} // namespace bitsim

#endif // BITSIM_CHRONO
#endif // BITSIM_SYSTEMS_CHRONO_SYSTEM_H
