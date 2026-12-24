#ifndef BITSIM_WORLDS_CHRONO_BOX_WORLD_H
#define BITSIM_WORLDS_CHRONO_BOX_WORLD_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "bitsim/bitsim_types.h"
#include "bitsim/worlds/box_world.h"

#include <chrono/assets/ChColor.h>
#include <chrono/physics/ChSystemNSC.h>

namespace bitsim
{
namespace worlds
{

///
/// @ingroup bitsim_worlds
/// @brief How add_chrono_box_world() builds a BoxWorld's walls and obstacles
///
struct ChronoBoxWorldConfig
{
    real_t height{0.6};      ///< of the walls and the obstacles [m]
    real_t thickness{0.2};   ///< of the outer walls, outside the world's rectangle [m]
    real_t friction{0.8};    ///< of their contact material
    real_t restitution{0.1}; ///< of their contact material, in [0, 1]
    chrono::ChColor wall_colour{0.55f, 0.55f, 0.6f};
    chrono::ChColor obstacle_colour{0.9f, 0.55f, 0.2f};
};

///
/// @ingroup bitsim_worlds
/// @brief Build a BoxWorld in a Chrono system: its four outer walls, around the rectangle
/// [0, width] x [0, height], and its obstacles, as fixed boxes standing on z = 0
///
/// @details The floor is not built: add one with add_chrono_ground(). Build the world before the
/// first step, when the collision system takes in the bodies, so that a lidar can see it.
///
/// @throws std::invalid_argument if the height or the thickness is not positive
///
void add_chrono_box_world(chrono::ChSystemNSC &system, const BoxWorld &world,
                          const ChronoBoxWorldConfig &config = {});

} // namespace worlds
} // namespace bitsim

#endif // BITSIM_CHRONO
#endif // BITSIM_WORLDS_CHRONO_BOX_WORLD_H
