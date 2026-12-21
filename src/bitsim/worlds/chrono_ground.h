#ifndef BITSIM_WORLDS_CHRONO_GROUND_H
#define BITSIM_WORLDS_CHRONO_GROUND_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "bitsim/bitsim_types.h"

#include <chrono/assets/ChColor.h>
#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChContactMaterialNSC.h>
#include <chrono/physics/ChSystem.h>
#include <chrono/physics/ChSystemNSC.h>

#include <memory>
#include <optional>

namespace bitsim
{
namespace worlds
{

///
/// @brief The iterations of the quick solver, use_quick_chrono_solver(), by default
///
inline const uint_t QUICK_SOLVER_ITERATIONS = 40;

///
/// @brief The thickness of the ground box [m]: its top face is at z = 0
///
inline const real_t GROUND_THICKNESS = 0.1;

///
/// @brief The density of the ground box [kg/m^3]; it is fixed, so its mass does not matter
///
inline const real_t GROUND_DENSITY = 1000.0;

///
/// @ingroup bitsim_worlds
/// @brief The ground a robot drives on: a fixed box, its top face at z = 0
///
struct ChronoGroundConfig
{
    real_t size_x{20.0};     ///< [m]
    real_t size_y{20.0};     ///< [m]
    real_t centre_x{0.0};    ///< [m]
    real_t centre_y{0.0};    ///< [m]
    real_t friction{0.8};    ///< of its contact material
    real_t restitution{0.1}; ///< of its contact material, in [0, 1]

    ///
    /// Whether the box is drawn; an example may draw the floor otherwise, as a grid
    ///
    bool visible{true};

    ///
    /// The colour of the box when it is drawn; Chrono's default if none
    ///
    std::optional<chrono::ChColor> colour;
};

///
/// @ingroup bitsim_worlds
/// @brief Set up a system for a robot on the ground: gravity along -z, and the Bullet collision
/// system, without which no wheel touches the ground and no ray strikes anything
///
void setup_chrono_system(chrono::ChSystem &system);

///
/// @ingroup bitsim_worlds
/// @brief Use the Barzilai-Borwein solver, at most max_iterations a step: quick enough for a robot
/// that runs in real time, against real hardware or a camera
///
void use_quick_chrono_solver(chrono::ChSystem &system,
                             uint_t max_iterations = QUICK_SOLVER_ITERATIONS);

///
/// @ingroup bitsim_worlds
/// @brief A contact material for non-smooth contacts, for the ground and the boxes on it
/// @throws std::invalid_argument With a negative friction, or a restitution outside [0, 1]
///
std::shared_ptr<chrono::ChContactMaterialNSC> make_chrono_material(real_t friction,
                                                                   real_t restitution);

///
/// @ingroup bitsim_worlds
/// @brief Add the ground to the system: a fixed box, its top face at z = 0
/// @return The box
/// @throws std::invalid_argument With a size that is not positive, or a material
/// make_chrono_material() refuses
///
std::shared_ptr<chrono::ChBodyEasyBox> add_chrono_ground(chrono::ChSystemNSC &system,
                                                         const ChronoGroundConfig &config = {});

} // namespace worlds
} // namespace bitsim

#endif // BITSIM_CHRONO
#endif // BITSIM_WORLDS_CHRONO_GROUND_H
