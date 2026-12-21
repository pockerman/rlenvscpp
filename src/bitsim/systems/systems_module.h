#ifndef BITSIM_SYSTEMS_SYSTEMS_MODULE_H
#define BITSIM_SYSTEMS_SYSTEMS_MODULE_H

/**
 * @defgroup bitsim_systems bitsim::systems
 * @brief The physics systems simulations run in, and how they are set up.
 *
 * - setup_chrono_system() and ChronoSystemConfig: a Chrono system's gravity and collision system;
 * - setup_chrono_solver() and ChronoSolverConfig: the solver it steps with.
 *
 * They need Chrono. The worlds, bitsim::worlds, add what is in a system: the ground and the boxes
 * on it.
 */

namespace bitsim
{
///
/// @brief The physics systems simulations run in, and how they are set up
///
namespace systems
{
}
} // namespace bitsim

#endif // BITSIM_SYSTEMS_SYSTEMS_MODULE_H
