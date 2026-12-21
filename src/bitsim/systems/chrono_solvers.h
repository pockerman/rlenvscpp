#ifndef BITSIM_SYSTEMS_CHRONO_SOLVERS_H
#define BITSIM_SYSTEMS_CHRONO_SOLVERS_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "bitsim/bitsim_types.h"

#include <chrono/physics/ChSystem.h>
#include <chrono/solver/ChSolver.h>

namespace bitsim
{
namespace systems
{

///
/// @brief The most iterations an iterative solver takes a step, by default
///
inline const uint_t SOLVER_MAX_ITERATIONS = 40;

///
/// @ingroup bitsim_systems
/// @brief The solver setup_chrono_solver() gives a Chrono system
///
/// @details By default the Barzilai-Borwein solver, at most 40 iterations a step: quick enough for
/// a robot that runs in real time, against real hardware or a camera.
///
struct ChronoSolverConfig
{
    chrono::ChSolver::Type type{chrono::ChSolver::Type::BARZILAIBORWEIN};

    ///
    /// The most iterations a step, positive; a direct solver does not iterate, and ignores it
    ///
    uint_t max_iterations{SOLVER_MAX_ITERATIONS};
};

///
/// @ingroup bitsim_systems
/// @brief Give the system the solver the config says
/// @throws std::invalid_argument With no iterations, before the system is changed
///
void setup_chrono_solver(chrono::ChSystem &system, const ChronoSolverConfig &config = {});

} // namespace systems
} // namespace bitsim

#endif // BITSIM_CHRONO
#endif // BITSIM_SYSTEMS_CHRONO_SOLVERS_H
