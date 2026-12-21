#include "bitsim/systems/chrono_solvers.h"

#ifdef BITSIM_CHRONO

#include <chrono/solver/ChIterativeSolver.h>

#include <stdexcept>

namespace bitsim
{
namespace systems
{

namespace
{

void check_iterations(const ChronoSolverConfig &config)
{
    if (config.max_iterations == 0)
    {
        throw std::invalid_argument("setup_chrono_solver: the most iterations must be positive");
    }
}

} // namespace

void setup_chrono_solver(chrono::ChSystem &system, const ChronoSolverConfig &config)
{
    check_iterations(config);
    system.SetSolverType(config.type);
    if (auto *iterative = system.GetSolver()->AsIterative())
    {
        iterative->SetMaxIterations(static_cast<int>(config.max_iterations));
    }
}

} // namespace systems
} // namespace bitsim

#endif // BITSIM_CHRONO
