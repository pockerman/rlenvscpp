#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/systems/chrono_solvers.h"
#include "bitsim/systems/chrono_system.h"

#include <chrono/collision/ChCollisionSystem.h>
#include <chrono/collision/bullet/ChCollisionSystemBullet.h>
#include <chrono/physics/ChSystemNSC.h>
#include <chrono/solver/ChIterativeSolver.h>
#include <chrono/solver/ChSolver.h>

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>

namespace
{

using bitsim::real_t;
using bitsim::systems::ChronoSolverConfig;
using bitsim::systems::ChronoSystemConfig;
using bitsim::systems::setup_chrono_solver;
using bitsim::systems::setup_chrono_system;

const real_t G = bitsim::consts::maths::G;

} // namespace

TEST(TestChronoSystem, ByDefaultGravityAlongMinusZAndBullet)
{
    chrono::ChSystemNSC system;
    setup_chrono_system(system);

    const auto gravity = system.GetGravitationalAcceleration();
    EXPECT_DOUBLE_EQ(gravity.x(), 0.0);
    EXPECT_DOUBLE_EQ(gravity.y(), 0.0);
    EXPECT_DOUBLE_EQ(gravity.z(), -G);
    ASSERT_NE(system.GetCollisionSystem(), nullptr);
    EXPECT_NE(std::dynamic_pointer_cast<chrono::ChCollisionSystemBullet>(system.GetCollisionSystem()),
              nullptr);
}

TEST(TestChronoSystem, AsTheConfigSays)
{
    chrono::ChSystemNSC system;
    ChronoSystemConfig config;
    config.gravity = {0.0, 0.0, 0.0};
    config.collision_system.reset();
    setup_chrono_system(system, config);

    EXPECT_DOUBLE_EQ(system.GetGravitationalAcceleration().Length(), 0.0);
    EXPECT_EQ(system.GetCollisionSystem(), nullptr);
}

TEST(TestChronoSolver, ByDefaultBarzilaiBorweinAt40Iterations)
{
    chrono::ChSystemNSC system;
    setup_chrono_solver(system);

    EXPECT_EQ(system.GetSolver()->GetType(), chrono::ChSolver::Type::BARZILAIBORWEIN);
    ASSERT_NE(system.GetSolver()->AsIterative(), nullptr);
    EXPECT_EQ(system.GetSolver()->AsIterative()->GetMaxIterations(), 40);
}

TEST(TestChronoSolver, AsTheConfigSays)
{
    chrono::ChSystemNSC iterative;
    ChronoSolverConfig psor;
    psor.type = chrono::ChSolver::Type::PSOR;
    psor.max_iterations = 25;
    setup_chrono_solver(iterative, psor);
    EXPECT_EQ(iterative.GetSolver()->GetType(), chrono::ChSolver::Type::PSOR);
    EXPECT_EQ(iterative.GetSolver()->AsIterative()->GetMaxIterations(), 25);

    // A direct solver does not iterate
    chrono::ChSystemNSC direct;
    ChronoSolverConfig qr;
    qr.type = chrono::ChSolver::Type::SPARSE_QR;
    setup_chrono_solver(direct, qr);
    EXPECT_EQ(direct.GetSolver()->GetType(), chrono::ChSolver::Type::SPARSE_QR);
    EXPECT_EQ(direct.GetSolver()->AsIterative(), nullptr);
}

TEST(TestChronoSolver, RejectsNoIterationsAndLeavesTheSystemAsItWas)
{
    chrono::ChSystemNSC system;
    const auto before = system.GetSolver()->GetType();
    ChronoSolverConfig none;
    none.max_iterations = 0;
    EXPECT_THROW(setup_chrono_solver(system, none), std::invalid_argument);
    EXPECT_EQ(system.GetSolver()->GetType(), before);
}
