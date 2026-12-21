#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/worlds/chrono_ground.h"

#include <chrono/collision/ChCollisionSystem.h>
#include <chrono/collision/bullet/ChCollisionSystemBullet.h>
#include <chrono/physics/ChSystemNSC.h>
#include <chrono/solver/ChIterativeSolverVI.h>
#include <chrono/solver/ChSolver.h>

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>

namespace
{

using bitsim::real_t;
using bitsim::worlds::add_chrono_ground;
using bitsim::worlds::ChronoGroundConfig;
using bitsim::worlds::make_chrono_material;
using bitsim::worlds::setup_chrono_system;
using bitsim::worlds::use_quick_chrono_solver;

const real_t G = bitsim::consts::maths::G;

} // namespace

TEST(TestChronoGround, TheSystemHasGravityAndCollisions)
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

TEST(TestChronoGround, TheQuickSolverIsBarzilaiBorwein)
{
    chrono::ChSystemNSC system;
    use_quick_chrono_solver(system, 25);

    EXPECT_EQ(system.GetSolver()->GetType(), chrono::ChSolver::Type::BARZILAIBORWEIN);
    EXPECT_EQ(system.GetSolver()->AsIterative()->GetMaxIterations(), 25);
}

TEST(TestChronoGround, TheGroundIsAFixedBoxWithItsTopAtZero)
{
    chrono::ChSystemNSC system;
    setup_chrono_system(system);
    ChronoGroundConfig config;
    config.size_x = 4.0;
    config.size_y = 2.0;
    config.centre_x = 1.0;
    config.centre_y = -0.5;
    const auto ground = add_chrono_ground(system, config);

    ASSERT_NE(ground, nullptr);
    EXPECT_EQ(ground->GetSystem(), &system);
    EXPECT_TRUE(ground->IsFixed());
    EXPECT_TRUE(ground->IsCollisionEnabled());
    // The box is 0.1 m thick, so its centre is 0.05 m below z = 0
    EXPECT_DOUBLE_EQ(ground->GetPos().x(), 1.0);
    EXPECT_DOUBLE_EQ(ground->GetPos().y(), -0.5);
    EXPECT_DOUBLE_EQ(ground->GetPos().z(), -0.05);

    // A ray straight down from 1 m above a point of the ground strikes its top face at z = 0;
    // beside the ground it strikes nothing. The collision shapes are in place after a step
    system.DoStepDynamics(0.001);
    chrono::ChCollisionSystem::ChRayhitResult hit;
    ASSERT_TRUE(system.GetCollisionSystem()->RayHit({2.5, 0.0, 1.0}, {2.5, 0.0, -1.0}, hit));
    EXPECT_NEAR(hit.abs_hitPoint.z(), 0.0, 1.0e-6);
    EXPECT_FALSE(system.GetCollisionSystem()->RayHit({3.5, 0.0, 1.0}, {3.5, 0.0, -1.0}, hit));
}

TEST(TestChronoGround, TheMaterialIsAsGiven)
{
    const auto material = make_chrono_material(0.8, 0.1);
    EXPECT_FLOAT_EQ(material->GetStaticFriction(), 0.8f);
    EXPECT_FLOAT_EQ(material->GetSlidingFriction(), 0.8f);
    EXPECT_FLOAT_EQ(material->GetRestitution(), 0.1f);
}

TEST(TestChronoGround, RejectsWhatCannotBe)
{
    EXPECT_THROW(make_chrono_material(-0.1, 0.1), std::invalid_argument);
    EXPECT_THROW(make_chrono_material(0.8, -0.1), std::invalid_argument);
    EXPECT_THROW(make_chrono_material(0.8, 1.1), std::invalid_argument);

    chrono::ChSystemNSC system;
    ChronoGroundConfig flat;
    flat.size_y = 0.0;
    EXPECT_THROW(add_chrono_ground(system, flat), std::invalid_argument);
    ChronoGroundConfig bouncy;
    bouncy.restitution = 2.0;
    EXPECT_THROW(add_chrono_ground(system, bouncy), std::invalid_argument);
    EXPECT_EQ(system.GetBodies().size(), 0u);
}
