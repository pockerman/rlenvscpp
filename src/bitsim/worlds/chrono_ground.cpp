#include "bitsim/worlds/chrono_ground.h"

#ifdef BITSIM_CHRONO

#include "bitsim/bitsim_consts.h"

#include <chrono/collision/ChCollisionSystem.h>
#include <chrono/solver/ChIterativeSolverVI.h>
#include <chrono/solver/ChSolver.h>

#include <stdexcept>

namespace bitsim
{
namespace worlds
{

namespace
{

void check_material(real_t friction, real_t restitution)
{
    if (friction < 0.0)
    {
        throw std::invalid_argument("make_chrono_material: the friction must not be negative");
    }
    if (restitution < 0.0 || restitution > 1.0)
    {
        throw std::invalid_argument("make_chrono_material: the restitution must be in [0, 1]");
    }
}

void check_ground_size(const ChronoGroundConfig &config)
{
    if (config.size_x <= 0.0 || config.size_y <= 0.0)
    {
        throw std::invalid_argument("add_chrono_ground: the size must be positive");
    }
}

} // namespace

void setup_chrono_system(chrono::ChSystem &system)
{
    system.SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, -consts::maths::G));
    system.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
}

void use_quick_chrono_solver(chrono::ChSystem &system, uint_t max_iterations)
{
    system.SetSolverType(chrono::ChSolver::Type::BARZILAIBORWEIN);
    system.GetSolver()->AsIterative()->SetMaxIterations(static_cast<int>(max_iterations));
}

std::shared_ptr<chrono::ChContactMaterialNSC> make_chrono_material(real_t friction,
                                                                   real_t restitution)
{
    check_material(friction, restitution);
    auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    material->SetFriction(static_cast<float>(friction));
    material->SetRestitution(static_cast<float>(restitution));
    return material;
}

std::shared_ptr<chrono::ChBodyEasyBox> add_chrono_ground(chrono::ChSystemNSC &system,
                                                         const ChronoGroundConfig &config)
{
    check_ground_size(config);
    auto ground = chrono_types::make_shared<chrono::ChBodyEasyBox>(
        config.size_x, config.size_y, GROUND_THICKNESS, GROUND_DENSITY, config.visible, true,
        make_chrono_material(config.friction, config.restitution));
    ground->SetPos(chrono::ChVector3d(config.centre_x, config.centre_y, -0.5 * GROUND_THICKNESS));
    ground->SetFixed(true);
    if (config.visible && config.colour)
    {
        ground->GetVisualShape(0)->SetColor(*config.colour);
    }
    system.Add(ground);
    return ground;
}

} // namespace worlds
} // namespace bitsim

#endif // BITSIM_CHRONO
