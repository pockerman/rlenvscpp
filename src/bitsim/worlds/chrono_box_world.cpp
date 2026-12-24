#include "bitsim/worlds/chrono_box_world.h"

#ifdef BITSIM_CHRONO

#include "bitsim/worlds/chrono_ground.h"

#include <chrono/physics/ChBodyEasy.h>

#include <stdexcept>

namespace bitsim
{
namespace worlds
{

namespace
{

// The density of the boxes; they are fixed, so it matters only to Chrono's checks [kg/m^3]
const auto BOX_DENSITY = 1000.0;

void check_box_world_config(const ChronoBoxWorldConfig &config)
{
    if (!(config.height > 0.0) || !(config.thickness > 0.0))
    {
        throw std::invalid_argument(
            "add_chrono_box_world: the height and the thickness must be positive");
    }
}

void add_box(chrono::ChSystemNSC &system, const BoxWorld::Box &box, real_t height,
             const std::shared_ptr<chrono::ChContactMaterialNSC> &material,
             const chrono::ChColor &colour)
{
    auto body = chrono_types::make_shared<chrono::ChBodyEasyBox>(
        box.x1 - box.x0, box.y1 - box.y0, height, BOX_DENSITY, true, true, material);
    body->SetPos(
        chrono::ChVector3d(0.5 * (box.x0 + box.x1), 0.5 * (box.y0 + box.y1), 0.5 * height));
    body->SetFixed(true);
    body->GetVisualShape(0)->SetColor(colour);
    system.Add(body);
}

} // namespace

void add_chrono_box_world(chrono::ChSystemNSC &system, const BoxWorld &world,
                          const ChronoBoxWorldConfig &config)
{
    check_box_world_config(config);
    const auto material = make_chrono_material(config.friction, config.restitution);
    const auto w = world.width();
    const auto h = world.height();
    const auto t = config.thickness;
    for (const auto &wall : {BoxWorld::Box{-t, -t, w + t, 0.0}, BoxWorld::Box{-t, h, w + t, h + t},
                             BoxWorld::Box{-t, 0.0, 0.0, h}, BoxWorld::Box{w, 0.0, w + t, h}})
    {
        add_box(system, wall, config.height, material, config.wall_colour);
    }
    for (const auto &obstacle : world.obstacles())
    {
        add_box(system, obstacle, config.height, material, config.obstacle_colour);
    }
}

} // namespace worlds
} // namespace bitsim

#endif // BITSIM_CHRONO
