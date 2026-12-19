#include "bitsim/sensors/backends/sim_infrared_backend.h"

#include <algorithm>

namespace bitsim
{
namespace sensors::backends
{

const std::string SIM_InfraredBackend::BACKEND_TYPE = "SIMULATION";

SIM_InfraredBackend::SIM_InfraredBackend(std::shared_ptr<const worlds::WorldBase> world,
                                         const std::string &body_name)
    : InfraredBackendBase(BACKEND_TYPE), mount_(std::move(world), body_name)
{
}

std::vector<real_t> SIM_InfraredBackend::read_values()
{
    const auto &world = mount_.world();
    const auto state = mount_.body_state();
    auto values = std::vector<real_t>();
    values.reserve(n_elements());
    for (const auto &e : elements())
    {
        const auto p = RealColVec3d(state.pose.to_parent(RealColVec3d(e[0], e[1], e[2])));
        values.push_back(std::clamp(world.floor_reflectance(p.x(), p.y()), 0.0, 1.0));
    }
    return values;
}

} // namespace sensors::backends
} // namespace bitsim
