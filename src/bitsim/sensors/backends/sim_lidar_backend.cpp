#include "bitsim/sensors/backends/sim_lidar_backend.h"

#include <algorithm>
#include <cmath>

namespace bitsim
{
namespace sensors::backends
{

const std::string SIM_LidarBackend::BACKEND_TYPE = "SIMULATION";

SIM_LidarBackend::SIM_LidarBackend(std::shared_ptr<const worlds::WorldBase> world,
                                   const std::string &body_name)
    : LidarBackendBase(BACKEND_TYPE), mount_(std::move(world), body_name), generator_(errors_.seed)
{
}

void SIM_LidarBackend::set_errors(const errors_type &errors)
{
    errors.check();
    errors_ = errors;
    generator_.seed(errors_.seed);
}

void SIM_LidarBackend::load(const nlohmann::json &j)
{
    LidarBackendBase::load(j);
    auto errors = errors_;
    errors.read(j);
    set_errors(errors);
}

std::vector<real_t> SIM_LidarBackend::read_values()
{
    const auto &world = mount_.world();
    if (!world.is_ready())
    {
        return std::vector<real_t>(n_beams(), 0.0);
    }
    const auto state = mount_.body_state();
    const auto &p = position();
    const auto start = RealColVec3d(state.pose.to_parent(RealColVec3d(p[0], p[1], p[2])));

    std::normal_distribution<real_t> noise(0.0, errors_.range_noise);
    std::uniform_real_distribution<real_t> uniform(0.0, 1.0);
    auto ranges = std::vector<real_t>(n_beams(), max_range());
    for (uint_t i = 0; i < n_beams(); ++i)
    {
        const auto a = angle(i);
        const auto direction =
            RealColVec3d(state.pose.rotation * RealColVec3d(std::cos(a), std::sin(a), 0.0));
        const auto hit =
            world.ray_cast(start, direction.normalized(), max_range(), mount_.body_name());
        // Both numbers are drawn for every beam, so a beam's errors do not depend on the others'
        const auto error = errors_.range_noise > 0.0 ? noise(generator_) : 0.0;
        const auto lost = errors_.dropout > 0.0 && uniform(generator_) < errors_.dropout;
        if (!hit.hit)
        {
            continue;
        }
        const auto range = hit.distance + error;
        ranges[i] = (lost || range < min_range()) ? 0.0 : std::min(range, max_range());
    }
    return ranges;
}

} // namespace sensors::backends
} // namespace bitsim
