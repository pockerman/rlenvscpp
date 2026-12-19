#include "bitsim/sensors/backends/sim_ultrasound_backend.h"

#include "bitsim/bitsim_consts.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace sensors::backends
{

namespace
{
const real_t DEGREES = 180.0 / consts::maths::PI;
}

const std::string SIM_UltrasonicBackend::BACKEND_TYPE = "SIMULATION";

SIM_UltrasonicBackend::SIM_UltrasonicBackend(std::shared_ptr<const worlds::WorldBase> world,
                                             const std::string &body_name)
    : RangeSensorBackendBase(BACKEND_TYPE), mount_(std::move(world), body_name)
{
}

void SIM_UltrasonicBackend::set_beam(real_t beam_angle, uint_t n_rays)
{
    if (beam_angle < 0.0 || n_rays == 0)
    {
        throw std::logic_error("An ultrasonic sensor needs beam_angle >= 0 and at least one ray");
    }
    beam_angle_ = beam_angle;
    n_rays_ = n_rays;
}

void SIM_UltrasonicBackend::load(const nlohmann::json &j)
{
    RangeSensorBackendBase::load(j);
    if (j.contains("frame_pos"))
    {
        const auto &pos = j.at("frame_pos");
        position_ = {pos.at(0).get<real_t>(), pos.at(1).get<real_t>(), pos.at(2).get<real_t>()};
    }
    const auto degrees = j.value("beam_angle", beam_angle_ * DEGREES);
    set_beam(degrees / DEGREES, j.value("n_rays", n_rays_));
    yaw_ = j.value("yaw", yaw_ * DEGREES) / DEGREES;
}

std::vector<real_t> SIM_UltrasonicBackend::read_values()
{
    const auto &world = mount_.world();
    const auto state = mount_.body_state();
    const auto start =
        RealColVec3d(state.pose.to_parent(RealColVec3d(position_[0], position_[1], position_[2])));

    auto nearest = max_distance();
    for (uint_t r = 0; r < n_rays_; ++r)
    {
        const auto angle =
            yaw_ +
            (n_rays_ == 1 ? 0.0 : beam_angle_ * (static_cast<real_t>(r) / (n_rays_ - 1) - 0.5));
        const auto direction =
            RealColVec3d(state.pose.rotation * RealColVec3d(std::cos(angle), std::sin(angle), 0.0));
        const auto hit =
            world.ray_cast(start, direction.normalized(), max_distance(), mount_.body_name());
        nearest = std::min(nearest, hit.distance);
    }
    return {clamp_distance(nearest)};
}

} // namespace sensors::backends
} // namespace bitsim
