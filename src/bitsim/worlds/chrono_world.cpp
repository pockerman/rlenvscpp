#include "bitsim/worlds/chrono_world.h"

#ifdef BITSIM_CHRONO

#include <chrono/collision/ChCollisionSystem.h>

#include <stdexcept>

namespace bitsim
{
namespace worlds
{

namespace
{

// A ray that starts inside the sensor's own body would strike it at once: it steps on past such
// hits, a little at a time, a few times at most
const real_t SELF_HIT_STEP = 1.0e-4;
const uint_t MAX_SELF_HITS = 4;

chrono::ChVector3d to_chrono(const RealColVec3d &v) { return {v.x(), v.y(), v.z()}; }

RealColVec3d from_chrono(const chrono::ChVector3d &v) { return {v.x(), v.y(), v.z()}; }

RayHit cast(const chrono::ChCollisionSystem &collision_system, const chrono::ChVector3d &start,
            const chrono::ChVector3d &direction, real_t max_distance,
            const chrono::ChBody *own_body)
{
    const auto end = chrono::ChVector3d(start + direction * max_distance);
    auto from = start;
    for (uint_t i = 0; i <= MAX_SELF_HITS; ++i)
    {
        chrono::ChCollisionSystem::ChRayhitResult hit;
        if (!collision_system.RayHit(from, end, hit))
        {
            return {false, max_distance};
        }
        const auto on_own_body =
            own_body != nullptr && hit.hitModel &&
            hit.hitModel->GetContactable() == static_cast<const chrono::ChContactable *>(own_body);
        if (!on_own_body)
        {
            return {true, (hit.abs_hitPoint - start).Length()};
        }
        from = hit.abs_hitPoint + direction * SELF_HIT_STEP;
    }
    return {false, max_distance};
}

} // namespace

void CHRONO_World::add_body(const std::string &name, std::shared_ptr<chrono::ChBody> body)
{
    if (!body)
    {
        throw std::invalid_argument("CHRONO_World: no body to add as " + name);
    }
    bodies_[name] = std::move(body);
}

BodyState CHRONO_World::body_state(const std::string &body_name) const
{
    const auto it = bodies_.find(body_name);
    if (it == bodies_.end())
    {
        throw std::out_of_range("CHRONO_World: there is no body called " + body_name);
    }
    const auto &body = *it->second;
    const auto &frame = body.GetFrameRefToAbs();
    const auto &rotation = frame.GetRotMat();

    BodyState state;
    state.pose.position = from_chrono(frame.GetPos());
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            state.pose.rotation(r, c) = rotation(r, c);
        }
    }
    state.velocity = from_chrono(body.GetPosDt());
    state.acceleration = from_chrono(body.GetPosDt2());
    state.angular_velocity = from_chrono(body.GetAngVelParent());
    state.angular_acceleration = from_chrono(body.GetAngAccParent());
    return state;
}

RayHit CHRONO_World::ray_cast(const RealColVec3d &start, const RealColVec3d &direction,
                              real_t max_distance, const std::string &own_body_name) const
{
    const auto *system = system_of_(own_body_name);
    if (system == nullptr || system->GetCollisionSystem() == nullptr)
    {
        return {false, max_distance};
    }
    const auto own = bodies_.find(own_body_name);
    const chrono::ChBody *own_body = own == bodies_.end() ? nullptr : own->second.get();
    return cast(*system->GetCollisionSystem(), to_chrono(start), to_chrono(direction), max_distance,
                own_body);
}

real_t CHRONO_World::floor_reflectance(real_t x, real_t y) const
{
    return floor_ ? floor_(x, y) : 1.0;
}

RealColVec3d CHRONO_World::gravity() const
{
    const auto *system = system_of_("");
    return system ? from_chrono(system->GetGravitationalAcceleration()) : WorldBase::gravity();
}

bool CHRONO_World::is_ready() const
{
    const auto *system = system_of_("");
    return system != nullptr && system->GetNumSteps() > 0;
}

chrono::ChSystem *CHRONO_World::system_of_(const std::string &body_name) const
{
    if (system_ != nullptr)
    {
        return system_;
    }
    const auto it = bodies_.find(body_name);
    if (it != bodies_.end())
    {
        return it->second->GetSystem();
    }
    for (const auto &[name, body] : bodies_)
    {
        if (body->GetSystem() != nullptr)
        {
            return body->GetSystem();
        }
    }
    return nullptr;
}

} // namespace worlds
} // namespace bitsim

#endif // BITSIM_CHRONO
