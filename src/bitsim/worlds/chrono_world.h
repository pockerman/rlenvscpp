#ifndef BITSIM_WORLDS_CHRONO_WORLD_H
#define BITSIM_WORLDS_CHRONO_WORLD_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "bitsim/bitsim_types.h"
#include "bitsim/worlds/world_base.h"

#include <chrono/physics/ChBody.h>
#include <chrono/physics/ChSystem.h>

#include <map>
#include <memory>
#include <string>

namespace bitsim
{
namespace worlds
{

///
/// @ingroup bitsim_worlds
/// @brief A Chrono system as the world simulated sensors measure
///
/// @details The bodies the sensors are mounted on are added by name; their state is the Chrono
/// body's. A ray is cast against the collision shapes of the system, and passes through the body
/// the sensor is mounted on. The system is the one given, or else the system the sensor's body is
/// in, so a world can be made before its bodies are added to a system.
///
/// The world cannot be sensed before the system's first step, when the collision shapes are not
/// in place: is_ready() is false until then. A system without a collision system strikes nothing.
///
class CHRONO_World final : public WorldBase
{
  public:
    ///
    /// @param system The system; null for the system of the bodies
    ///
    explicit CHRONO_World(chrono::ChSystem *system = nullptr) noexcept : system_(system) {}

    void set_system(chrono::ChSystem *system) noexcept { system_ = system; }

    ///
    /// @brief Add the body called name, or replace it
    /// @throws std::invalid_argument With no body
    ///
    void add_body(const std::string &name, std::shared_ptr<chrono::ChBody> body);

    bool has_body(const std::string &name) const { return bodies_.count(name) > 0; }

    void set_floor(Floor floor) { floor_ = std::move(floor); }

    /// @throws std::out_of_range If there is no such body
    BodyState body_state(const std::string &body_name) const override;

    RayHit ray_cast(const RealColVec3d &start, const RealColVec3d &direction, real_t max_distance,
                    const std::string &own_body_name) const override;

    real_t floor_reflectance(real_t x, real_t y) const override;

    ///
    /// @return The system's gravity; the standard gravity if there is no system yet
    ///
    RealColVec3d gravity() const override;

    ///
    /// @return True once the system has taken a step
    ///
    bool is_ready() const override;

  private:
    // The given system, or else the system of the body called body_name, or of any body
    chrono::ChSystem *system_of_(const std::string &body_name) const;

    chrono::ChSystem *system_;
    std::map<std::string, std::shared_ptr<chrono::ChBody>> bodies_;
    Floor floor_;
};

} // namespace worlds
} // namespace bitsim

#endif // BITSIM_CHRONO
#endif // BITSIM_WORLDS_CHRONO_WORLD_H
