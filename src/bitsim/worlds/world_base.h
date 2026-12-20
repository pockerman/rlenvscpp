#ifndef BITSIM_WORLDS_WORLD_BASE_H
#define BITSIM_WORLDS_WORLD_BASE_H

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/pose.h"

#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace bitsim
{
namespace worlds
{

///
/// @ingroup bitsim_worlds
/// @brief The true state of a body, as a simulated sensor mounted on it needs it
///
/// @details Every vector is in the world frame. The pose's rotation turns the body's axes into the
/// world's, so a vector v in the world frame is `pose.rotation.transpose() * v` in the body's.
///
struct BodyState
{
    geometry::Pose pose;                                     ///< where the body is [m]
    RealColVec3d velocity{RealColVec3d::Zero()};             ///< of its origin [m/s]
    RealColVec3d acceleration{RealColVec3d::Zero()};         ///< of its origin [m/s^2]
    RealColVec3d angular_velocity{RealColVec3d::Zero()};     ///< [rad/s]
    RealColVec3d angular_acceleration{RealColVec3d::Zero()}; ///< [rad/s^2]
};

///
/// @ingroup bitsim_worlds
/// @brief What a ray sent into a world found
///
struct RayHit
{
    bool hit{false}; ///< false if the ray reached its maximum distance without striking anything
    real_t distance{0.0}; ///< the distance to what it struck, or the maximum distance on a miss [m]
};

///
/// @ingroup bitsim_worlds
/// @brief The base of the worlds simulated sensors measure: the true state of the bodies, what a
/// ray sent into the world strikes, and the floor
///
/// @details A simulated sensor backend, such as sensors::backends::SIM_IMUBackend, models only the
/// device, its rate, noise, resolution, range and outages, and asks a world for the truth. The
/// simulation provides the world: CHRONO_World for robots simulated with Chrono. So a simulated
/// sensor is written once, whatever simulates the robot.
///
class WorldBase
{
  public:
    ///
    /// @brief The reflectance of the floor at (x, y) [m], from 0 for black to 1 for white
    ///
    using Floor = std::function<real_t(real_t x, real_t y)>;

    virtual ~WorldBase() = default;

    ///
    /// @brief The state of the body called body_name
    /// @throws std::out_of_range If the world has no such body
    ///
    virtual BodyState body_state(const std::string &body_name) const = 0;

    ///
    /// @brief Send a ray into the world
    /// @param start Where the ray starts, in the world frame [m]
    /// @param direction Where it goes, a unit vector in the world frame
    /// @param max_distance How far the ray reaches [m]
    /// @param own_body_name The body the sensor is mounted on, which the ray passes through
    ///
    virtual RayHit ray_cast(const RealColVec3d &start, const RealColVec3d &direction,
                            real_t max_distance, const std::string &own_body_name) const = 0;

    ///
    /// @brief The reflectance of the floor at (x, y); 1, white, unless the world describes it
    ///
    virtual real_t floor_reflectance(real_t /*x*/, real_t /*y*/) const { return 1.0; }

    ///
    /// @brief The acceleration of gravity, in the world frame [m/s^2]
    ///
    virtual RealColVec3d gravity() const { return RealColVec3d(0.0, 0.0, -consts::maths::G); }

    ///
    /// @brief Whether the world can be sensed yet. A Chrono world cannot before its first step,
    /// when its collision shapes are not in place
    ///
    virtual bool is_ready() const { return true; }

  protected:
    WorldBase() = default;
};

///
/// @ingroup bitsim_worlds
/// @brief Where a simulated sensor is mounted: a body of a world
///
class SensorMount
{
  public:
    ///
    /// @param world The world the sensor measures
    /// @param body_name The body of the world the sensor is mounted on
    /// @throws std::invalid_argument With no world
    ///
    SensorMount(std::shared_ptr<const WorldBase> world, const std::string &body_name);

    const WorldBase &world() const noexcept { return *world_; }

    /// @return The world, to share it
    const std::shared_ptr<const WorldBase> &world_ptr() const noexcept { return world_; }

    const std::string &body_name() const noexcept { return body_name_; }

    /// @return The true state of the body the sensor is mounted on
    BodyState body_state() const { return world_->body_state(body_name_); }

  private:
    std::shared_ptr<const WorldBase> world_;
    std::string body_name_;
};

inline SensorMount::SensorMount(std::shared_ptr<const WorldBase> world,
                                const std::string &body_name)
    : world_(std::move(world)), body_name_(body_name)
{
    if (!world_)
    {
        throw std::invalid_argument("A simulated sensor needs a world to be mounted in");
    }
}

} // namespace worlds
} // namespace bitsim

#endif // BITSIM_WORLDS_WORLD_BASE_H
