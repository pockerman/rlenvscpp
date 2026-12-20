#ifndef BITSIM_SENSORS_BACKENDS_SIM_ULTRASOUND_BACKEND_H
#define BITSIM_SENSORS_BACKENDS_SIM_ULTRASOUND_BACKEND_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/geometry/geom_point.h"
#include "bitsim/sensors/backends/range_sensor_backend_base.h"
#include "bitsim/worlds/world_base.h"

#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class SIM_UltrasonicBackend
 * @ingroup bitsim_sensors_backends
 * @brief A simulated ultrasonic range sensor, mounted on a body of a world.
 *
 * It hears the nearest echo in a cone beam_angle() wide, about the direction yaw() from the body's
 * x axis, simulated with n_rays() rays in the plane of the body's x and y axes. The distance is
 * clamped to [min_distance(), max_distance()].
 */
class SIM_UltrasonicBackend final : public RangeSensorBackendBase
{
  public:
    /// It has no errors of its own beyond its range
    using errors_type = Null;

    static const std::string BACKEND_TYPE;

    ///
    /// @param world The world the sensor measures
    /// @param body_name The body of the world it is mounted on
    /// @throws std::invalid_argument With no world
    ///
    SIM_UltrasonicBackend(std::shared_ptr<const worlds::WorldBase> world,
                          const std::string &body_name);

    ///
    /// @brief Set the cone: beam_angle wide [rad], simulated with n_rays rays
    /// @throws std::logic_error For a negative angle or no ray
    ///
    void set_beam(real_t beam_angle, uint_t n_rays);
    real_t beam_angle() const noexcept { return beam_angle_; }
    uint_t n_rays() const noexcept { return n_rays_; }

    /// @brief Point the middle of the cone yaw [rad] about the body's z axis from its x axis
    void set_yaw(real_t yaw) noexcept { yaw_ = yaw; }
    real_t yaw() const noexcept { return yaw_; }

    /// @brief Where the sensor sits on the body [m]
    void set_position(const geometry::GeomPoint<3> &position) noexcept { position_ = position; }
    const geometry::GeomPoint<3> &position() const noexcept { return position_; }

    ///
    /// @brief Read the settings, see RangeSensorBackendBase::load(), and the keys `frame_pos`,
    /// [x, y, z] [m], `beam_angle` [deg], `n_rays` and `yaw` [deg], all optional
    ///
    void load(const nlohmann::json &j) override;

    ///
    /// @return The distance to the nearest echo [m]
    ///
    std::vector<real_t> read_values() override;

    const worlds::SensorMount &mount() const noexcept { return mount_; }

  private:
    worlds::SensorMount mount_;
    geometry::GeomPoint<3> position_; // the origin
    real_t beam_angle_{0.0};
    uint_t n_rays_{1};
    real_t yaw_{0.0};
};

} // namespace sensors::backends
} // namespace bitsim

#endif // BITSIM_SENSORS_BACKENDS_SIM_ULTRASOUND_BACKEND_H
