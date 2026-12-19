#ifndef BITSIM_SENSORS_BACKENDS_LIDAR_BACKEND_BASE_H
#define BITSIM_SENSORS_BACKENDS_LIDAR_BACKEND_BASE_H

#include "bitsim/bitsim_config.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/backends/sensor_backend_base.h"
#include "bitsim/worlds/world_base.h"

#include <array>
#include <memory>
#include <string>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class LidarBackendBase
 * @ingroup bitsim_sensors_backends
 * @brief Base class of the backends of a 2D scanning lidar
 *
 * A 2D lidar spins a laser range finder in the plane of the body it sits on and reads n_beams()
 * ranges per scan, spread evenly across field_of_view() about yaw(). Beam i points
 * angle(i) = angle_min() + i * angle_increment() radians from the body's x axis, counter-clockwise
 * about its z axis; with a full 360 degree field of view the first beam points straight behind
 * (angle_min() = yaw() - pi) and the beams go once round, without repeating the first.
 *
 * Each reading is a range in metres:
 *
 * - a beam that strikes something reads its distance, between min_range() and max_range();
 * - a beam that strikes nothing within max_range() reads max_range();
 * - a beam with no valid return, because what it struck was closer than min_range() or the
 *   return was lost, reads 0. Use is_valid() to tell; a mapper should skip these beams.
 *
 * The defaults are those of a small spinning lidar such as an RPLidar A1 or C1: 360 beams over
 * 360 degrees, 0.15 m to 12 m, 10 scans per second.
 */
class LidarBackendBase : public SensorBackendBase
{
  public:
    ///
    /// @brief Create a backend by the name a robot file gives it
    /// @param backend_type SIMULATION (or its old name CHRONO) for a lidar simulated in a world,
    /// the only kind there is
    /// @param world The world a simulated backend measures
    /// @param body_name The body of the world a simulated backend is mounted on
    /// @throws std::invalid_argument For SIMULATION without a world
    /// @throws std::runtime_error If the type is unknown, or bitsim was built without what the
    /// backend needs
    ///
    static std::shared_ptr<LidarBackendBase>
    create(const std::string &backend_type,
           std::shared_ptr<const worlds::WorldBase> world = nullptr,
           const std::string &body_name = "");

    ///
    /// @brief Set the beams of a scan
    /// @param n_beams How many beams, at least 1
    /// @param field_of_view The angle they spread across, in (0, 2 pi] [rad]
    /// @throws std::logic_error If either is out of range
    ///
    void set_scan(uint_t n_beams, real_t field_of_view);

    /// @return How many beams a scan has
    uint_t n_beams() const noexcept { return n_read_values(); }

    /// @return The angle the beams spread across [rad]
    real_t field_of_view() const noexcept { return field_of_view_; }

    /// @return True if the beams go all the way round
    bool is_full_circle() const noexcept;

    /// @brief Point the middle of the scan yaw [rad] about the body's z axis from its x axis
    void set_yaw(real_t yaw) noexcept { yaw_ = yaw; }

    /// @return Where the middle of the scan points [rad]
    real_t yaw() const noexcept { return yaw_; }

    /// @return The angle of the first beam from the body's x axis [rad]
    real_t angle_min() const noexcept;

    /// @return The angle between neighbouring beams [rad]; 0 with one beam
    real_t angle_increment() const noexcept;

    /// @return The angle of beam i from the body's x axis [rad]
    real_t angle(uint_t i) const noexcept { return angle_min() + angle_increment() * i; }

    ///
    /// @brief Set the ranges the lidar measures between
    /// @throws std::logic_error Unless 0 <= min_range < max_range
    ///
    void set_range_limits(real_t min_range, real_t max_range);

    /// @return The shortest range the lidar measures [m]
    real_t min_range() const noexcept { return min_range_; }

    /// @return The longest range the lidar measures [m]
    real_t max_range() const noexcept { return max_range_; }

    /// @return True if a reading is a valid return, not 0 for no return
    bool is_valid(real_t range) const noexcept { return range >= min_range_ && range > 0.0; }

    /// @brief Set where the lidar sits on its body, [x, y, z] [m]
    void set_position(const std::array<real_t, 3> &position) noexcept { position_ = position; }

    /// @return Where the lidar sits on its body, [x, y, z] [m]
    const std::array<real_t, 3> &position() const noexcept { return position_; }

    /// @return "METERS"
    std::string sensor_units() const override { return "METERS"; }

    ///
    /// @brief Read the settings from the lidar's section of a robot file. Every key is
    /// optional:
    ///
    /// - `n_beams`, and `field_of_view` [deg]
    /// - `yaw`: where the middle of the scan points [deg], 0 ahead
    /// - `min_range`, `max_range` [m]
    /// - `update_rate`: scans per second [1/s]
    /// - `frame_pos`: [x, y, z] on the body [m]
    ///
    /// Backends read their own keys as well
    ///
    virtual void load(const nlohmann::json &j);

#ifdef BITSIM_CHRONO
    ///
    /// @brief Draw the lidar in Irrlicht as a cylinder at position() on the Chrono body set with
    /// set_chrono_body(): the properties "chrono::ChColor", and "x_length" (the diameter) and
    /// "z_length" (the height)
    /// @throws std::logic_error If no Chrono body is set
    ///
    void
    add_visual_shape(const std::unordered_map<std::string, std::any> &shape_properties) override;
#endif

  protected:
    /// @brief Constructor
    explicit LidarBackendBase(const std::string &backend_type);

  private:
    real_t field_of_view_{0.0};
    real_t yaw_{0.0};
    real_t min_range_{0.15};
    real_t max_range_{12.0};
    std::array<real_t, 3> position_{0.0, 0.0, 0.0};
};

} // namespace sensors::backends
} // namespace bitsim

#endif // BITSIM_SENSORS_BACKENDS_LIDAR_BACKEND_BASE_H
