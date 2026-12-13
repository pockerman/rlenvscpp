#include "bitsim/sensors/backends/lidar_backend_base.h"

#include "bitsim/bitsim_consts.h"
#include "bitsim/sensors/backends/chrono_lidar_backend.h"

#include <algorithm>
#include <stdexcept>

namespace bitsim
{
namespace sensors::backends
{

namespace
{
const real_t TWO_PI = 2.0 * consts::maths::PI;
const real_t DEGREE = consts::maths::PI / 180.0;
} // namespace

std::shared_ptr<LidarBackendBase> LidarBackendBase::create(const std::string &backend_type)
{
    if (backend_type == "SIMULATION" || backend_type == "CHRONO")
    {
#ifdef BITSIM_CHRONO
        return std::make_shared<CHRONO_LidarBackend>();
#else
        throw std::runtime_error("The " + backend_type +
                                 " lidar backend needs bitsim built with Chrono");
#endif
    }
    throw std::runtime_error("Unknown lidar backend type: " + backend_type);
}

LidarBackendBase::LidarBackendBase(const std::string &backend_type)
    : SensorBackendBase(backend_type)
{
    set_scan(360, TWO_PI);
    set_sampling_period(0.1);
}

void LidarBackendBase::set_scan(uint_t n_beams, real_t field_of_view)
{
    if (n_beams == 0)
    {
        throw std::logic_error("A lidar needs at least one beam");
    }
    if (!(field_of_view > 0.0) || field_of_view > TWO_PI + 1.0e-9)
    {
        throw std::logic_error("A lidar's field of view must be in (0, 360] degrees");
    }
    set_n_read_values(n_beams);
    field_of_view_ = std::min(field_of_view, TWO_PI);
}

bool LidarBackendBase::is_full_circle() const noexcept { return field_of_view_ >= TWO_PI - 1.0e-9; }

real_t LidarBackendBase::angle_min() const noexcept
{
    return n_beams() == 1 ? yaw_ : yaw_ - field_of_view_ / 2.0;
}

real_t LidarBackendBase::angle_increment() const noexcept
{
    if (n_beams() == 1)
    {
        return 0.0;
    }
    // Round a full circle the last beam stops one step short of the first
    const real_t n_steps = is_full_circle() ? n_beams() : n_beams() - 1;
    return field_of_view_ / n_steps;
}

void LidarBackendBase::set_range_limits(real_t min_range, real_t max_range)
{
    if (!(min_range >= 0.0) || !(max_range > min_range))
    {
        throw std::logic_error("A lidar needs 0 <= min_range < max_range");
    }
    min_range_ = min_range;
    max_range_ = max_range;
}

void LidarBackendBase::load(const nlohmann::json &j)
{
    set_scan(j.value("n_beams", n_beams()),
             j.value("field_of_view", field_of_view_ / DEGREE) * DEGREE);
    yaw_ = j.value("yaw", yaw_ / DEGREE) * DEGREE;
    set_range_limits(j.value("min_range", min_range_), j.value("max_range", max_range_));

    if (j.contains("update_rate"))
    {
        const auto rate = j.at("update_rate").get<real_t>();
        if (!(rate > 0.0))
        {
            throw std::logic_error("A lidar needs a positive update_rate");
        }
        set_sampling_period(1.0 / rate);
    }

    if (j.contains("frame_pos"))
    {
        const auto &pos = j.at("frame_pos");
        position_ = {pos.at(0).get<real_t>(), pos.at(1).get<real_t>(), pos.at(2).get<real_t>()};
    }
}

} // namespace sensors::backends
} // namespace bitsim
