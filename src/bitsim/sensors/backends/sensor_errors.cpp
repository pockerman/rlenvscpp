#include "bitsim/sensors/backends/sensor_errors.h"

#include <stdexcept>

namespace bitsim
{
namespace sensors::backends
{

void IMUErrors::read(const nlohmann::json &j)
{
    if (j.contains("gyro_bias"))
    {
        const auto &b = j.at("gyro_bias");
        gyro_bias = {b.at(0).get<real_t>(), b.at(1).get<real_t>(), b.at(2).get<real_t>()};
    }
    gyro_noise = j.value("gyro_noise", gyro_noise);
    accel_noise = j.value("accel_noise", accel_noise);
    seed = j.value("seed", seed);
    check();
}

void IMUErrors::check() const
{
    if (gyro_noise < 0.0 || accel_noise < 0.0)
    {
        throw std::logic_error("The noise of an IMU cannot be negative");
    }
}

void LidarErrors::read(const nlohmann::json &j)
{
    range_noise = j.value("range_noise", range_noise);
    dropout = j.value("dropout", dropout);
    seed = j.value("seed", seed);
    check();
}

void LidarErrors::check() const
{
    if (!(range_noise >= 0.0))
    {
        throw std::logic_error("A lidar's range_noise must not be negative");
    }
    if (!(dropout >= 0.0 && dropout <= 1.0))
    {
        throw std::logic_error("A lidar's dropout must be in [0, 1]");
    }
}

} // namespace sensors::backends
} // namespace bitsim
