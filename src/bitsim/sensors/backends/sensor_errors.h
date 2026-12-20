#ifndef BITSIM_SENSORS_BACKENDS_SENSOR_ERRORS_H
#define BITSIM_SENSORS_BACKENDS_SENSOR_ERRORS_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"

#include <array>

namespace bitsim
{
namespace sensors::backends
{

///
/// @ingroup bitsim_sensors_backends
/// @brief How a simulated IMU errs: a fixed gyro bias, and normal noise on every reading
///
/// @details The noise is drawn from a generator seeded with seed, so a simulation repeats; give
/// each IMU of a run a seed of its own for noise that is independent from one IMU to the next.
///
struct IMUErrors
{
    std::array<real_t, 3> gyro_bias{0.0, 0.0, 0.0}; ///< [rad/s]
    real_t gyro_noise{0.0};                         ///< standard deviation [rad/s]
    real_t accel_noise{0.0};                        ///< standard deviation [m/s^2]
    uint_t seed{42};                                ///< of the noise generator

    ///
    /// @brief Read the keys gyro_bias, gyro_noise, accel_noise and seed, all optional
    /// @throws std::logic_error For a negative noise
    ///
    void read(const nlohmann::json &j);

    /// @throws std::logic_error For a negative noise
    void check() const;
};

///
/// @ingroup bitsim_sensors_backends
/// @brief How a simulated lidar errs: normal noise on every range, and returns that are lost
///
/// @details The noise is drawn from a generator seeded with seed, so a simulation repeats.
///
struct LidarErrors
{
    real_t range_noise{0.0}; ///< standard deviation [m]
    real_t dropout{0.0};     ///< the probability that a return is lost, in [0, 1]
    uint_t seed{42};         ///< of the noise generator

    ///
    /// @brief Read the keys range_noise, dropout and seed, all optional
    /// @throws std::logic_error For a negative noise or a dropout outside [0, 1]
    ///
    void read(const nlohmann::json &j);

    /// @throws std::logic_error For a negative noise or a dropout outside [0, 1]
    void check() const;
};

} // namespace sensors::backends
} // namespace bitsim

#endif // BITSIM_SENSORS_BACKENDS_SENSOR_ERRORS_H
