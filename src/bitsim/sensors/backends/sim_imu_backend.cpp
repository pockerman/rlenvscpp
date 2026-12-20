#include "bitsim/sensors/backends/sim_imu_backend.h"

#include <Eigen/Geometry> // for cross()

namespace bitsim
{
namespace sensors::backends
{

const std::string SIM_IMUBackend::BACKEND_TYPE = "SIMULATION";

SIM_IMUBackend::SIM_IMUBackend(std::shared_ptr<const worlds::WorldBase> world,
                               const std::string &body_name)
    : IMUBackendBase(BACKEND_TYPE), mount_(std::move(world), body_name), generator_(errors_.seed)
{
}

void SIM_IMUBackend::set_errors(const errors_type &errors)
{
    errors.check();
    errors_ = errors;
    generator_.seed(errors_.seed);
}

void SIM_IMUBackend::load(const nlohmann::json &j)
{
    IMUBackendBase::load(j);
    auto errors = errors_;
    errors.read(j);
    set_errors(errors);
}

std::vector<real_t> SIM_IMUBackend::read_values()
{
    const auto state = mount_.body_state();

    // The acceleration of the point where the IMU sits, a = a_o + alpha x r + omega x (omega x r)
    const auto &p = position();
    const auto r = RealColVec3d(state.pose.rotation * RealColVec3d(p[0], p[1], p[2]));
    const auto &omega = state.angular_velocity;
    const auto acceleration = RealColVec3d(
        state.acceleration + state.angular_acceleration.cross(r) + omega.cross(omega.cross(r)));
    const auto to_body = RealMat3d(state.pose.rotation.transpose());
    const auto specific_force = RealColVec3d(to_body * (acceleration - mount_.world().gravity()));
    const auto rate = RealColVec3d(to_body * omega);

    std::normal_distribution<real_t> accel_noise(0.0, errors_.accel_noise);
    std::normal_distribution<real_t> gyro_noise(0.0, errors_.gyro_noise);
    auto values = std::vector<real_t>(6);
    for (int i = 0; i < 3; ++i)
    {
        values[i] = specific_force[i] + (errors_.accel_noise > 0.0 ? accel_noise(generator_) : 0.0);
        values[3 + i] = rate[i] + errors_.gyro_bias[i] +
                        (errors_.gyro_noise > 0.0 ? gyro_noise(generator_) : 0.0);
    }
    return values;
}

} // namespace sensors::backends
} // namespace bitsim
