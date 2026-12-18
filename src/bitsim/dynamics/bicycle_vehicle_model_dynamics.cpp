#include "bitsim/dynamics/bicycle_vehicle_model_dynamics.h"

#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace dynamics
{

BicycleVehicleModelDynamics::state_type BicycleVehicleModelDynamics::make_state(real_t x, real_t y,
                                                                                real_t theta)
{
    return state_type({std::make_pair(std::string("X"), x), std::make_pair(std::string("Y"), y),
                       std::make_pair(std::string("Theta"), theta)});
}

BicycleVehicleModelDynamics::BicycleVehicleModelDynamics(
    const BicycleVehicleModelDynamicsConfig &config, const state_type &state)
    : config_(config), state_(state), f_(matrix_type::Identity(3, 3)), l_(matrix_type::Zero(3, 2))
{
}

void BicycleVehicleModelDynamics::step(const BicycleInput &input, real_t dt)
{
    // the Jacobians are those of this step, at the state before it
    update_jacobians_(input, dt);

    const real_t speed = input.v + input.errors[0];
    const real_t steer = input.delta + input.errors[1];
    const real_t theta = state_[2];
    state_[0] += speed * std::cos(theta) * dt;
    state_[1] += speed * std::sin(theta) * dt;
    state_[2] += speed * std::tan(steer) * dt / config_.L;
    time_ += dt;
}

BicycleVehicleModelDynamics::state_type &
BicycleVehicleModelDynamics::evaluate(const BicycleInput &input)
{
    step(input, config_.dt);
    return state_;
}

const BicycleVehicleModelDynamics::matrix_type &
BicycleVehicleModelDynamics::get_matrix(const std::string &name) const
{
    if (name == "F")
    {
        return f_;
    }
    if (name == "L")
    {
        return l_;
    }
    throw std::invalid_argument("BicycleVehicleModelDynamics has the matrices F and L, not " +
                                name);
}

void BicycleVehicleModelDynamics::update_jacobians_(const BicycleInput &input, real_t dt)
{
    // F = d(x', y', theta') / d(x, y, theta) and L = d(x', y', theta') / d(e0, e1), the errors in
    // the speed and in the steering angle
    const real_t speed = input.v + input.errors[0];
    const real_t steer = input.delta + input.errors[1];
    const real_t theta = state_[2];
    const real_t c = std::cos(theta);
    const real_t s = std::sin(theta);

    f_.setIdentity();
    f_(0, 2) = -speed * s * dt;
    f_(1, 2) = speed * c * dt;

    l_.setZero();
    l_(0, 0) = c * dt;
    l_(1, 0) = s * dt;
    l_(2, 0) = std::tan(steer) * dt / config_.L;
    l_(2, 1) = speed * dt / (config_.L * std::cos(steer) * std::cos(steer));
}

} // namespace dynamics
} // namespace bitsim
