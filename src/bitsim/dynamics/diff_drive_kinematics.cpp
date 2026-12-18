#include "bitsim/dynamics/diff_drive_kinematics.h"
#include "bitsim/maths/math_utils.h"

#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace dynamics
{

namespace
{

// One arc step: the robot drives an arc of length d and turns by phi. With small phi the arc
// formulas divide by almost zero, and the robot moves along the heading halfway through the turn
// instead, which is what the arc tends to
struct Arc
{
    real_t d;   // the distance driven, v dt + e0
    real_t phi; // the turn, w dt + e1
    bool straight;
};

Arc arc(const DiffDriveInput &input, real_t dt, real_t tol)
{
    const real_t d = input.v * dt + input.errors[0];
    const real_t phi = input.w * dt + input.errors[1];
    return {d, phi, std::fabs(phi) < tol};
}

} // namespace

DiffDriveKinematics::state_type DiffDriveKinematics::arc_step(const state_type &state,
                                                              const DiffDriveInput &input,
                                                              real_t dt, real_t tol)
{
    const Arc a = arc(input, dt, tol);
    const real_t theta = state[2];
    const real_t theta_new = theta + a.phi;

    state_type other(state);
    if (a.straight)
    {
        other[0] += a.d * std::cos(theta + 0.5 * a.phi);
        other[1] += a.d * std::sin(theta + 0.5 * a.phi);
    }
    else
    {
        const real_t radius = a.d / a.phi;
        other[0] += radius * (std::sin(theta_new) - std::sin(theta));
        other[1] -= radius * (std::cos(theta_new) - std::cos(theta));
    }
    other[2] = bitsim::maths::wrap_angle(theta_new);
    return other;
}

DiffDriveKinematics::state_type
DiffDriveKinematics::euler_step(const state_type &state, const DiffDriveInput &input, real_t dt)
{
    const real_t distance = input.v * dt + input.errors[0];
    const real_t heading = state[2] + input.errors[1];

    state_type other(state);
    other[0] += distance * std::cos(heading);
    other[1] += distance * std::sin(heading);
    other[2] += dt * input.w;
    return other;
}

DiffDriveInput DiffDriveKinematics::from_wheel_speeds(real_t w_right, real_t w_left, real_t r,
                                                      real_t l)
{
    return {0.5 * r * (w_right + w_left), r * (w_right - w_left) / l, {0.0, 0.0}};
}

DiffDriveWheelSpeeds DiffDriveKinematics::to_wheel_speeds(real_t v, real_t w, real_t r, real_t l)
{
    return {(v + 0.5 * w * l) / r, (v - 0.5 * w * l) / r};
}

DiffDriveKinematics::state_type DiffDriveKinematics::make_state(real_t x, real_t y, real_t theta)
{
    return state_type({std::make_pair(std::string("X"), x), std::make_pair(std::string("Y"), y),
                       std::make_pair(std::string("Theta"), theta)});
}

DiffDriveKinematics::DiffDriveKinematics(real_t dt, const state_type &state)
    : state_(state), dt_(dt), f_(matrix_type::Identity(3, 3)), l_(matrix_type::Zero(3, 2))
{
}

void DiffDriveKinematics::step(const DiffDriveInput &input, real_t dt)
{
    // the Jacobians are those of this step, at the state before it
    update_jacobians_(input, dt);
    state_ = arc_step(state_, input, dt, tol_);
    v_ = input.v;
    w_ = input.w;
    time_ += dt;
}

DiffDriveKinematics::state_type &DiffDriveKinematics::evaluate(const DiffDriveInput &input)
{
    step(input, dt_);
    return state_;
}

const DiffDriveKinematics::matrix_type &
DiffDriveKinematics::get_matrix(const std::string &name) const
{
    if (name == "F")
    {
        return f_;
    }
    if (name == "L")
    {
        return l_;
    }
    throw std::invalid_argument("DiffDriveKinematics has the matrices F and L, not " + name);
}

void DiffDriveKinematics::update_jacobians_(const DiffDriveInput &input, real_t dt)
{
    // F = d(x', y', theta') / d(x, y, theta) and L = d(x', y', theta') / d(e0, e1), the errors in
    // the distance and in the turn
    const Arc a = arc(input, dt, tol_);
    const real_t theta = state_[2];
    const real_t theta_new = theta + a.phi;

    f_.setIdentity();
    l_.setZero();
    l_(2, 1) = 1.0;

    if (a.straight)
    {
        const real_t mid = theta + 0.5 * a.phi;
        f_(0, 2) = -a.d * std::sin(mid);
        f_(1, 2) = a.d * std::cos(mid);
        l_(0, 0) = std::cos(mid);
        l_(0, 1) = -0.5 * a.d * std::sin(mid);
        l_(1, 0) = std::sin(mid);
        l_(1, 1) = 0.5 * a.d * std::cos(mid);
    }
    else
    {
        const real_t ds = std::sin(theta_new) - std::sin(theta);
        const real_t dc = std::cos(theta_new) - std::cos(theta);
        const real_t radius = a.d / a.phi;
        f_(0, 2) = radius * dc;
        f_(1, 2) = radius * ds;
        l_(0, 0) = ds / a.phi;
        l_(0, 1) = radius * (std::cos(theta_new) - ds / a.phi);
        l_(1, 0) = -dc / a.phi;
        l_(1, 1) = radius * (std::sin(theta_new) + dc / a.phi);
    }
}

} // namespace dynamics
} // namespace bitsim
