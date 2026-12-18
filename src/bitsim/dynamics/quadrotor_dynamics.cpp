#include "bitsim/dynamics/quadrotor_dynamics.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/maths/math_utils.h"

#include <Eigen/Geometry> // need this for cross otherwise we get linking errors
#include <cmath>

namespace bitsim
{
namespace dynamics
{

QuadrotorDynamics::QuadrotorDynamics(QuadrotorDynamicsConfig config, const SysState<12> &state)
    : config_(config), state_(state)
{

    v_dot_ = RealColVec3d::Zero(3);
    omega_dot_ = RealColVec3d::Zero(3);
    euler_dot_ = RealColVec3d::Zero(3);

    rotation_mat_ = RealMat3d::Zero();
    euler_mat_ = RealMat3d::Zero();
}

QuadrotorDynamics::state_type &QuadrotorDynamics::evaluate(const input_type &input)
{
    integrate(input);
    return this->get_state();
}

void QuadrotorDynamics::integrate(const RealVec &motor_w)
{

    translational_dynamics(motor_w);
    rotational_dynamics(motor_w);

    update_euler_angles_();
    update_rotation_matrix_();
    update_position_();
    time_ += config_.dt;
}

void QuadrotorDynamics::step(const RealVec &motor_w, real_t dt)
{
    config_.dt = dt;
    integrate(motor_w);
}

void QuadrotorDynamics::update_position_()
{

    const auto dt = config_.dt;
    const auto old_p = get_position_from_state_();
    const auto old_v = get_velocity_from_state_();
    RealColVec3d p = dt * rotation_mat_ * old_v + old_p;

    // update the position
    this->get_state().set("x", p[0]);
    this->get_state().set("y", p[1]);
    this->get_state().set("z", p[2]);
}

void QuadrotorDynamics::update_euler_angles_()
{

    RealColVec3d euler_angles_old = get_euler_angles_from_state_();
    RealColVec3d old_omega = get_angular_velocity_from_state_();
    const auto dt = config_.dt;
    const auto phi = euler_angles_old[0];
    const auto theta = euler_angles_old[1];

    euler_mat_(0, 0) = 1.0;
    euler_mat_(0, 1) = std::sin(phi) * std::tan(theta);
    euler_mat_(0, 2) = std::cos(phi) * std::tan(theta);

    euler_mat_(1, 0) = 0.0;
    euler_mat_(1, 1) = std::cos(phi);
    euler_mat_(1, 2) = -std::sin(phi);

    euler_mat_(2, 0) = 0.0;
    euler_mat_(2, 1) = std::sin(phi) / std::cos(theta);
    euler_mat_(2, 2) = std::cos(phi) / std::cos(theta);

    RealColVec3d euler = dt * euler_mat_ * old_omega + euler_angles_old;

    euler_dot_ = (euler - euler_angles_old) / dt;

    this->set_state_property("phi", euler[0]);
    this->set_state_property("theta", euler[1]);
    this->set_state_property("psi", euler[2]);
}

void QuadrotorDynamics::update_rotation_matrix_()
{

    RealColVec3d euler_angles_old = get_euler_angles_from_state_();
    const auto phi = euler_angles_old[0];
    const auto theta = euler_angles_old[1];
    const auto psi = euler_angles_old[2];

    auto c_theta = std::cos(theta);
    auto c_psi = std::cos(psi);
    auto c_phi = std::cos(phi);

    auto s_theta = std::sin(theta);
    auto s_psi = std::sin(psi);
    auto s_phi = std::sin(phi);

    rotation_mat_(0, 0) = c_theta * c_psi;
    rotation_mat_(0, 1) = s_phi * s_theta * c_psi - c_phi * s_psi;
    rotation_mat_(0, 2) = c_phi * s_theta * c_psi + s_phi * s_psi;

    rotation_mat_(1, 0) = c_theta * s_psi;
    rotation_mat_(1, 1) = s_phi * s_theta * s_psi + c_phi * c_psi;
    rotation_mat_(1, 2) = c_phi * s_theta * s_psi - s_phi * c_psi;

    rotation_mat_(2, 0) = -s_theta;
    rotation_mat_(2, 1) = s_phi * c_theta;
    rotation_mat_(2, 2) = c_phi * c_theta;
}

RealColVec3d quadrotor_torques(const QuadrotorDynamicsConfig &config, const RealVec &motor_w)
{
    const real_t s1 = bitsim::maths::sqr(motor_w[0]);
    const real_t s2 = bitsim::maths::sqr(motor_w[1]);
    const real_t s3 = bitsim::maths::sqr(motor_w[2]);
    const real_t s4 = bitsim::maths::sqr(motor_w[3]);
    const real_t k_1 = config.k_1;
    const real_t k_2 = config.k_2;

    RealColVec3d tau;
    if (config.layout == QuadrotorLayout::X)
    {
        // rotor i at (x_i, y_i) pushes up, -z in FRD: tau_x = -sum y_i T_i, tau_y = sum x_i T_i
        const real_t d = config.l / std::sqrt(2.0);
        tau[0] = d * k_1 * (-s1 + s2 + s3 - s4);
        tau[1] = d * k_1 * (s1 - s2 + s3 - s4);
        tau[2] = k_2 * (s1 + s2 - s3 - s4);
    }
    else
    {
        // tau_phi = l*K_T*((omeag_4)^2 - (omeag_2)^2), tau_theta = l*K_T*((omeag_1)^2 -
        // (omeag_3)^2), tau_psi = Kd((omega_1)^2 - (omega_2)^2 + (omega_3)^2 - (omega_4)^2)
        tau[0] = config.l * k_1 * (s4 - s2);
        tau[1] = config.l * k_1 * (s1 - s3);
        tau[2] = k_2 * (s1 - s2 + s3 - s4);
    }
    return tau;
}

void QuadrotorDynamics::rotational_dynamics(const RealVec &motor_w)
{

    const auto dt = config_.dt;

    RealColVec3d old_omega = get_angular_velocity_from_state_();

    auto p = old_omega[0];
    auto q = old_omega[1];
    auto r = old_omega[2];

    auto Jx = config_.Jx;
    auto Jy = config_.Jy;
    auto Jz = config_.Jz;

    RealColVec3d omega_cross_h = RealColVec3d::Zero(3);
    omega_cross_h[0] = ((Jy - Jz) / Jx) * q * r;
    omega_cross_h[1] = ((Jz - Jx) / Jy) * p * r;
    omega_cross_h[2] = ((Jx - Jy) / Jz) * p * q;

    // the angular accelerations the rotors give
    const RealColVec3d torques = quadrotor_torques(config_, motor_w);
    const RealColVec3d tau(torques[0] / Jx, torques[1] / Jy, torques[2] / Jz);

    // Euler's equations, J dw/dt = -w x (J w) + tau, one explicit Euler step
    RealColVec3d omega = old_omega + dt * (omega_cross_h + tau);

    omega_dot_ = (omega - old_omega) / dt;

    // update the angular velocity
    this->set_state_property("p", omega[0]);
    this->set_state_property("q", omega[1]);
    this->set_state_property("r", omega[2]);
}

void QuadrotorDynamics::translational_dynamics(const RealVec &motor_w)
{

    const auto mass = config_.mass;
    const auto dt = config_.dt;

    // compute the gravity force
    RealColVec3d fg = RealColVec3d::Zero(3);

    if (config_.use_gravity)
    {

        const auto phi_ = phi();
        const auto theta_ = theta();

        // we do not contain the mass constant so don't use it below
        fg[0] = -bitsim::consts::maths::G * std::sin(theta_);
        fg[1] = bitsim::consts::maths::G * std::cos(theta_) * std::sin(phi_);
        fg[2] = bitsim::consts::maths::G * std::cos(theta_) * std::cos(phi_);
    }

    // compute the total thurst force
    RealColVec3d ft = RealColVec3d::Zero(3);
    ft[2] = config_.k_1 * bitsim::maths::sum_sqr(motor_w);

    RealColVec3d old_v = get_velocity_from_state_();
    RealColVec3d old_omega = get_angular_velocity_from_state_();

    // In the body frame dv/dt = -w x v + g + F/m: the body turns under the velocity. The thrust
    // pushes along -z, up, as z points down
    RealColVec3d omega_cross_v = old_omega.cross(old_v);
    RealColVec3d v =
        old_v + dt * (-omega_cross_v + fg - (1.0 / mass) * (ft + config_.drag * old_v));

    // compute the time velocity derivative
    v_dot_ = (v - old_v) / dt;

    // update the old velocity
    this->set_state_property("u", v[0]);
    this->set_state_property("v", v[1]);
    this->set_state_property("w", v[2]);
}

QuadrotorLinearModel quadrotor_hover_model(const QuadrotorDynamicsConfig &config, real_t yaw)
{
    using namespace quadrotor;
    const real_t g = config.use_gravity ? bitsim::consts::maths::G : 0.0;
    const real_t m = config.mass;
    const real_t c = config.drag;

    QuadrotorLinearModel model{RealMat::Zero(12, 12), RealMat::Zero(12, 4)};
    auto &A = model.A;
    auto &B = model.B;

    // the position moves with the velocity in the body's axes, turned by the yaw into the world
    const real_t cy = std::cos(yaw);
    const real_t sy = std::sin(yaw);
    A(X, U) = cy;
    A(X, V) = -sy;
    A(Y, U) = sy;
    A(Y, V) = cy;
    A(Z, W) = 1.0;

    // tilted, the weight pulls along the body's axes: back when the nose is up, right when rolled
    // right; the drag slows the velocity
    A(U, THETA) = -g;
    A(V, PHI) = g;
    A(U, U) = -c / m;
    A(V, V) = -c / m;
    A(W, W) = -c / m;
    // the thrust pushes along -z, up
    B(W, THRUST) = -1.0 / m;

    B(P, TAU_PHI) = 1.0 / config.Jx;
    B(Q, TAU_THETA) = 1.0 / config.Jy;
    B(R, TAU_PSI) = 1.0 / config.Jz;

    A(PHI, P) = 1.0;
    A(THETA, Q) = 1.0;
    A(PSI, R) = 1.0;
    return model;
}

} // namespace dynamics
} // namespace bitsim
