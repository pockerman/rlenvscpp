#ifndef BITSIM_DYNAMICS_QUADROTOR_DYNAMICS_H
#define BITSIM_DYNAMICS_QUADROTOR_DYNAMICS_H

#include "bitsim/bitsim_types.h"
#include "bitsim/dynamics/system_state.h"

namespace bitsim::dynamics
{

///
/// \brief Where the rotors are. The body frame is FRD: x forward, y right, z down.
///
/// PLUS: rotor 1 front, 2 right, 3 back, 4 left, at the arm length l from the centre. Seen from
/// above, rotors 1 and 3 spin counter-clockwise, 2 and 4 clockwise.
///
/// X: the PX4 numbering, rotor 1 front-right, 2 rear-left, 3 front-left, 4 rear-right, at l from
/// the centre on the diagonals. Seen from above, rotors 1 and 2 spin counter-clockwise, 3 and 4
/// clockwise.
///
/// A propeller that spins counter-clockwise seen from above turns the body the other way, a
/// positive yaw (to the right) in FRD.
///
enum class QuadrotorLayout
{
    PLUS,
    X
};

struct QuadrotorDynamicsConfig
{
    ///
    /// \brief flag indicating if gravity is used
    ///
    bool use_gravity{true};

    ///
    ///
    ///
    bool use_description_matrices{false};

    ///
    /// \brief mass
    ///
    real_t mass;

    ///
    /// \brief the arm length
    ///
    real_t l;

    ///
    /// \brief Proportionality constant
    /// to scale the morot velocity
    ///
    real_t k_1;

    ///
    /// \brief Proportionality constant
    /// to scale the morot velocity used when
    /// calculating torques
    ///
    real_t k_2;

    ///
    /// \brief Where the rotors are, see QuadrotorLayout
    ///
    QuadrotorLayout layout{QuadrotorLayout::PLUS};

    ///
    /// \brief Linear air drag [kg/s]: a force of -drag * v on the body. 0, the default, leaves it
    /// out. A little drag slows a tilted quadrotor to a steady speed, as air does
    ///
    real_t drag{0.0};

    ///
    /// \brief The time step to use
    ///
    real_t dt;

    ///
    /// \brief
    ///
    real_t Jx;

    ///
    /// \brief
    ///
    real_t Jy;

    ///
    /// \brief
    ///
    real_t Jz;
};

///
/// \brief The QuadrotorDynamics class. Implements quadrotor dynamics
/// The implementation of this class follows the System Modeling
/// section at https://wilselby.com/research/arducopter/modeling/
/// and https://scholarsarchive.byu.edu/cgi/viewcontent.cgi?article=2324&context=facpub
/// The quadrotor is assumed to have four rotors
/// Each rotor consists of a brushless DC motor and rotor with a fixed pitch.
/// It is assumed that the quadrotor can move in 6 degrees of freedom; 3-translational and
/// 3-rotational, The motion of the quadrotor is controlled via 4 inputs namely the speeds of the 4
/// motors. The quadrotor model that this class implements assumes the following:
///
/// - The quadrotor structure is rigid and symmetrical with a center of mass aligned with the center
/// of the body frame of the vehicle.
/// - The thrust and drag of each motor is proportional to the square of the motor velocity.
/// - The propellers are considered to be rigid and therefore blade flapping is negligible
/// (deformation of propeller blades due to high velocities and flexible material).
/// - The Earth is flat and non-rotating (difference of gravity by altitude or the spin of the earth
/// is negligible)
/// - Surrounding fluid velocities (wind) are negligible.
/// - Ground effect is negligible
///
/// The class integrates the translational and rotational dynamics equations
/// on the body frame.
///
/// **Frames.** The world frame is NED: x north, y east and z down, so a quadrotor that climbs
/// has a decreasing z. The body frame has x forward, y to the right and z down. The state is
/// the position (x, y, z) in the world, the velocity (u, v, w) and the angular velocity
/// (p, q, r) in the body frame, and the Euler angles roll, pitch and yaw (phi, theta, psi):
/// the body is turned from the world by \f$R = R_z(\psi) R_y(\theta) R_x(\phi)\f$.
///
/// **Rotors.** The input is the speed of each rotor [rad/s], in a plus layout: rotor 1 in front
/// (+x), 2 on the right (+y), 3 behind and 4 on the left, each at the arm length l from the
/// centre. Rotor i pushes up, along -z, with a thrust \f$k_1 \omega_i^2\f$, and rotors 1 and 3
/// spin the other way to 2 and 4, so their drag torques \f$k_2 \omega_i^2\f$ cancel when the
/// speeds are equal. The torques about x, y and z are
///
/// \f[
/// \tau_\phi = l k_1 (\omega_4^2 - \omega_2^2), \quad
/// \tau_\theta = l k_1 (\omega_1^2 - \omega_3^2), \quad
/// \tau_\psi = k_2 (\omega_1^2 - \omega_2^2 + \omega_3^2 - \omega_4^2)
/// \f]
///
/// so a faster left rotor rolls the quadrotor right, a faster front rotor pitches its nose up,
/// and faster rotors 1 and 3 yaw it clockwise seen from above.
///
/// **Equations.** With the thrust \f$T = k_1 \sum_i \omega_i^2\f$ and gravity in the body
/// frame \f$g_b = R^T (0, 0, g)\f$,
///
/// \f[
/// \dot v = -\omega \times v + g_b - \frac{1}{m} (0, 0, T), \qquad
/// J \dot\omega = -\omega \times J \omega + \tau, \qquad
/// \dot p = R v
/// \f]
///
/// and the Euler angles change with the usual matrix of \f$\omega\f$, which is singular at a
/// pitch of 90 degrees. integrate() takes one semi-implicit Euler step of dt: the velocities
/// first, then the angles and the position with the new velocities.
///
///
/// \brief The body torques [N m], about x, y and z of the FRD body frame, of the rotors spinning
/// at motor_w [rad/s]: k_1 w^2 thrust each, k_2 w^2 drag torque each, laid out as config.layout
///
RealColVec3d quadrotor_torques(const QuadrotorDynamicsConfig &config, const RealVec &motor_w);

class QuadrotorDynamics
{
  public:
    ///
    /// \brief The state: x, y, z, u, v, w, p, q, r, phi, theta, psi
    ///
    using state_type = SysState<12>;

    ///
    /// \brief The input: the speeds of the four rotors [rad/s]
    ///
    using input_type = RealVec;

    ///
    /// \brief QuadrotorDynamics Constructor.
    /// Specify the configuration parameters of the
    /// simulated quadrotor. It is assumed that
    /// the mass of the quadrotor remains fixed
    /// and the system state to be tracked
    ///
    QuadrotorDynamics(QuadrotorDynamicsConfig config, const SysState<12> &state);

    ///
    /// \brief One step of config.dt with the rotors at motor_w [rad/s]; the new state
    ///
    state_type &evaluate(const input_type &motor_w);

    ///
    /// \brief One step of config.dt with the rotors at motor_w [rad/s]
    ///
    void integrate(const RealVec &motor_w);

    ///
    /// \brief One step of dt [s] with the rotors at motor_w [rad/s]; dt becomes the time step
    /// of integrate() and evaluate() too
    ///
    void step(const RealVec &motor_w, real_t dt);

    const state_type &state() const noexcept { return state_; }
    state_type &state() noexcept { return state_; }
    const state_type &get_state() const noexcept { return state_; }
    state_type &get_state() noexcept { return state_; }
    real_t get_state_property(const std::string &name) const { return state_.get(name); }
    void set_state_property(const std::string &name, real_t value) { state_.set(name, value); }

    ///
    /// \brief The time simulated so far [s]
    ///
    real_t time() const noexcept { return time_; }

    const QuadrotorDynamicsConfig &config() const noexcept { return config_; }

    ///
    /// \brief Implements the translational dynamics.
    /// It accepts the motors angular velocities.
    /// Notice that this model will squared and input
    /// velocities
    ///
    void translational_dynamics(const RealVec &motor_w);

    ///
    /// \brief Implements the translational dynamics.
    /// It accepts the motors angular velocities.
    /// Notice that this model will squared and input
    /// velocities
    ///
    void rotational_dynamics(const RealVec &motor_w);

    ///
    /// \brief Returns the current position in the NED world frame. The height above the start is
    /// -z
    ///
    RealColVec3d get_position() const { return get_position_from_state_(); }

    ///
    /// \brief Returns the current linear velocity (body frame)
    ///
    RealColVec3d get_velocity() const { return get_velocity_from_state_(); }

    ///
    /// \brief Returns the current angular velocity (body frame)
    ///
    RealColVec3d get_angular_velocity() const { return get_angular_velocity_from_state_(); }

    ///
    /// \brief Returns the Euler angles (0: phi, 1: theta, 2:psi)
    ///
    RealColVec3d get_euler_angles() const { return get_euler_angles_from_state_(); }

    ///
    /// \brief The phi Euler angle in rad
    ///
    real_t phi() const noexcept { return get_euler_angles_from_state_()[0]; }

    ///
    /// \brief The theta Euler angle in rad
    ///
    real_t theta() const noexcept { return get_euler_angles_from_state_()[1]; }

    ///
    /// \brief The psi Euler angle in rad
    ///
    real_t psi() const noexcept { return get_euler_angles_from_state_()[2]; }

  private:
    ///
    /// \brief Configuration of the dynamics integrator
    ///
    QuadrotorDynamicsConfig config_;

    state_type state_;
    real_t time_{0.0};

    ///
    /// \brief The rotation matrix from body
    /// to inertial frames
    ///
    RealMat3d rotation_mat_;

    ///
    /// \brief The rotation matrix from body
    /// to inertial frames
    ///
    RealMat3d euler_mat_;

    ///
    /// \brief Track the velocity time gradient
    ///
    RealColVec3d v_dot_;

    ///
    /// \brief Track the angular velocity time gradient
    ///
    RealColVec3d omega_dot_;

    ///
    /// \brief The time derivative of the euler angles
    ///
    RealColVec3d euler_dot_;

    ///
    /// Update the position
    ///
    void update_position_();

    ///
    /// \brief Update the rotation matrix
    ///
    void update_rotation_matrix_();

    void update_euler_angles_();

    RealColVec3d get_velocity_from_state_() const;
    RealColVec3d get_angular_velocity_from_state_() const;
    RealColVec3d get_position_from_state_() const;
    RealColVec3d get_euler_angles_from_state_() const;
};

inline RealColVec3d QuadrotorDynamics::get_velocity_from_state_() const
{

    RealColVec3d v = RealColVec3d::Zero();
    v[0] = this->get_state_property("u");
    v[1] = this->get_state_property("v");
    v[2] = this->get_state_property("w");
    return v;
}

inline RealColVec3d QuadrotorDynamics::get_position_from_state_() const
{

    RealColVec3d v = RealColVec3d::Zero();
    v[0] = this->get_state_property("x");
    v[1] = this->get_state_property("y");
    v[2] = this->get_state_property("z");
    return v;
}

inline RealColVec3d QuadrotorDynamics::get_angular_velocity_from_state_() const
{

    RealColVec3d v = RealColVec3d::Zero();
    v[0] = this->get_state_property("p");
    v[1] = this->get_state_property("q");
    v[2] = this->get_state_property("r");
    return v;
}

inline RealColVec3d QuadrotorDynamics::get_euler_angles_from_state_() const
{

    RealColVec3d v = RealColVec3d::Zero();
    v[0] = this->get_state_property("phi");
    v[1] = this->get_state_property("theta");
    v[2] = this->get_state_property("psi");
    return v;
}

///
/// \brief Where each value is in the state vector of quadrotor_hover_model(), and in its input
///
namespace quadrotor
{
constexpr int X = 0;
constexpr int Y = 1;
constexpr int Z = 2;
constexpr int U = 3;
constexpr int V = 4;
constexpr int W = 5;
constexpr int P = 6;
constexpr int Q = 7;
constexpr int R = 8;
constexpr int PHI = 9;
constexpr int THETA = 10;
constexpr int PSI = 11;

constexpr int THRUST = 0;
constexpr int TAU_PHI = 1;
constexpr int TAU_THETA = 2;
constexpr int TAU_PSI = 3;

/// \brief The names of the values of the state, in the order of the state vector
inline constexpr const char *STATE_NAMES[12] = {"x", "y", "z", "u",   "v",     "w",
                                                "p", "q", "r", "phi", "theta", "psi"};
} // namespace quadrotor

///
/// \brief The quadrotor linearised about hover: \f$\dot x \approx A x + B u\f$, for the deviations
/// from hover. A is 12 x 12 and B is 12 x 4, in the order of the namespace quadrotor
///
struct QuadrotorLinearModel
{
    RealMat A;
    RealMat B;
};

///
/// \brief QuadrotorDynamics linearised about hover, in closed form.
///
/// Hover is level, still, anywhere, facing \p yaw, with the thrust carrying the weight. The
/// input is the total thrust and the torques about the body's axes, u = [T, tau_phi, tau_theta,
/// tau_psi], which quadrotor_mixer() turns into the rotor speeds of either layout. For the
/// deviations from hover, with \f$c\f$ the drag and \f$R_\psi\f$ the turn by the yaw,
///
/// \f[
/// \dot p = R_\psi v_b, \quad
/// \dot u = -g \theta - \tfrac{c}{m} u, \quad
/// \dot v = g \phi - \tfrac{c}{m} v, \quad
/// \dot w = -\tfrac{1}{m} T - \tfrac{c}{m} w,
/// \f]
/// \f[
/// \dot p_\omega = \tau_\phi / J_x, \quad \dot q = \tau_\theta / J_y, \quad
/// \dot r = \tau_\psi / J_z, \quad
/// \dot\phi = p_\omega, \quad \dot\theta = q, \quad \dot\psi = r .
/// \f]
///
/// Pitching nose up, \f$\theta > 0\f$, tilts the thrust back, south; rolling right, east. The
/// rest of the model, the turn of the body under its velocity, the gyroscopic terms and how the
/// Euler angles follow the rates, is of second order at hover and drops out. Without gravity,
/// hover is with no thrust. control::discretise() turns the model into one of a control period.
///
QuadrotorLinearModel quadrotor_hover_model(const QuadrotorDynamicsConfig &config, real_t yaw = 0.0);

} // namespace bitsim::dynamics

#endif // BITSIM_DYNAMICS_QUADROTOR_DYNAMICS_H
