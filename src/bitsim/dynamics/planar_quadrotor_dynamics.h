#ifndef BITSIM_DYNAMICS_PLANAR_QUADROTOR_DYNAMICS_H
#define BITSIM_DYNAMICS_PLANAR_QUADROTOR_DYNAMICS_H
/**
 * \file
 * \brief A quadrotor that moves only in the vertical plane east and down: the model of quadrotor
 * control in two dimensions.
 */
#include "bitsim/bitsim_types.h"
#include "bitsim/dynamics/quadrotor_dynamics.h"
#include "bitsim/dynamics/system_state.h"

#include <Eigen/Core>

namespace bitsim
{
namespace dynamics
{

/// @brief The state: the position east and down [m], the roll [rad], positive right side down,
/// and their rates [m/s, m/s, rad/s], all in the world (NED)
using PlanarQuadrotorState = Eigen::Matrix<real_t, 6, 1>;

/// @brief The input: the total thrust [N] and the torque about the roll axis [N m]
using PlanarQuadrotorInput = RealColVec2d;

/// @brief Where each value is in a PlanarQuadrotorState, and in a PlanarQuadrotorInput
namespace planar_quadrotor
{
constexpr int Y = 0;
constexpr int Z = 1;
constexpr int PHI = 2;
constexpr int Y_DOT = 3;
constexpr int Z_DOT = 4;
constexpr int PHI_DOT = 5;

constexpr int THRUST = 0;
constexpr int TORQUE = 1;
} // namespace planar_quadrotor

///
/// @brief The planar quadrotor linearised about hover: \f$\dot x \approx A x + B u\f$, for the
/// deviations from hover
///
struct PlanarQuadrotorLinearModel
{
    Eigen::Matrix<real_t, 6, 6> A;
    Eigen::Matrix<real_t, 6, 2> B;
};

/**
 * @class PlanarQuadrotorDynamics
 * @brief A quadrotor that moves only in the vertical plane of the east (y) and the down (z) axes,
 * and rolls about the north (x) axis: the model of quadrotor control in two dimensions.
 *
 * With \f$T\f$ the total thrust and \f$\tau\f$ the torque about the roll axis,
 * \f[
 * m \ddot y = T \sin\phi - c \dot y, \quad
 * m \ddot z = m g - T \cos\phi - c \dot z, \quad
 * J_x \ddot\phi = \tau ,
 * \f]
 * with \f$c\f$ the linear drag. The thrust pushes along the body's -z, up when level; rolling
 * right, \f$\phi > 0\f$, tilts it east. z points down, as in NED, so the height is -z.
 *
 * It is QuadrotorDynamics held in that plane: no pitch, no yaw, and no motion north. It takes the
 * same QuadrotorDynamicsConfig, of which it uses the mass, Jx, the drag and use_gravity, and
 * quadrotor_mixer() turns its thrust and torque into the rotor speeds of either layout. The full
 * model started in the plane, flown with those rotor speeds, stays in it and moves as this one
 * does.
 *
 * step() integrates with fourth order Runge-Kutta, with the input held over the step.
 */
class PlanarQuadrotorDynamics
{
  public:
    ///
    /// \throws std::invalid_argument if the mass or Jx is not positive, or the drag is negative
    ///
    explicit PlanarQuadrotorDynamics(
        const QuadrotorDynamicsConfig &config,
        const PlanarQuadrotorState &state = PlanarQuadrotorState::Zero());
    ///
    /// @brief Advance by dt [s], with the input held over the step
    ///
    void step(const PlanarQuadrotorInput &input, real_t dt);
    ///
    /// @return The derivative of the state, for the state and the input
    ///
    PlanarQuadrotorState derivative(const PlanarQuadrotorState &x,
                                    const PlanarQuadrotorInput &input) const;
    ///
    /// @return The input that holds the quadrotor still and level: the thrust that carries its
    /// weight, and no torque
    ///
    PlanarQuadrotorInput hover_input() const;
    ///
    /// @return The model linearised about hover, in closed form:
    /// \f$\ddot y = g \phi - \tfrac{c}{m} \dot y\f$,
    /// \f$\ddot z = -\tfrac{1}{m} T - \tfrac{c}{m} \dot z\f$ and
    /// \f$\ddot\phi = \tfrac{1}{J_x}\tau\f$, for the deviations from hover
    ///
    PlanarQuadrotorLinearModel hover_model() const;

    const PlanarQuadrotorState &state() const noexcept { return state_; }
    PlanarQuadrotorState &state() noexcept { return state_; }
    const QuadrotorDynamicsConfig &config() const noexcept { return config_; }
    real_t time() const noexcept { return time_; }

  private:
    QuadrotorDynamicsConfig config_;
    PlanarQuadrotorState state_;
    real_t time_{0.0};

    real_t gravity_() const;
};

///
/// @brief The state of QuadrotorDynamics for a planar state: in the plane, with no pitch, no yaw
/// and no motion north, the velocity turned into the body's axes
///
SysState<12> to_quadrotor_state(const PlanarQuadrotorState &x);

///
/// @brief The planar state of a quadrotor: its position east and down, its roll and their rates,
/// the velocity turned into the world. What it does north, its pitch and its yaw are left out
///
PlanarQuadrotorState to_planar_state(const QuadrotorDynamics &quadrotor);

} // namespace dynamics
} // namespace bitsim

#endif // BITSIM_DYNAMICS_PLANAR_QUADROTOR_DYNAMICS_H
