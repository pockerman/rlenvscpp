#ifndef BITSIM_DYNAMICS_DIFF_DRIVE_KINEMATICS_H
#define BITSIM_DYNAMICS_DIFF_DRIVE_KINEMATICS_H

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/dynamics/system_state.h"

#include <array>
#include <string>

namespace bitsim
{
namespace dynamics
{

///
/// @brief The input of DiffDriveKinematics: the speed, the rate of turn, and the errors added to
/// the step
///
struct DiffDriveInput
{
    real_t v{0.0}; ///< the speed of the centre of the axle [m/s]
    real_t w{0.0}; ///< the rate of turn [rad/s]

    ///
    /// @brief \f$e_0\f$, added to the distance driven [m], and \f$e_1\f$, added to the turn
    /// [rad], to model what the wheels do wrong
    ///
    std::array<real_t, 2> errors{0.0, 0.0};
};

///
/// @brief The speeds of the two wheels of a differential drive [rad/s]
///
struct DiffDriveWheelSpeeds
{
    real_t right{0.0};
    real_t left{0.0};
};

///
/// @brief The kinematics of a differential drive robot in the plane: the centre of its axle at
/// (x, y), facing theta. The state is a SysState with the entries X, Y and Theta.
///
/// Over a step of dt the robot drives an arc of length \f$d = v \Delta t + e_0\f$ that turns it by
/// \f$\phi = \omega \Delta t + e_1\f$, where \f$e_0\f$ and \f$e_1\f$ are the input's `errors`:
/// \f[
/// x' = x + \frac{d}{\phi} (\sin\theta' - \sin\theta), \quad
/// y' = y - \frac{d}{\phi} (\cos\theta' - \cos\theta), \quad \theta' = \theta + \phi
/// \f]
/// With \f$|\phi|\f$ below the tolerance it moves by d along \f$\theta + \phi/2\f$, what the arc
/// tends to. With no errors this is exact for a constant v and w. theta' is wrapped to
/// \f$(-\pi, \pi]\f$.
///
/// Each step also works out the Jacobians of the step at the state before it: F, with respect to
/// the state, and L, with respect to the errors. With them, and evaluate() moving the state by the
/// model's own time step, the model is the motion model of an ExtendedKalmanFilter.
///
/// euler_step() is the cruder forward Euler step, which moves along the heading and then turns.
/// from_wheel_speeds() turns the speeds of the two wheels into v and w, and to_wheel_speeds()
/// does the opposite.
///
/// The robot cannot move sideways: its velocity is always along its heading. With a constant v
/// and w it turns about the instantaneous centre of rotation, a distance v / w to its left (to
/// its right if w < 0), which stays put while it turns.
///
class DiffDriveKinematics
{
  public:
    using state_type = SysState<3>;
    using input_type = DiffDriveInput;
    using matrix_type = DynMat<real_t>;

    ///
    /// @brief The arc step, from state with the input held for dt [s]
    ///
    static state_type arc_step(const state_type &state, const DiffDriveInput &input, real_t dt,
                               real_t tol = consts::TOLERANCE);

    ///
    /// @brief A forward Euler step: move by \f$v \Delta t + e_0\f$ along \f$\theta + e_1\f$, then
    /// turn by \f$\omega \Delta t\f$. theta is not wrapped
    ///
    static state_type euler_step(const state_type &state, const DiffDriveInput &input, real_t dt);

    ///
    /// @brief v and w for the wheel speeds: w_right and w_left [rad/s], the wheel radius r and the
    /// distance between the wheels l [m]: \f$v = r (\omega_r + \omega_l) / 2\f$,
    /// \f$\omega = r (\omega_r - \omega_l) / l\f$
    ///
    static DiffDriveInput from_wheel_speeds(real_t w_right, real_t w_left, real_t r, real_t l);

    ///
    /// @brief The wheel speeds [rad/s] that give the speed v [m/s] and the rate of turn w
    /// [rad/s], with the wheel radius r and the distance between the wheels l [m]:
    /// \f$\omega_{r,l} = (v \pm \omega l / 2) / r\f$
    ///
    static DiffDriveWheelSpeeds to_wheel_speeds(real_t v, real_t w, real_t r, real_t l);

    ///
    /// @brief The state X, Y, Theta with the names set
    ///
    static state_type make_state(real_t x = 0.0, real_t y = 0.0, real_t theta = 0.0);

    ///
    /// @param dt The time step of evaluate() [s]
    /// @param state Where the robot starts
    ///
    explicit DiffDriveKinematics(real_t dt = 0.01, const state_type &state = make_state());

    ///
    /// @brief Drive for dt [s] with the input held, and set F and L to the Jacobians of the step
    ///
    void step(const DiffDriveInput &input, real_t dt);

    ///
    /// @brief step() by the model's own time step; the motion model of an ExtendedKalmanFilter
    ///
    state_type &evaluate(const DiffDriveInput &input);

    ///
    /// @brief "F" or "L", the Jacobians of the last step
    /// @throws std::invalid_argument for any other name
    ///
    const matrix_type &get_matrix(const std::string &name) const;

    const state_type &state() const noexcept { return state_; }
    state_type &state() noexcept { return state_; }
    const state_type &get_state() const noexcept { return state_; }
    state_type &get_state() noexcept { return state_; }
    real_t get_state_property(const std::string &name) const { return state_.get(name); }

    real_t x() const { return state_[0]; }
    real_t y() const { return state_[1]; }
    real_t theta() const { return state_[2]; }

    ///
    /// @brief The speed and the rate of turn of the last step
    ///
    real_t velocity() const noexcept { return v_; }
    real_t angular_velocity() const noexcept { return w_; }

    real_t dt() const noexcept { return dt_; }
    void set_dt(real_t dt) noexcept { dt_ = dt; }
    real_t time() const noexcept { return time_; }

    real_t tolerance() const noexcept { return tol_; }
    void set_tolerance(real_t tol) noexcept { tol_ = tol; }

  private:
    state_type state_;
    real_t dt_;
    real_t time_{0.0};
    real_t tol_{consts::TOLERANCE};
    real_t v_{0.0};
    real_t w_{0.0};
    matrix_type f_;
    matrix_type l_;

    void update_jacobians_(const DiffDriveInput &input, real_t dt);
};

} // namespace dynamics
} // namespace bitsim

#endif // BITSIM_DYNAMICS_DIFF_DRIVE_KINEMATICS_H
