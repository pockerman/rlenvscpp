#ifndef BITSIM_DYNAMICS_BICYCLE_VEHICLE_MODEL_DYNAMICS_H
#define BITSIM_DYNAMICS_BICYCLE_VEHICLE_MODEL_DYNAMICS_H

#include "bitsim/bitsim_types.h"
#include "bitsim/dynamics/system_state.h"

#include <array>
#include <string>

namespace bitsim
{
namespace dynamics
{

struct BicycleVehicleModelDynamicsConfig
{
    ///
    /// \brief The time step of evaluate() [s]
    ///
    real_t dt;

    ///
    /// \brief The distance between the front and rear wheels [m]
    ///
    real_t L;
};

///
/// @brief The input of BicycleVehicleModelDynamics: the speed, the steering angle, and the errors
/// added to them
///
struct BicycleInput
{
    real_t v{0.0};     ///< the speed [m/s]
    real_t delta{0.0}; ///< the steering angle of the front wheel [rad]

    ///
    /// @brief Added to the speed [m/s] and to the steering angle [rad]
    ///
    std::array<real_t, 2> errors{0.0, 0.0};
};

///
/// \brief The kinematic bicycle model, from Deep Reinforcement Learning for Mobile Robot Path
/// Planning by Hao Liu, Yi Shen, Shuangjiang Yu, Zijun Gao and Tong Wu. The state is a SysState
/// with the entries X, Y, the position in the world, and Theta, the heading.
///
/// A step of dt with the speed \f$v' = v + e_0\f$ and the steering angle
/// \f$\delta' = \delta + e_1\f$ is the forward Euler step
/// \f[
/// x \mathrel{+}= v' \cos\theta \, \Delta t, \quad y \mathrel{+}= v' \sin\theta \, \Delta t, \quad
/// \theta \mathrel{+}= v' \tan\delta' \, \Delta t / L
/// \f]
///
/// Each step also works out the Jacobians of the step at the state before it: F, with respect to
/// the state, and L, with respect to the errors, so that the model, with evaluate(), can be the
/// motion model of an ExtendedKalmanFilter.
///
class BicycleVehicleModelDynamics
{
  public:
    using state_type = SysState<3>;
    using input_type = BicycleInput;
    using matrix_type = DynMat<real_t>;

    ///
    /// @brief The state X, Y, Theta with the names set
    ///
    static state_type make_state(real_t x = 0.0, real_t y = 0.0, real_t theta = 0.0);

    explicit BicycleVehicleModelDynamics(const BicycleVehicleModelDynamicsConfig &config,
                                         const state_type &state = make_state());

    ///
    /// @brief Drive for dt [s] with the input held, and set F and L to the Jacobians of the step
    ///
    void step(const BicycleInput &input, real_t dt);

    ///
    /// @brief step() by config.dt; the motion model of an ExtendedKalmanFilter
    ///
    state_type &evaluate(const BicycleInput &input);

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

    const BicycleVehicleModelDynamicsConfig &config() const noexcept { return config_; }
    real_t time() const noexcept { return time_; }

  private:
    BicycleVehicleModelDynamicsConfig config_;
    state_type state_;
    real_t time_{0.0};
    matrix_type f_;
    matrix_type l_;

    void update_jacobians_(const BicycleInput &input, real_t dt);
};

} // namespace dynamics
} // namespace bitsim

#endif // BITSIM_DYNAMICS_BICYCLE_VEHICLE_MODEL_DYNAMICS_H
