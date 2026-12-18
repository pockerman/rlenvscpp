#ifndef BITSIM_DYNAMICS_MOTION_MODEL_H
#define BITSIM_DYNAMICS_MOTION_MODEL_H

#include "bitsim/bitsim_types.h"

#include <concepts>

namespace bitsim
{
///
/// @brief Models of how things move: wheeled robots, a bicycle, a cart-pole, quadrotors and a
/// fixed wing aircraft, with the trim and linearisation of the aircraft
///
namespace dynamics
{

/**
 * @brief A model that simulates how something moves under an input of type Input.
 *
 * It keeps its state and the time, and moves both on with `step(input, dt)`, holding the input
 * for dt seconds. What the state is depends on the model: an Eigen vector for the cart-pole, the
 * planar quadrotor and the fixed wing aircraft, a SysState with named entries for the quadrotor
 * and the ground vehicles.
 * The models do not derive from a common base; this concept is what they share.
 */
template <typename Model, typename Input>
concept motion_model = requires(Model &model, const Model &cmodel, const Input &input, real_t dt)
{
    model.step(input, dt);
    cmodel.state();
    {
        cmodel.time()
        } -> std::convertible_to<real_t>;
};

} // namespace dynamics
} // namespace bitsim

#endif // BITSIM_DYNAMICS_MOTION_MODEL_H
