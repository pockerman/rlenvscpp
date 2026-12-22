#ifndef BITSIM_CONTROL_CONTROL_MODULE_H
#define BITSIM_CONTROL_CONTROL_MODULE_H

/**
 * @defgroup bitsim_control bitsim::control
 * @brief Implementation of various control algorithms.
 *
 * This module contains implementations of various control algorithms.
 */

namespace bitsim
{
///
/// @brief Controllers: PID controllers, line following, a quadrotor flight controller, a fixed
/// wing autopilot, linear quadratic regulators and model predictive control
///
namespace control
{
///
/// @brief The commands controllers give and robots take: a differential drive's velocities in
/// `cmds/diff_drive`, a radio transmitter's sticks in `cmds/rc`
///
namespace cmds
{
}
} // namespace control
} // namespace bitsim

#endif // BITSIM_CONTROL_CONTROL_MODULE_H
