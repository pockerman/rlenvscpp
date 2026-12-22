#ifndef BITSIM_CONTROL_CMDS_DIFF_DRIVE_DIFF_DRIVE_VELOCITY_CMD_H
#define BITSIM_CONTROL_CMDS_DIFF_DRIVE_DIFF_DRIVE_VELOCITY_CMD_H

#include "bitsim/bitsim_types.h"

namespace bitsim
{
namespace control::cmds
{

///
/// @ingroup bitsim_control
/// @brief What a differential drive robot is told to do: drive at v [m/s] and turn at omega
/// [rad/s], counterclockwise positive
///
struct DiffDriveVelocityCmd
{
    real_t v{0.0};
    real_t omega{0.0};
};

} // namespace control::cmds
} // namespace bitsim

#endif // BITSIM_CONTROL_CMDS_DIFF_DRIVE_DIFF_DRIVE_VELOCITY_CMD_H
