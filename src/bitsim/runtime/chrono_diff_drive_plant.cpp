#include "bitsim/runtime/chrono_diff_drive_plant.h"

#ifdef BITSIM_CHRONO

#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace runtime
{

namespace
{
std::shared_ptr<CHRONO_DiffDrivePlant::robot_type>
checked(std::shared_ptr<CHRONO_DiffDrivePlant::robot_type> robot)
{
    if (!robot)
    {
        throw std::invalid_argument("CHRONO_DiffDrivePlant: the plant needs a robot");
    }
    return robot;
}
} // namespace

CHRONO_DiffDrivePlant::CHRONO_DiffDrivePlant(chrono::ChSystem &system,
                                             std::shared_ptr<robot_type> robot)
    : system_(system), robot_(checked(std::move(robot)))
{
}

void CHRONO_DiffDrivePlant::step(real_t h)
{
    robot_->update(h);
    system_.DoStepDynamics(h);
}

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_CHRONO
