#ifndef BITSIM_RUNTIME_CHRONO_DIFF_DRIVE_PLANT_H
#define BITSIM_RUNTIME_CHRONO_DIFF_DRIVE_PLANT_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "bitsim/bitsim_types.h"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/runtime/plant_base.h"

#include <chrono/physics/ChSystem.h>

#include <memory>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A Chrono differential drive robot in its Chrono system, as the plant of a
/// StackSimulation
///
/// @details A step steps the robot's motors and then the system, as a SimulationClock's stepper
/// does for a Runner. The robot is the one its tasks hold: SensorTask reads its sensors,
/// DiffDriveCommandTask commands it and DiffDriveOdometryTask reads its encoders.
///
class CHRONO_DiffDrivePlant final : public PlantBase
{
  public:
    using robot_type = rb::bitsim_chrono::CHRONO_DiffDriveRobot;

    ///
    /// @param system The system the robot was added to; it must outlive the plant
    /// @param robot The robot, which its tasks hold too
    /// @throws std::invalid_argument for no robot
    ///
    CHRONO_DiffDrivePlant(chrono::ChSystem &system, std::shared_ptr<robot_type> robot);

    void step(real_t h) override;

    ///
    /// @brief The system's time [s]
    ///
    real_t time() const { return system_.GetChTime(); }

    const robot_type &robot() const noexcept { return *robot_; }

  private:
    chrono::ChSystem &system_;
    std::shared_ptr<robot_type> robot_;
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_CHRONO

#endif // BITSIM_RUNTIME_CHRONO_DIFF_DRIVE_PLANT_H
