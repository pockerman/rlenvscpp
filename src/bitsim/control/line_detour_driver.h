#ifndef BITSIM_CONTROL_LINE_DETOUR_DRIVER_H
#define BITSIM_CONTROL_LINE_DETOUR_DRIVER_H

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/control/infrared_line_follower.h"

#include <string>

namespace bitsim
{
namespace sensors
{
class InfraredSensor;
}

namespace control
{

/**
 * @class LineDetourDriver
 * @ingroup bitsim_control
 * @brief Follow a line with infrared elements, and drive around the obstacles an ultrasonic
 * sensor hears on it.
 *
 * It follows the line with an InfraredLineFollower. When the sonar hears an obstacle closer
 * than stop_distance, it turns right on the spot by turn_away_angle, then drives an arc to the
 * left of radius detour_radius. The arc swings out around the obstacle and comes back to the
 * line on the other side of it. When the middle element finds the line, it drives on until the
 * wheels are over it, turns right on the spot until the middle element is on it again, and
 * follows the line.
 *
 * The detours go to the right, so the outside of a track driven counterclockwise, where there
 * is room, must be on the right of the robot.
 */
class LineDetourDriver
{
  public:
    enum class State
    {
        FOLLOW,    ///< follow the line
        TURN_AWAY, ///< turn right on the spot, away from the obstacle
        DETOUR,    ///< drive an arc to the left, around the obstacle
        CROSS,     ///< drive on until the wheels are over the line
        ALIGN      ///< turn right on the spot onto the line
    };

    struct Parameters
    {
        InfraredLineFollower::Parameters follow{}; ///< following the line
        real_t stop_distance{0.5};                 ///< [m] an obstacle closer than this is avoided
        real_t turn_away_angle{60.0 * consts::maths::PI / 180.0}; ///< [rad] right, before the arc
        real_t detour_radius{1.2};                                ///< [m] of the arc
        real_t detour_speed{0.25};                                ///< [m/s] on the arc
        real_t pivot_rate{1.0}; ///< [rad/s] the fastest turn on the spot
    };

    ///
    /// \param ir_ahead [m] how far ahead of the axle the infrared elements are
    ///
    explicit LineDetourDriver(real_t ir_ahead);
    LineDetourDriver(real_t ir_ahead, const Parameters &parameters);

    ///
    /// \brief The command for the last readings of the infrared elements and the sonar
    /// \param ir the infrared elements, left to right
    /// \param sonar [m] the distance the sonar measured
    /// \param driven [m] how far the robot has driven so far, from whatever measures it; only
    /// differences of it are used
    /// \param heading [rad] the heading of the robot, counterclockwise
    /// \param dt [s] since the last command
    ///
    cmds::DiffDriveVelocityCmd command(const sensors::InfraredSensor &ir, real_t sonar,
                                       real_t driven, real_t heading, real_t dt);

    State state() const noexcept { return state_; }
    bool has_given_up() const noexcept { return follower_.has_given_up(); }
    ///
    /// \brief True while following the line without seeing it
    ///
    bool is_lost() const noexcept { return state_ == State::FOLLOW && follower_.is_lost(); }
    uint_t n_detours() const noexcept { return n_detours_; }
    const Parameters &parameters() const noexcept { return p_; }

  private:
    bool turning_(real_t heading) const;
    real_t pivot_rate_(real_t heading) const;

    real_t ir_ahead_;
    Parameters p_;
    InfraredLineFollower follower_;
    State state_{State::FOLLOW};
    real_t turn_to_{0.0};
    real_t cross_from_{0.0};
    uint_t n_detours_{0};
};

///
/// \brief "follow", "turn away", "detour", "cross" or "align"
///
std::string to_string(LineDetourDriver::State state);

} // namespace control
} // namespace bitsim

#endif // BITSIM_CONTROL_LINE_DETOUR_DRIVER_H
