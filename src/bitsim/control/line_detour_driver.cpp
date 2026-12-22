#include "bitsim/control/line_detour_driver.h"
#include "bitsim/sensors/infrared_sensor.h"

#include <algorithm>
#include <cmath>

namespace bitsim
{
namespace control
{

namespace
{
const real_t PI = consts::maths::PI;

uint_t middle(const sensors::InfraredSensor &ir) { return ir.n_elements() / 2; }
} // namespace

LineDetourDriver::LineDetourDriver(real_t ir_ahead) : LineDetourDriver(ir_ahead, Parameters{}) {}

LineDetourDriver::LineDetourDriver(real_t ir_ahead, const Parameters &parameters)
    : ir_ahead_(ir_ahead), p_(parameters), follower_(parameters.follow)
{
}

cmds::DiffDriveVelocityCmd LineDetourDriver::command(const sensors::InfraredSensor &ir,
                                                     real_t sonar, real_t driven, real_t heading,
                                                     real_t dt)
{
    switch (state_)
    {
    case State::FOLLOW:
        if (sonar < p_.stop_distance)
        {
            turn_to_ = heading - p_.turn_away_angle;
            ++n_detours_;
            state_ = State::TURN_AWAY;
            return command(ir, sonar, driven, heading, dt);
        }
        return follower_.command(ir, dt);

    case State::TURN_AWAY:
        if (turning_(heading))
        {
            return {0.0, -pivot_rate_(heading)};
        }
        state_ = State::DETOUR;
        [[fallthrough]];

    case State::DETOUR:
        if (ir.is_dark(middle(ir)))
        {
            cross_from_ = driven;
            state_ = State::CROSS;
            return command(ir, sonar, driven, heading, dt);
        }
        return {p_.detour_speed, p_.detour_speed / p_.detour_radius};

    case State::CROSS:
        if (driven - cross_from_ < ir_ahead_)
        {
            return {p_.detour_speed, 0.0};
        }
        state_ = State::ALIGN;
        [[fallthrough]];

    case State::ALIGN:
        // Turning right, the elements sweep across the line: first the right one, then the
        // middle one
        if (!ir.is_dark(middle(ir)) || ir.is_dark(ir.n_elements() - 1))
        {
            return {0.0, -0.5 * p_.pivot_rate};
        }
        state_ = State::FOLLOW;
        return follower_.command(ir, dt);
    }
    return {};
}

// True while the heading is not yet turn_to_
bool LineDetourDriver::turning_(real_t heading) const
{
    return std::abs(std::remainder(turn_to_ - heading, 2.0 * PI)) > 0.02;
}

// Slow down near the heading: the motors take a moment to stop
real_t LineDetourDriver::pivot_rate_(real_t heading) const
{
    const real_t error = std::abs(std::remainder(turn_to_ - heading, 2.0 * PI));
    return std::clamp(2.0 * error, 0.2, p_.pivot_rate);
}

std::string to_string(LineDetourDriver::State state)
{
    switch (state)
    {
    case LineDetourDriver::State::FOLLOW:
        return "follow";
    case LineDetourDriver::State::TURN_AWAY:
        return "turn away";
    case LineDetourDriver::State::DETOUR:
        return "detour";
    case LineDetourDriver::State::CROSS:
        return "cross";
    case LineDetourDriver::State::ALIGN:
        return "align";
    }
    return "";
}

} // namespace control
} // namespace bitsim
