// Steering with a servo. A 1:10 scale car follows a double lane change with pure pursuit: each
// step it aims for a point on the lane ahead and asks for the steering angle that would curve it
// there. The front wheels are turned by a servo, which takes time to get to the angle it is asked
// for, and works against the tyres, which push the wheels back straight. The example drives the
// lane change with ideal steering, with a standard servo, a slow one and a micro servo, and
// compares how far each strays from the lane, how far the wheels lag the command, and what the
// servo draws from its battery.
//
// Usage: servo_steering

#include "bitsim/actuators/backends/sim_servo_backend.h"
#include "bitsim/actuators/battery.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/dynamics/bicycle_vehicle_model_dynamics.h"
#include "bitsim/utils/io/print_utils.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace servo_steering
{

using bitsim::real_t;
using namespace bitsim::actuators;
using bitsim::actuators::backends::ServoParameters;
using bitsim::actuators::backends::SIM_ServoBackend;
using bitsim::dynamics::BicycleInput;
using bitsim::dynamics::BicycleVehicleModelDynamics;

const real_t DT = 0.002;       // the step of the simulation [s]
const real_t WHEELBASE = 0.26; // [m]
const real_t SPEED = 3.0;      // [m/s]
const real_t LOOKAHEAD = 0.35; // how far ahead pure pursuit aims [m]
const real_t MAX_STEER = 0.5;  // the most the wheels turn either way [rad]
const real_t ALIGNING = 1.0;   // the tyres' aligning torque per radian of steer [N m/rad]
const real_t END = 7.0;        // the lane change is done by here [m]
const real_t TO_DEGREES = 180.0 / 3.14159265358979323846;

// The lane: straight, half a metre to the left between 3 and 4.5 m, and back
real_t smoothstep(real_t x, real_t from, real_t to)
{
    const real_t t = std::clamp((x - from) / (to - from), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

real_t lane(real_t x) { return 0.5 * (smoothstep(x, 2.0, 3.0) - smoothstep(x, 4.5, 5.5)); }

// Pure pursuit: the steering angle that curves the car through the point of the lane LOOKAHEAD
// ahead
real_t pursue(real_t x, real_t y, real_t heading)
{
    const real_t tx = x + LOOKAHEAD;
    const real_t ty = lane(tx);
    const real_t alpha = std::atan2(ty - y, tx - x) - heading;
    const real_t distance = std::hypot(tx - x, ty - y);
    return std::clamp(std::atan(2.0 * WHEELBASE * std::sin(alpha) / distance), -MAX_STEER,
                      MAX_STEER);
}

// An angle in degrees, with no -0.0 for what rounds to zero
real_t degrees(real_t angle)
{
    const real_t d = angle * TO_DEGREES;
    return std::abs(d) < 0.05 ? 0.0 : d;
}

struct Drive
{
    real_t worst{0.0}; // the farthest from the lane [m]
    real_t rms{0.0};   // the root mean square of the distance from the lane [m]
    real_t lag{0.0};   // the most the wheels were from the command [rad]
    real_t mean{0.0};  // the servo's mean current [A]
    real_t peak{0.0};  // its highest current [A]
    std::vector<std::array<real_t, 3>> trace; // time, command and wheel angle, every 0.05 s
};

// Drive the lane change, steered by the servo, or ideally with none
Drive drive(const std::optional<ServoParameters> &servo_parameters, std::shared_ptr<Battery> pack)
{
    BicycleVehicleModelDynamics car({DT, WHEELBASE});
    std::optional<SIM_ServoBackend> servo;
    if (servo_parameters)
    {
        servo.emplace(*servo_parameters);
        servo->connect(pack);
    }

    Drive result;
    real_t squares = 0.0;
    int steps = 0;
    for (int k = 0; car.get_state()[0] < END; ++k)
    {
        const auto &s = car.get_state();
        const real_t command = pursue(s[0], s[1], s[2]);
        real_t steer = command;
        if (servo)
        {
            // the tyres push the wheels back straight
            servo->set_target_angle(command);
            servo->set_load_torque(-ALIGNING * servo->angle());
            servo->step(DT);
            pack->step(DT);
            steer = servo->angle();
            result.peak = std::max(result.peak, servo->current());
        }
        if (k % 25 == 0)
        {
            result.trace.push_back({k * DT, command, steer});
        }
        car.step(BicycleInput{SPEED, steer, {0.0, 0.0}}, DT);

        const real_t off = car.get_state()[1] - lane(car.get_state()[0]);
        result.worst = std::max(result.worst, std::abs(off));
        result.lag = std::max(result.lag, std::abs(command - steer));
        squares += off * off;
        ++steps;
    }
    result.rms = std::sqrt(squares / steps);
    result.mean = servo ? pack->charge_drawn() * 3600.0 / (steps * DT) : 0.0;
    return result;
}

void row(const std::string &name, const Drive &d)
{
    std::cout << "    " << std::left << std::setw(18) << name << std::right << std::fixed
              << std::setprecision(1) << std::setw(8) << d.worst * 100.0 << std::setw(9)
              << d.rms * 100.0 << std::setw(14) << d.lag * TO_DEGREES << std::setw(12)
              << std::setprecision(2) << d.mean << std::setw(8) << d.peak << "\n";
}

void run()
{
    bitsim::utils::io::print_title("1. A double lane change at 3 m/s");
    std::cout << "  a 1:10 car, wheelbase 26 cm, pure pursuit 35 cm ahead, the wheels turned by "
                 "the servo\n  against the tyres' aligning torque of 1 N m/rad\n\n"
              << "    steering           off the lane [cm]   wheels behind   servo current [A]\n"
              << "                        worst      rms     [degrees]        mean    peak\n";
    // a standard servo on a receiver pack of 5 NiMH cells, the same slowed to 0.7 s per 60
    // degrees, and a micro servo on 4 cells
    ServoParameters slow = ServoParameters::standard();
    slow.max_speed = 1.5;
    const Drive ideal = drive(std::nullopt, nullptr);
    const Drive standard = drive(ServoParameters::standard(),
                                 std::make_shared<Battery>(BatteryParameters::nimh(5, 2.0)));
    const Drive slowed = drive(slow, std::make_shared<Battery>(BatteryParameters::nimh(5, 2.0)));
    const Drive micro =
        drive(ServoParameters::micro(), std::make_shared<Battery>(BatteryParameters::nimh(4, 0.8)));
    row("ideal", ideal);
    row("standard servo", standard);
    row("slow servo", slowed);
    row("micro servo", micro);

    bitsim::utils::io::print_title(
        "2. Into the lane change: what the wheels are asked, what they do");
    std::cout << "                 standard servo          micro servo\n"
              << "    time [s]   asked  wheels [deg]   asked  wheels [deg]\n";
    const std::size_t n = std::min(standard.trace.size(), micro.trace.size());
    for (std::size_t i = 0; i < n; ++i)
    {
        const real_t t = standard.trace[i][0];
        if (t < 0.5 || t > 1.3)
        {
            continue;
        }
        std::cout << std::setw(12) << std::setprecision(2) << t << std::setprecision(1)
                  << std::setw(8) << degrees(standard.trace[i][1]) << std::setw(14)
                  << degrees(standard.trace[i][2]) << std::setw(8) << degrees(micro.trace[i][1])
                  << std::setw(14) << degrees(micro.trace[i][2]) << "\n";
    }
}

} // namespace servo_steering

int main()
{
    servo_steering::run();
    return 0;
}
