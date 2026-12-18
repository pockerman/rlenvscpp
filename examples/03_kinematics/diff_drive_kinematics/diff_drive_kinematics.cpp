// The kinematics of a differential drive robot with DiffDriveKinematics: the robot drives straight,
// then a quarter of a circle, and the example compares where it ends up with where the geometry
// of a circle says it should be.
//
// Usage: diff_drive_kinematics

#include "bitsim/dynamics/diff_drive_kinematics.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/utils/io/print_utils.h"

#include <array>
#include <iomanip>
#include <iostream>
#include <string>

namespace diff_drive_kinematics
{

using namespace bitsim::dynamics;
using namespace bitsim::utils::io;
using bitsim::real_t;

const real_t PI = bitsim::consts::maths::PI;
const real_t DEG = PI / 180.0;

DiffDriveInput command(real_t v, real_t w)
{
    // v [m/s], w [rad/s], and no errors in the distance or the turn
    return {v, w, {0.0, 0.0}};
}

void print_pose(const std::string &label, const DiffDriveKinematics &robot)
{
    std::cout << "  " << label << ": x = " << std::fixed << std::setprecision(3) << clean(robot.x())
              << " m, y = " << clean(robot.y()) << " m, theta = " << std::setprecision(1)
              << clean(robot.theta() / DEG) << " deg\n";
}

void run()
{
    const real_t dt = 0.1;
    DiffDriveKinematics robot;

    print_title("1. Straight ahead");
    print_pose("start", robot);
    for (int k = 0; k < 20; ++k)
    {
        robot.step(command(0.5, 0.0), dt);
    }
    print_pose("after 2 s at 0.5 m/s", robot);

    print_title("2. A quarter of a circle to the left");
    // 0.5 m/s turning at 45 deg/s: a circle of radius v / w, a quarter of it in 2 s
    const real_t v = 0.5;
    const real_t w = 45.0 * DEG;
    const real_t radius = v / w;
    for (int k = 0; k < 20; ++k)
    {
        robot.step(command(v, w), dt);
    }
    print_pose("after 2 s at 45 deg/s", robot);
    print_number("radius v / w [m]", radius);
    std::cout << "  a quarter circle from (1, 0) facing x ends at (" << std::setprecision(3)
              << 1.0 + radius << ", " << radius << ") facing y\n";
}

} // namespace diff_drive_kinematics

int main()
{
    diff_drive_kinematics::run();
    return 0;
}
