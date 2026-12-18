// The kinematics of a differential drive robot with DiffDriveKinematics: how the speeds of its two
// wheels make it drive and turn, and back; then the robot drives straight and a quarter of a
// circle, its wheels set for each, and the example checks where it ends up against the geometry
// of a circle, and that it turns about a point that stays put.
//
// Usage: diff_drive_kinematics

#include "bitsim/dynamics/diff_drive_kinematics.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/utils/io/print_utils.h"

#include <cmath>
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

// The robot: wheels of radius 5 cm, 30 cm apart
const real_t WHEEL_RADIUS = 0.05; // [m]
const real_t AXLE = 0.3;          // the distance between the wheels [m]
const real_t DT = 0.1;            // [s]

void print_pose(const std::string &label, const DiffDriveKinematics &robot)
{
    std::cout << "  " << label << ": x = " << std::fixed << std::setprecision(3) << clean(robot.x())
              << " m, y = " << clean(robot.y()) << " m, theta = " << std::setprecision(1)
              << clean(robot.theta() / DEG) << " deg\n";
}

// The speed, the rate of turn and the turning radius for the wheel speeds
void print_motion(const std::string &label, real_t right, real_t left)
{
    const auto u = DiffDriveKinematics::from_wheel_speeds(right, left, WHEEL_RADIUS, AXLE);
    std::cout << "  " << std::left << std::setw(16) << label << std::right << std::fixed
              << std::setprecision(1) << std::setw(6) << right << std::setw(7) << left
              << std::setprecision(3) << std::setw(9) << clean(u.v) << std::setw(9) << clean(u.w)
              << std::setw(10);
    if (std::abs(u.w) < 1.0e-12)
    {
        std::cout << "none"
                  << "\n";
    }
    else
    {
        std::cout << clean(u.v / u.w) << "\n";
    }
}

// The centre of the circle the robot turns about: v / w to its left
void print_centre(const std::string &label, const DiffDriveKinematics &robot, real_t radius)
{
    const real_t cx = robot.x() - radius * std::sin(robot.theta());
    const real_t cy = robot.y() + radius * std::cos(robot.theta());
    std::cout << "  " << label << ": (" << std::fixed << std::setprecision(3) << clean(cx) << ", "
              << clean(cy) << ")\n";
}

// Drive for time [s] with the wheels set for v and w
void drive(DiffDriveKinematics &robot, real_t v, real_t w, real_t time)
{
    const auto wheels = DiffDriveKinematics::to_wheel_speeds(v, w, WHEEL_RADIUS, AXLE);
    const auto u =
        DiffDriveKinematics::from_wheel_speeds(wheels.right, wheels.left, WHEEL_RADIUS, AXLE);
    const int n = static_cast<int>(std::lround(time / DT));
    for (int k = 0; k < n; ++k)
    {
        robot.step(u, DT);
    }
}

void run()
{
    print_title("1. From the wheels to the robot");
    std::cout << "  wheels 5 cm in radius, 30 cm apart\n";
    std::cout << "  " << std::left << std::setw(16) << "" << std::right << std::setw(6) << "right"
              << std::setw(7) << "left" << std::setw(9) << "v" << std::setw(9) << "w"
              << std::setw(10) << "radius"
              << "\n";
    std::cout << "  " << std::left << std::setw(16) << "" << std::right << std::setw(13)
              << "[rad/s]" << std::setw(9) << "[m/s]" << std::setw(9) << "[rad/s]" << std::setw(10)
              << "[m]"
              << "\n";
    print_motion("straight", 10.0, 10.0);
    print_motion("a wide left", 12.0, 8.0);
    print_motion("about the left", 10.0, 0.0);
    print_motion("on the spot", 5.0, -5.0);

    print_title("2. From the robot to the wheels");
    const real_t v = 0.5;
    const real_t w = 45.0 * DEG;
    const auto wheels = DiffDriveKinematics::to_wheel_speeds(v, w, WHEEL_RADIUS, AXLE);
    print_number("v [m/s]", v);
    print_number("w [deg/s]", w / DEG);
    print_number("right wheel [rad/s]", wheels.right);
    print_number("left wheel [rad/s]", wheels.left);
    const auto back =
        DiffDriveKinematics::from_wheel_speeds(wheels.right, wheels.left, WHEEL_RADIUS, AXLE);
    print_error("and back: error in v", std::abs(back.v - v));
    print_error("and back: error in w", std::abs(back.w - w));

    print_title("3. Straight ahead");
    DiffDriveKinematics robot;
    print_pose("start", robot);
    drive(robot, 0.5, 0.0, 2.0);
    print_pose("after 2 s at 0.5 m/s", robot);

    print_title("4. A quarter of a circle to the left");
    // 0.5 m/s turning at 45 deg/s: a circle of radius v / w, a quarter of it in 2 s
    const real_t radius = v / w;
    print_centre("centre of rotation at 0 s", robot, radius);
    drive(robot, v, w, 1.0);
    print_centre("centre of rotation at 1 s", robot, radius);
    drive(robot, v, w, 1.0);
    print_centre("centre of rotation at 2 s", robot, radius);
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
