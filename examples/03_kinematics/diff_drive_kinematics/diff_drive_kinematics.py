"""The kinematics of a differential drive robot with DiffDriveKinematics: how the speeds of its two
wheels make it drive and turn, and back; then the robot drives straight and a quarter of a
circle, its wheels set for each, and the example checks where it ends up against the geometry
of a circle, and that it turns about a point that stays put.

The Python version of diff_drive_kinematics.cpp; it prints the same.

Usage: python diff_drive_kinematics.py
"""

import math

from bitsim.dynamics import DiffDriveKinematics
from bitsim.printing import clean, print_error, print_number, print_title

DEG = math.pi / 180.0

# The robot: wheels of radius 5 cm, 30 cm apart
WHEEL_RADIUS = 0.05  # [m]
AXLE = 0.3  # the distance between the wheels [m]
DT = 0.1  # [s]


def print_pose(label, robot):
    print(f"  {label}: x = {clean(robot.x):.3f} m, y = {clean(robot.y):.3f} m, "
          f"theta = {clean(robot.theta / DEG):.1f} deg")


def print_motion(label, right, left):
    """The speed, the rate of turn and the turning radius for the wheel speeds"""
    v, w = DiffDriveKinematics.from_wheel_speeds(right, left, r=WHEEL_RADIUS, l=AXLE)
    radius = "none" if abs(w) < 1.0e-12 else f"{clean(v / w):.3f}"
    print(f"  {label:<16}{right:6.1f}{left:7.1f}{clean(v):9.3f}{clean(w):9.3f}{radius:>10}")


def print_centre(label, robot, radius):
    """The centre of the circle the robot turns about: v / w to its left"""
    cx = robot.x - radius * math.sin(robot.theta)
    cy = robot.y + radius * math.cos(robot.theta)
    print(f"  {label}: ({clean(cx):.3f}, {clean(cy):.3f})")


def drive(robot, v, w, time):
    """Drive for time [s] with the wheels set for v and w"""
    right, left = DiffDriveKinematics.to_wheel_speeds(v, w, r=WHEEL_RADIUS, l=AXLE)
    v_wheels, w_wheels = DiffDriveKinematics.from_wheel_speeds(right, left, r=WHEEL_RADIUS,
                                                               l=AXLE)
    for _ in range(round(time / DT)):
        robot.step(v=v_wheels, w=w_wheels, dt=DT)


def main():
    print_title("1. From the wheels to the robot")
    print("  wheels 5 cm in radius, 30 cm apart")
    print(f"  {'':<16}{'right':>6}{'left':>7}{'v':>9}{'w':>9}{'radius':>10}")
    print(f"  {'':<16}{'[rad/s]':>13}{'[m/s]':>9}{'[rad/s]':>9}{'[m]':>10}")
    print_motion("straight", 10.0, 10.0)
    print_motion("a wide left", 12.0, 8.0)
    print_motion("about the left", 10.0, 0.0)
    print_motion("on the spot", 5.0, -5.0)

    print_title("2. From the robot to the wheels")
    v = 0.5
    w = 45.0 * DEG
    right, left = DiffDriveKinematics.to_wheel_speeds(v, w, r=WHEEL_RADIUS, l=AXLE)
    print_number("v [m/s]", v)
    print_number("w [deg/s]", w / DEG)
    print_number("right wheel [rad/s]", right)
    print_number("left wheel [rad/s]", left)
    v_back, w_back = DiffDriveKinematics.from_wheel_speeds(right, left, r=WHEEL_RADIUS, l=AXLE)
    print_error("and back: error in v", abs(v_back - v))
    print_error("and back: error in w", abs(w_back - w))

    print_title("3. Straight ahead")
    robot = DiffDriveKinematics()
    print_pose("start", robot)
    drive(robot, 0.5, 0.0, 2.0)
    print_pose("after 2 s at 0.5 m/s", robot)

    print_title("4. A quarter of a circle to the left")
    # 0.5 m/s turning at 45 deg/s: a circle of radius v / w, a quarter of it in 2 s
    radius = v / w
    print_centre("centre of rotation at 0 s", robot, radius)
    drive(robot, v, w, 1.0)
    print_centre("centre of rotation at 1 s", robot, radius)
    drive(robot, v, w, 1.0)
    print_centre("centre of rotation at 2 s", robot, radius)
    print_pose("after 2 s at 45 deg/s", robot)
    print_number("radius v / w [m]", radius)
    print(f"  a quarter circle from (1, 0) facing x ends at ({1.0 + radius:.3f}, {radius:.3f}) "
          "facing y")


if __name__ == "__main__":
    main()
