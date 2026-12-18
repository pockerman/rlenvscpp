"""The kinematics of a differential drive robot with DiffDriveKinematics: the robot drives straight,
then a quarter of a circle, and the example compares where it ends up with where the geometry
of a circle says it should be.

The Python version of diff_drive_kinematics.cpp; it prints the same.

Usage: python diff_drive_kinematics.py
"""

import math

from bitsim.dynamics import DiffDriveKinematics
from bitsim.printing import clean, print_number, print_title

DEG = math.pi / 180.0


def print_pose(label, robot):
    print(f"  {label}: x = {clean(robot.x):.3f} m, y = {clean(robot.y):.3f} m, "
          f"theta = {clean(robot.theta / DEG):.1f} deg")


def main():
    # v [m/s] and w [rad/s] go to step(); with no errors in the distance or the turn
    robot = DiffDriveKinematics(dt=0.1)

    print_title("1. Straight ahead")
    print_pose("start", robot)
    for _ in range(20):
        robot.step(v=0.5, w=0.0)
    print_pose("after 2 s at 0.5 m/s", robot)

    print_title("2. A quarter of a circle to the left")
    # 0.5 m/s turning at 45 deg/s: a circle of radius v / w, a quarter of it in 2 s
    v = 0.5
    w = 45.0 * DEG
    radius = v / w
    for _ in range(20):
        robot.step(v=v, w=w)
    print_pose("after 2 s at 45 deg/s", robot)
    print_number("radius v / w [m]", radius)
    print(f"  a quarter circle from (1, 0) facing x ends at ({1.0 + radius:.3f}, {radius:.3f}) "
          "facing y")


if __name__ == "__main__":
    main()
