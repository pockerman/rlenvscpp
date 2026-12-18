"""Steering with a servo.

A 1:10 scale car follows a double lane change with pure pursuit: each step it aims for a point on
the lane ahead and asks for the steering angle that would curve it there. The front wheels are
turned by a servo, which takes time to get to the angle it is asked for, and works against the
tyres, which push the wheels back straight. The example drives the lane change with ideal
steering, with a standard servo, a slow one and a micro servo, and compares how far each strays
from the lane, how far the wheels lag the command, and what the servo draws from its battery.

The Python version of servo_steering.cpp; it prints the same.

Usage: python servo_steering.py
"""

import math

from bitsim.actuators import Battery, BatteryParameters, Servo, ServoParameters
from bitsim.dynamics import BicycleVehicleModelDynamics, BicycleVehicleModelDynamicsConfig
from bitsim.printing import print_title

DT = 0.002        # the step of the simulation [s]
WHEELBASE = 0.26  # [m]
SPEED = 3.0       # [m/s]
LOOKAHEAD = 0.35  # how far ahead pure pursuit aims [m]
MAX_STEER = 0.5   # the most the wheels turn either way [rad]
ALIGNING = 1.0    # the tyres' aligning torque per radian of steer [N m/rad]
END = 7.0         # the lane change is done by here [m]
TO_DEGREES = 180.0 / 3.14159265358979323846


def smoothstep(x, start, stop):
    t = min(max((x - start) / (stop - start), 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


def lane(x):
    """The lane: straight, half a metre to the left between 3 and 4.5 m, and back"""
    return 0.5 * (smoothstep(x, 2.0, 3.0) - smoothstep(x, 4.5, 5.5))


def pursue(x, y, heading):
    """Pure pursuit: the steering angle that curves the car through the point of the lane
    LOOKAHEAD ahead"""
    tx = x + LOOKAHEAD
    ty = lane(tx)
    alpha = math.atan2(ty - y, tx - x) - heading
    distance = math.hypot(tx - x, ty - y)
    return min(max(math.atan(2.0 * WHEELBASE * math.sin(alpha) / distance), -MAX_STEER),
               MAX_STEER)


def degrees(angle):
    """An angle in degrees, with no -0.0 for what rounds to zero"""
    d = angle * TO_DEGREES
    return 0.0 if abs(d) < 0.05 else d


class Drive:
    def __init__(self):
        self.worst = 0.0  # the farthest from the lane [m]
        self.rms = 0.0    # the root mean square of the distance from the lane [m]
        self.lag = 0.0    # the most the wheels were from the command [rad]
        self.mean = 0.0   # the servo's mean current [A]
        self.peak = 0.0   # its highest current [A]
        self.trace = []   # time, command and wheel angle, every 0.05 s


def drive(servo_parameters, pack):
    """Drive the lane change, steered by the servo, or ideally with none"""
    car = BicycleVehicleModelDynamics(BicycleVehicleModelDynamicsConfig(DT, WHEELBASE))
    servo = Servo(servo_parameters, battery=pack) if servo_parameters is not None else None
    result = Drive()
    squares = 0.0
    steps = 0
    k = 0
    while car.state["X"] < END:
        s = car.state
        command = pursue(s["X"], s["Y"], s["Theta"])
        steer = command
        if servo is not None:
            # the tyres push the wheels back straight
            servo.set_angle(command)
            servo.load_torque = -ALIGNING * servo.angle
            servo.step(DT)
            pack.step(DT)
            steer = servo.angle
            result.peak = max(result.peak, servo.current)
        if k % 25 == 0:
            result.trace.append((k * DT, command, steer))
        car.step(v=SPEED, delta=steer)

        off = car.state["Y"] - lane(car.state["X"])
        result.worst = max(result.worst, abs(off))
        result.lag = max(result.lag, abs(command - steer))
        squares += off * off
        steps += 1
        k += 1
    result.rms = math.sqrt(squares / steps)
    result.mean = pack.charge_drawn * 3600.0 / (steps * DT) if servo is not None else 0.0
    return result


def row(name, d):
    print(f"    {name:<18}{d.worst * 100.0:8.1f}{d.rms * 100.0:9.1f}{d.lag * TO_DEGREES:14.1f}"
          f"{d.mean:12.2f}{d.peak:8.2f}")


def main():
    print_title("1. A double lane change at 3 m/s")
    print("  a 1:10 car, wheelbase 26 cm, pure pursuit 35 cm ahead, the wheels turned by the "
          "servo\n  against the tyres' aligning torque of 1 N m/rad\n")
    print("    steering           off the lane [cm]   wheels behind   servo current [A]")
    print("                        worst      rms     [degrees]        mean    peak")
    # a standard servo on a receiver pack of 5 NiMH cells, the same slowed to 0.7 s per 60
    # degrees, and a micro servo on 4 cells
    slow = ServoParameters.standard()
    slow.max_speed = 1.5
    ideal = drive(None, None)
    standard = drive(ServoParameters.standard(), Battery(BatteryParameters.nimh(5, 2.0)))
    slowed = drive(slow, Battery(BatteryParameters.nimh(5, 2.0)))
    micro = drive(ServoParameters.micro(), Battery(BatteryParameters.nimh(4, 0.8)))
    row("ideal", ideal)
    row("standard servo", standard)
    row("slow servo", slowed)
    row("micro servo", micro)

    print_title("2. Into the lane change: what the wheels are asked, what they do")
    print("                 standard servo          micro servo")
    print("    time [s]   asked  wheels [deg]   asked  wheels [deg]")
    for (t, s_asked, s_wheels), (_, m_asked, m_wheels) in zip(standard.trace, micro.trace):
        if t < 0.5 or t > 1.3:
            continue
        print(f"{t:12.2f}{degrees(s_asked):8.1f}{degrees(s_wheels):14.1f}"
              f"{degrees(m_asked):8.1f}{degrees(m_wheels):14.1f}")


if __name__ == "__main__":
    main()
