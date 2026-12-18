\page bitsim_example_servo_steering Steering with a servo

A car-like robot steers its front wheels with a servo. A controller can ask for any steering angle,
but the servo takes time to get there, and the tyres push back: their *aligning torque* tries to
straighten the wheels, more the further they are turned. This example drives a 1:10 scale car
through a double lane change at 3 m/s with pure pursuit, steered ideally and by three servos, and
shows what each costs in staying on the lane.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## The servo

\ref bitsim::actuators::backends::SIM_ServoBackend "SIM_ServoBackend" is a model of a hobby servo:
a small DC motor behind a gearbox, and a controller that turns the output shaft to the angle a pulse
width commands, 1000 to 2000 µs for -60° to 60°.

- The controller drives the motor in proportion to the angle error, up to full drive, and turns it
  off within a deadband of a few microseconds of pulse.
- The motor's torque falls with its speed, from the stall torque at rest to nothing at its top
  speed, and the shaft turns at the speed at which it balances the load and the friction of the
  gears. So with no load the servo moves at its top speed, under a load more slowly, and a load
  larger than its stall torque turns it back.
- It draws more current the harder it pushes, holding against a load as well as moving it, and on a
  \ref bitsim::actuators::Battery "Battery" it is as fast and as strong as the battery's voltage
  lets it be.

\ref bitsim::actuators::backends::ServoParameters::standard "ServoParameters::standard" is a
standard servo, 1 N m and 0.14 s per 60° at 6 V, such as an MG996R;
\ref bitsim::actuators::backends::ServoParameters::micro "micro" a micro servo, 0.18 N m and 0.1 s
per 60° at 4.8 V, such as an SG90.

## The car

The car is \ref bitsim::dynamics::BicycleKinematics "BicycleKinematics", the
kinematic bicycle, with a wheelbase of 26 cm. Pure pursuit steers it: each step it picks the point
of the lane 35 cm ahead and asks for the steering angle of the arc through it,
\f$ \delta = \arctan(2 L \sin\alpha / d) \f$, with \f$\alpha\f$ the angle to the point from the
heading and d its distance. The tyres' aligning torque on the servo is \f$ -1\,\text{N m/rad}
\times \delta \f$. The servos run on receiver packs of NiMH cells: 5 for the standard servo, 4 for
the micro.

## Running the example

@code{.sh}
./servo_steering
@endcode

## Output

@code
1. A double lane change at 3 m/s
  a 1:10 car, wheelbase 26 cm, pure pursuit 35 cm ahead, the wheels turned by the servo
  against the tyres' aligning torque of 1 N m/rad

    steering           off the lane [cm]   wheels behind   servo current [A]
                        worst      rms     [degrees]        mean    peak
    ideal                  4.3      1.7           0.0        0.00    0.00
    standard servo         4.2      1.7           0.9        0.22    0.74
    slow servo            41.9     17.9          40.5        0.40    1.15
    micro servo            7.9      3.4          10.0        0.34    0.73

2. Into the lane change: what the wheels are asked, what they do
                 standard servo          micro servo
    time [s]   asked  wheels [deg]   asked  wheels [deg]
        0.50     0.0           0.0     0.0           0.0
        0.55     0.0           0.0     0.0           0.0
        0.60     5.8           5.1     6.0           4.4
        0.65    13.5          12.7    14.7          10.6
        0.70    15.5          15.0    19.5          11.2
        0.75    13.0          12.6    19.6          11.3
        0.80     8.5           8.9    16.0          11.3
        0.85     2.5           3.0     9.0           7.5
        0.90    -5.1          -4.4    -0.6          -0.1
        0.95   -12.9         -12.2   -11.2          -8.5
        1.00   -15.1         -14.6   -17.7         -11.2
        1.05   -13.0         -12.5   -21.0         -11.3
        1.10    -8.9          -9.2   -20.7         -11.3
        1.15    -4.6          -5.1   -16.7         -11.3
        1.20    -1.5          -2.0    -9.4          -7.8
        1.25     0.3          -0.2    -3.3          -2.8
        1.30     1.1           0.6     0.6           0.2
@endcode

**The standard servo** keeps up: its wheels are never more than about a degree from what pure pursuit
asks, and the car stays as close to the lane as with ideal steering, 4.2 cm at worst.

**The slow servo**, the standard one slowed to 0.7 s per 60°, cannot turn the wheels as fast as the
lane change asks at 3 m/s. The wheels arrive late, the car overshoots the new lane, pure pursuit
steers back hard, and the car weaves: 42 cm off the lane at worst, its wheels 40° from where they
should be.

**The micro servo** is fast enough, but not strong enough. Its stall torque, 0.18 N m at 4.8 V and
a little more on a fresh pack of 4 cells at 5.6 V, holds the wheels against the tyres'
1 N m/rad only up to about 11°: the table shows its wheels stuck there while 20° is asked. The car
takes the lane change wider, 7.9 cm off at worst.

So a steering servo has to be fast enough for the speed the car drives at, and strong enough for
its tyres: at speed and with grippy tyres, both matter.

## Things to try

1. Drive at 1.5 m/s. Which servos keep up now?
2. Halve the aligning torque. How far can the micro servo turn the wheels then?
3. Run the standard servo on 4 NiMH cells instead of 5. How much slower is it, and does it matter?

## The code

The Python version, `servo_steering.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python servo_steering.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include servo_steering.cpp
- <b class="tab-title">Python</b>
  \include servo_steering.py

</div>
