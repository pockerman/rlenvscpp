\page bitsim_example_diff_drive_kinematics The kinematics of a differential drive

A differential drive robot has two wheels on one axle, each with its own motor; it drives by
turning them at the same speed and turns by turning them at different speeds. Its state in the
plane is where the centre of its axle is and which way it faces, \f$(x, y, \theta)\f$. Kinematics
is the geometry of its motion: how the speeds of its wheels make it drive and turn, and where that
takes it, with no masses, forces or torques. This example works both ways between the wheels and
the robot with \ref bitsim::dynamics::DiffDriveKinematics "DiffDriveKinematics", then drives it
straight and a quarter of a circle.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## From the wheels to the robot, and back

With wheels of radius \f$r\f$, a distance \f$l\f$ apart, turning at \f$\omega_r\f$ and
\f$\omega_l\f$, the rims move at \f$r\omega_r\f$ and \f$r\omega_l\f$. The centre of the axle moves
at their average, and the robot turns at their difference over the distance between them:

\f[
v = \frac{r (\omega_r + \omega_l)}{2}, \qquad \omega = \frac{r (\omega_r - \omega_l)}{l}
\f]

and the other way round, the wheel speeds for a speed and a rate of turn are

\f[
\omega_r = \frac{v + \omega l / 2}{r}, \qquad \omega_l = \frac{v - \omega l / 2}{r}
\f]

`from_wheel_speeds` and `to_wheel_speeds` work these out. Part 1 of the example tries four pairs
of wheel speeds: the same speed drives straight; different speeds turn on a circle of radius
\f$v / \omega\f$; one wheel stopped pivots about it, on a circle of radius \f$l / 2\f$; and
opposite speeds turn on the spot, with \f$v = 0\f$. Part 2 asks for 0.5 m/s turning at 45 deg/s
and gets the wheel speeds, and back.

## Driving

The robot cannot move sideways: its velocity is always along its heading,
\f$\dot x = v\cos\theta\f$ and \f$\dot y = v\sin\theta\f$. With a constant \f$v\f$ and
\f$\omega\f$ it drives a circle of radius \f$v / \omega\f$ about a point a distance \f$v/\omega\f$
to its left, the instantaneous centre of rotation, which stays put while it turns; part 4 checks
that. Over a step of \f$\Delta t\f$ the robot drives an arc of length \f$d = v \Delta t\f$ that
turns it by \f$\phi = \omega \Delta t\f$:

\f[
x' = x + \frac{d}{\phi} (\sin\theta' - \sin\theta), \qquad
y' = y - \frac{d}{\phi} (\cos\theta' - \cos\theta), \qquad
\theta' = \theta + \phi
\f]

and with no turn, \f$\phi = 0\f$, it moves by \f$d\f$ along its heading. Because each step is an
arc, not a straight line, the result does not depend on the length of the step.

The input of a step is a `DiffDriveInput` with `v` [m/s], `w` [rad/s] and `errors`: two numbers
added to the distance and to the turn of each step, to model what the wheels do wrong.
`step(input, dt)` moves the robot by one step of \f$\Delta t\f$. Each step also works out the
Jacobians of the model, which the extended Kalman filter of
\ref bitsim_example_extended_kalman_filter needs; here they are not used.

\ref bitsim::estimation::DiffDriveOdometry "DiffDriveOdometry" in \ref bitsim_example_wheel_odometry
works the other way round: it works out the motion from how far the wheels turned.

## Running the example

@code{.sh}
./diff_drive_kinematics
@endcode

## Output

@code
1. From the wheels to the robot
  wheels 5 cm in radius, 30 cm apart
                   right   left        v        w    radius
                        [rad/s]    [m/s]  [rad/s]       [m]
  straight          10.0   10.0    0.500    0.000      none
  a wide left       12.0    8.0    0.500    0.667     0.750
  about the left    10.0    0.0    0.250    1.667     0.150
  on the spot        5.0   -5.0    0.000    1.667     0.000

2. From the robot to the wheels
  v [m/s]                    0.500
  w [deg/s]                  45.000
  right wheel [rad/s]        12.356
  left wheel [rad/s]         7.644
  and back: error in v       0.0e+00
  and back: error in w       1.1e-16

3. Straight ahead
  start: x = 0.000 m, y = 0.000 m, theta = 0.0 deg
  after 2 s at 0.5 m/s: x = 1.000 m, y = 0.000 m, theta = 0.0 deg

4. A quarter of a circle to the left
  centre of rotation at 0 s: (1.000, 0.637)
  centre of rotation at 1 s: (1.000, 0.637)
  centre of rotation at 2 s: (1.000, 0.637)
  after 2 s at 45 deg/s: x = 1.637 m, y = 0.637 m, theta = 90.0 deg
  radius v / w [m]           0.637
  a quarter circle from (1, 0) facing x ends at (1.637, 0.637) facing y
@endcode

## Things to try

1. Make the step 0.5 s and 1 s. Does the end of the quarter circle move?
2. Turn to the right, with a negative \f$\omega\f$, for 8 s. Where does the robot end up, and what
   is its heading? Where is the centre of rotation now?
3. Which wheel speeds turn the robot on the spot at 90 deg/s? Check with `from_wheel_speeds`.
4. Add an error of 0.01 m to the distance of every step. How far off is the robot after a full
   circle?

## The code

The Python version, `diff_drive_kinematics.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python diff_drive_kinematics.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include diff_drive_kinematics.cpp
- <b class="tab-title">Python</b>
  \include diff_drive_kinematics.py

</div>
