\page bitsim_example_potential_field Planning with a potential field

\ref bitsim_example_grid_planning searched a map cut into cells and \ref bitsim_example_rrt grew a
tree through the free space. Both plan the whole path before the robot moves. A *potential field*
does no search at all. The goal pulls the robot, the obstacles push it away, and the robot rolls
downhill along the sum. The force at a point depends only on the goal and on the obstacles near
that point, so a robot can work it out as fast as it can sense. The catch is that the robot can
roll into a hollow that is not the goal. This example shows both sides, with
\ref bitsim::planning::PotentialField "PotentialField" over a
\ref bitsim::worlds::BoxWorld "BoxWorld".

![The robot rolling down the field, stuck in the cup, and walking out at random](potential_field_planning.gif)

The robot, a white circle, rolls down the field of an open room to the goal. It rolls into the cup
and stays there, until random walks (pink) take it out. It then crosses the warehouse, past two
local minima (white crosses). The red line at the end of each escape is the way the walks found,
with the loops cut out and the path shortened.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## The field

The potential at a point \f$q\f$ is the sum of an attractive part and a repulsive part. The
attractive part grows with the distance \f$d\f$ to the goal. It is quadratic near the goal and
conic beyond \f$d^*\f$:

\f[
U_{att}(q) = \begin{cases} \tfrac{1}{2}\zeta d^2 & d \le d^* \\
                           \zeta d^* d - \tfrac{1}{2}\zeta {d^*}^2 & d > d^* \end{cases}
\f]

Its force, \f$-\nabla U_{att}\f$, points at the goal. Near the goal its size is \f$\zeta d\f$, so
the pull fades as the robot arrives. Far away it is capped at \f$\zeta d^*\f$, so the robot does
not race at obstacles from across the room.

Every obstacle, and every outer wall, closer than its *influence distance* \f$\rho_0\f$ adds

\f[
U_{rep}(q) = \tfrac{1}{2}\eta \left(\frac{1}{\rho(q)} - \frac{1}{\rho_0}\right)^2,
\f]

where \f$\rho\f$ is the *clearance*, the distance from the robot's edge to the obstacle. This is
zero at \f$\rho_0\f$ and grows without bound as the robot touches the obstacle. Its force pushes
straight away from the nearest point of the obstacle. A box's nearest point is the robot's centre
clamped to the box, so the field is exact and cheap. The defaults are \f$\zeta = 1\f$,
\f$d^* = 2\f$ m and \f$\eta = 0.05\f$.

\ref bitsim::planning::PotentialField::plan "plan" moves the robot 2 cm at a time along the force
until it is within 5 cm of the goal. If the robot has moved less than 5 cm over 50 steps, it is
*stuck* in a local minimum. With `max_escapes` above zero, `plan()` then takes a random walk out of
the minimum, 40 steps of 10 cm, and rolls downhill again. This is the idea of the randomized
potential field planner of Barraquand and Latombe. Each time the robot falls back into a minimum it
has already been in, the next walk out of it is twice as long. A short walk is enough for a shallow
hollow, and the doubling gets the robot out of a wide one.

## Running the example

@code{.sh}
./potential_field
@endcode

## Output

@code

1. Rolling down the field of an open room
  reached in 358 steps of 2.00 cm

  |                                        |
  |                                        |
  |                                        |
  |                         ####           |
  |                         ####           |
  |                         ####           |
  |                         ####           |
  |                         ####           |
  |                         ####       G   |
  |          #####                   **    |
  |          #####                 ***     |
  |          #####         *********       |
  |          #####     *****               |
  |          #####    **                   |
  |                  **                    |
  |                  *                     |
  |               ****  ####               |
  |            ****     ####               |
  |          ***        ####               |
  |       ***           ####               |
  |    ****             ####               |
  |   S*                ####               |
  |                                        |
  |                                        |
  |                                        |

  path               7.16 m
  straight line      6.96 m
  A* on a 10 cm grid 7.68 m
  closest to a box   0.24 m

2. How far, and how hard, the obstacles push
  rho_0 [m]   eta   status          path [m]   closest [m]
       0.10  0.05   reached             6.97          0.09
       0.25  0.05   reached             7.04          0.19
       0.50  0.05   reached             7.16          0.24
       1.00  0.05   local minimum       7.28          0.27
       1.00  0.01   reached             7.06          0.17
       1.00  0.20   local minimum       7.55          0.35

3. A cup: a local minimum
  local minimum at (3.58, 2.50) after 200 steps, 3.72 m from the goal

  |                                        |
  |                                        |
  |                                        |
  |                                        |
  |                                        |
  |               #######                  |
  |               #######                  |
  |                    ##                  |
  |                    ##                  |
  |                    ##                  |
  |                    ##                  |
  |                    ##                  |
  |   S*************x  ##              G   |
  |                    ##                  |
  |                    ##                  |
  |                    ##                  |
  |                    ##                  |
  |                    ##                  |
  |               #######                  |
  |               #######                  |
  |                                        |
  |                                        |
  |                                        |
  |                                        |
  |                                        |

  the forces cancel at (3.564, 2.500), 0.186 m from the cup
                      x        y
  the goal's pull    2.000    0.000
  the cup's push    -2.000    0.000
  the sum            0.000    0.000

4. Walking out of the cup at random
  plain descent: local minimum at (3.58, 2.50), 3.72 m from the goal

  seed  escapes   steps   walked [m]   the way [m]
     1       10   43231      3970.02          7.98
     2        7    6738       512.96          7.79
     3       10   43321      3954.82          8.41
     4        5    2407       138.04          7.79
     5        8   12051      1018.02          8.02
  A* on a 10 cm grid: 8.19 m

Seed 4:

  |                                        |
  |                                        |
  |                                        |
  |                                        |
  |                                        |
  |               #######                  |
  |               #######                  |
  |               . .  ##                  |
  |              ....  ##                  |
  |              ..... ##                  |
  |               .... ##                  |
  |              ..... ##                  |
  |   S*............x. ##             *G   |
  |    **        ..... ##            **    |
  |     **............ ##          .**     |
  |      **........... ##         **       |
  |       .*.... ..... ##        **        |
  |        .**. ...... ##      **.         |
  |        . ** . #######     **           |
  |      .....**  #######   ***            |
  |      ...... **        ***              |
  |      ........** *******.               |
  |       ....   .***.....                 |
  |       ....                             |
  |                                        |

5. Across the warehouse
  plain descent: local minimum at (3.16, 4.43), 4.35 m from the goal

  seed  escapes   steps   walked [m]   the way [m]
     1        7    4634       285.88         11.54
     2        9    3462       158.64         12.32
     3       10    8808       572.56         11.47
     4       11    8941       587.22         11.40
     5       13   10406       684.82         12.44
  A* on a 10 cm grid: 10.76 m

Seed 2:

  |                 ##                     |
  |           ..... ##......x.             |
  |           ....x ##......x.###       G  |
  |      **********.##......x.###      **  |
  |     .*       .* ##........###     **   |
  |     **###  ...**##........###     *    |
  |     * ###  ... *   .......###    *.    |
  |     * ### ...  * .........###   **     |
  |     * ###  ....*****   ...###  **      |
  |     * ###    .      ******###  *       |
  |    ** ###       ##    ...*   ***       |
  |    *. ###       ##    ...* .**.        |
  |    *. ###       ##     ..***..         |
  |    *. ###       ##     ..**            |
  |    *. ###       ##                     |
  |   **. ###       ##      ########       |
  |   * . ###       ##      ########       |
  |   * . ###       ##      ########       |
  |   * . ###       ##                     |
  |   * . ###       ##                     |
  |  ** .           ##                     |
  |  *...           ##                     |
  |  S.             ##                     |
  |                 ##                     |
  |                 ##                     |
@endcode

Each character is 20 cm: `#` an obstacle, `*` the path, `.` where the random walks went, `x` a
local minimum.

![The potential of each world, dark low and yellow high, and the robot's path](potential_field.png)

The potential of each world, from low (dark) to high (yellow), and the robot's path in red. In the
open room the robot rolls straight to the goal. In the cup it stops at the white cross, where the
pull of the goal and the push of the cup cancel. Random walks (pink) get it out of the cup and
across the warehouse.

**1. An open room.** No box stands square across the way, so the robot rolls to the goal in 358
steps. Its path is 7.16 m, only 20 cm longer than the straight line. That is shorter than the
7.68 m of A*, which is tied to the grid and its 45° diagonals. Nothing was planned in advance: at
every step the robot used only the forces where it stood.

**2. How far, and how hard, the obstacles push.** A larger \f$\rho_0\f$ or \f$\eta\f$ keeps the
robot further from the boxes, 9 cm at \f$\rho_0 = 0.1\f$ m and 24 cm at 0.5 m, at the cost of a
slightly longer path. Make the push too wide or too strong, though, and the robot never arrives. At
\f$\rho_0 = 1\f$ m the goal, 55 cm from the right-hand wall, is within the wall's reach. As the
robot nears the goal the pull fades, and the wall's push does not, so the robot settles 9 cm short
of the goal, 15 cm at \f$\eta = 0.2\f$, where it needs to be within 5 cm. This is the problem of
a *goal unreachable with obstacles nearby*. Weaken the push, \f$\eta = 0.01\f$, and the robot
arrives again.

**3. A cup.** Here the goal is straight behind a cup that opens towards the start. The robot rolls
into the cup and stops 19 cm from its bottom. At that point the pull of the goal, 2.0 (the cap
\f$\zeta d^*\f$), and the push of the cup cancel exactly. Every way out of the cup leads uphill
first, so a robot that only ever rolls downhill can never leave. Grid search and RRT do not have
this problem, because they search the whole map.

**4. Walking out at random.** Every seed gets the robot out of the cup and to the goal, after 5 to
10 random walks. The walks cover a lot of ground: 138 m to 3970 m for a 7 m trip. The minimum is the
bottom of a basin that covers most of the left half of the room. A walk has to reach the edge of
that basin, past one of the cup's sides, before rolling downhill leads anywhere but back. That is
why the doubling matters. After the loops are cut out
(\ref bitsim::planning::PotentialField::remove_loops "remove_loops") and the rest is shortened along
straight free segments, as \ref bitsim::planning::RRT::shortcut "RRT::shortcut" does in
\ref bitsim_example_rrt, the way the walks found is 7.8 to 8.4 m. That is about as short as A*.
The random walks are a search, then, and they are only worth what they find.

**5. The warehouse.** Rolling downhill takes the robot up the first shelf and into the wall beside
the door: the door is below the robot, and the goal is to its right. The walks find the door, and
then a second trap behind the shelf at the top right, where the gap between the shelf and the wall
is exactly as wide as the robot. The shortened ways are 11.4 to 12.4 m, against 10.76 m for A*.
The influence distance here is 10 cm. The door is 80 cm wide, so the robot has 15 cm on each side,
and a wider push would close the door to it altogether.

## Things to try

1. Set \f$\rho_0\f$ to 0.2 m in the warehouse. Can the robot still get through the door?
2. Turn the cup around, so that it opens towards the goal. Is there still a local minimum?
3. Set `same_minimum` to 0, so that no minimum counts as one visited before, and every walk out of
   the cup is 40 steps long. How many escapes does the robot need now?
4. Move the goal of the room to 30 cm from the right-hand wall. Which \f$\rho_0\f$ still gets
   the robot there?

## The code

The Python version, `potential_field.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python potential_field.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include potential_field.cpp
- <b class="tab-title">Python</b>
  \include potential_field.py

</div>
