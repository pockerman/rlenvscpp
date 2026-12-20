\page bitsim_example_first_robot_app A first robot application

This example writes a robot's software as a robot application, `SquareApp`, and runs it on the
Chrono robot. The application drives a square using only what a real robot has: its sensors, its
wheel encoders and the time. A simulation observer compares where the robot thinks it is with
where it really is. Writing the software this way is what lets the same code run on a simulated
robot and on a real one, and later on a simulated software stack, with tasks that take time and
messages that arrive late.

## What you need

bitsim built with Chrono, `ENABLE_CHRONO=ON`, and, to see the run in a window, with Irrlicht,
`BITSIM_IRRLICHT=ON`. See \ref bitsim_install.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::RobotApp "RobotApp" | the robot's software | `SquareApp`, a `DiffDriveApp` |
| \ref bitsim::runtime::DiffDriveInterfaceBase "DiffDriveInterfaceBase" | the interface the software sees the robot through: its sensors, `set_velocity(v, omega)` and its odometry, the pose from the wheel encoders; never the true pose | implemented by \ref bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot "CHRONO_DiffDriveRobot", read from `robots/bitsim_diff_drive_robot.json` |
| \ref bitsim::runtime::SimulationClock "SimulationClock" | the time; waiting steps the simulation | steps the motors and the Chrono system by 5 ms |
| \ref bitsim::runtime::Runner "Runner" | runs the application | reads each sensor at its own rate, calls the application, then the observers |
| an observer | what only the simulation knows | logs and prints the true pose next to the odometry, and shows them in the window |

The runner calls the application's

- `setup()` once, where it finds its sensors by name;
- `on_sensors()` whenever sensors have been read, each at the rate of the robot file: the IMU at
  100 Hz, whose gyroscope it integrates into a heading of its own, and the front sonar at 20 Hz,
  whose reading stops the robot if something is closer than 0.25 m;
- `step()` every 20 ms, where it decides and commands. It drives a side holding its heading until
  the odometry says it has gone `side` metres, turns on the spot until the odometry says it has
  turned a quarter, and does that four times;
- `done()` after every tick, true once the fourth turn is over; then `teardown()`, which stops the
  robot.

The robot's sensors are simulated: each has a `SIMULATION` backend that models the device and
takes the truth from the robot's world, \ref bitsim::worlds::CHRONO_World "CHRONO_World", the
Chrono system the robot is in.

## How to run

```
./first_robot_app [--side <m>] [--csv <file>] [--render] [--record <dir>] [--trace]
```

- `--side` is the side of the square, 1 m by default.
- `--csv` is the file of the trajectory, `first_robot_app.csv` by default.
- `--render` shows the run in a window, in real time. Without it the run goes as fast as the
  computer can.
- `--record <dir>` also writes the window to `<dir>`, ten pictures a second of simulation.
- `--trace` prints a line for every tick of the runner.

### The window

![One square, at twice the speed it ran](first_robot_app.gif)

- The grey square is the square the application means to drive, on a grid of 25 cm squares.
- The yellow line is where the robot really goes. Only the simulation knows it.
- The magenta line is where the robot's odometry thinks it goes. This is all the application
  knows.
- The green line is the front sonar's beam, as far as its echo comes from. It turns red closer than
  0.25 m, where the application stops the robot.
- The bar at the bottom shows the time, what the application is doing, how far the odometry is from
  the truth, three headings (true, from the odometry, from the gyroscope) and the sonar's reading.

The panel in the top left corner shows what the runner and the application are doing at the
current tick:

![The panel at tick 1011, while the robot turns](first_robot_app_panel.png)

- **The tick and the clocks.** The tick count, the simulation time, the wall-clock time and the
  CPU time the run has taken. Their ratio says how fast the simulation runs against the wall clock.
  With the window it can fall behind real time: the clock waits for the wall clock but cannot
  make Chrono and the drawing faster.
- **Which sensors were read at this tick.** The IMU and the line sensor are read at every tick
  (100 Hz); the two sonars and the camera at every fifth (20 Hz).
- **The last `step()`.** Its number, when it ran, and how long it took on the wall clock.
- **What it decided from.** The odometry, and the front sonar's last reading with its age. The
  sonar is read at 20 Hz and `step()` runs at 50 Hz, so the reading a decision uses is 0, 10 or
  more milliseconds old.
- **What it commanded.** A speed and a rate of turn, a stop, or nothing new, which keeps the last
  command.
- **What it did not use.** The IMU, the line sensor, the rear sonar and the camera are read
  anyway, because the robot file lists them. The application integrates the gyroscope only to
  compare its heading with the odometry's.

The mouse moves the camera. Closing the window ends the run.

### The terminal

While the robot drives, two kinds of line come out:

```
A square of 1 m sides, driven by the odometry

[app]  t =  0.00 s  side 1 of 4: driving 0 deg
[app]  t =  0.00 s  side 1 of 4: driving 0 deg
[sim]  t =  1.00 s  tick  101  wall  1.13 s  truth ( 0.230,  0.000) m    0.0 deg   odometry ( 0.226, -0.000) m   -0.0 deg   off by   4 mm
[sim]  t =  2.00 s  tick  201  wall  2.26 s  truth ( 0.605,  0.000) m    0.0 deg   odometry ( 0.599,  0.000) m   -0.0 deg   off by   6 mm
[sim]  t =  3.00 s  tick  301  wall  3.37 s  truth ( 0.920,  0.001) m    0.0 deg   odometry ( 0.912, -0.000) m    0.0 deg   off by   8 mm
[app]  t =  3.32 s  the odometry says side 1 is done; turning to 90 deg
...
[sim]  t = 20.00 s  tick 2001  wall 23.58 s  truth (-0.056, -0.109) m  -66.0 deg   odometry (-0.012, -0.150) m  -64.0 deg   off by  61 mm
[app]  t = 20.90 s  the odometry says the turn is done; the square is done
```

- `[app]` lines come from the application, when it decides something: a side is done, a turn is
  done. It decides from the odometry only.
- `[sim]` lines come from the observer, once a second: the tick, the wall-clock time, where the
  robot really is and where its odometry thinks it is, and how far apart the two are.

With `--trace` the observer also prints every tick:

```
[tick]     1  t =  0.000 s  wall  0.000 s  cpu  0.003 s  read FrontCamera, FrontSonar, IMU, LineSensor, RearSonar  | step #1 took 2.0 us: v = 0.30 m/s, omega = 0.00 rad/s
[tick]     2  t =  0.010 s  wall  0.023 s  cpu  0.180 s  read IMU, LineSensor
[tick]     3  t =  0.020 s  wall  0.040 s  cpu  0.315 s  read IMU, LineSensor  | step #2 took 1.0 us: v = 0.30 m/s, omega = 0.00 rad/s
[tick]     4  t =  0.030 s  wall  0.054 s  cpu  0.393 s  read IMU, LineSensor
[tick]     5  t =  0.040 s  wall  0.065 s  cpu  0.404 s  read IMU, LineSensor  | step #3 took 1.0 us: v = 0.30 m/s, omega = 0.00 rad/s
[tick]     6  t =  0.050 s  wall  0.076 s  cpu  0.415 s  read FrontCamera, FrontSonar, IMU, LineSensor, RearSonar
...
```

Each line has the tick, the simulation, wall-clock and CPU times, the sensors read at the tick,
and, at every second tick, the `step()` that ran: how long it took and what it commanded. Deciding
takes about a microsecond. A step that prints an `[app]` line takes tens of microseconds, because
the printing is part of it. Almost all of the wall-clock time goes to the simulation: Chrono and
the simulated sensors. The times change from run to run and from computer to computer.

When the run ends, a summary follows:

```
The run
  ended by    the application
  time        20.9 s
  ticks       2091, of which 1046 called step(), every 0.02 s

Where the robot ended
  truth       x =  -0.0808 m, y =  -0.0971 m, yaw =  -1.8575 deg
  odometry    x =  -0.0377 m, y =  -0.1386 m, yaw =   0.1364 deg
  gyroscope   yaw =   0.6158 deg

The odometry is 59.9 mm from the truth, and its heading 1.99 deg off
The trajectory is in first_robot_app.csv
```

- **The run** ended when the application said it was done, after 20.9 s of simulation. The runner
  ticked every 10 ms, the shortest of the sensors' sampling periods and the control period, so it
  called `step()` at every second tick.
- **Where the robot ended**: `truth` is where Chrono has the robot, which the application never
  sees; `odometry` is where its wheel encoders say it is; `gyroscope` is the heading the application
  integrated from the IMU.
- **The odometry** ends 60 mm and 2 degrees from the truth after 4 m of driving. The wheels slip on
  the floor, most when the robot turns on the spot, and the encoders cannot tell. In the terminal
  the gap grows by a few millimetres a side, and jumps on the last side. In the window the yellow
  and magenta lines come apart there. The square the
  robot drove is the square the odometry believed it drove, and that drifts.
- **The gyroscope** ends 2.5 degrees from the truth: the robot file gives it a bias of
  0.003 rad/s about z and noise, and the application integrates its readings without correcting
  either. The odometry and the gyroscope err in different ways, which is why an estimator fuses them;
  see \ref bitsim_example_ekf_sensor_fusion.

`first_robot_app.csv` holds the true pose and the odometry every 50 ms, to plot the two squares.

## Summary

- A robot application sees the robot only through its interface, here `DiffDriveInterfaceBase`, and
  time only through what the runner gives it. That is what lets the same application run in a
  simulation and on a robot.
- The runner reads each sensor at its own rate and hands the readings to `on_sensors()`; the
  application decides and commands in `step()`, at its control rate.
- What only the simulation knows, such as the true pose, belongs in an observer, not in the
  application.
- Here the computer is ideal: the application takes no time, and its readings arrive the moment
  they are taken. The next examples of this section put applications on a simulated software stack.

## Next

\ref bitsim_example_task_scheduling leaves the robot aside and gives the computer a cost: tasks
whose jobs take time and share a core, and how their priorities decide when each one answers.
