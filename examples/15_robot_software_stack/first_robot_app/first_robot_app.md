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
./first_robot_app [--side <m>] [--csv <file>] [--render] [--record <dir>]
```

- `--side` is the side of the square, 1 m by default.
- `--csv` is the file of the trajectory, `first_robot_app.csv` by default.
- `--render` shows the run in a window, in real time. Without it the run goes as fast as the
  computer can.
- `--record <dir>` also writes the window to `<dir>`, ten pictures a second of simulation.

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

The mouse moves the camera. Closing the window ends the run.

### The terminal

While the robot drives, two kinds of line come out:

```
A square of 1 m sides, driven by the odometry

[app]  t =  0.00 s  side 1 of 4: driving 0 deg
[sim]  t =  1.00 s  truth ( 0.230,  0.000) m    0.0 deg   odometry ( 0.226, -0.000) m   -0.0 deg   off by   4 mm
[sim]  t =  2.00 s  truth ( 0.605,  0.000) m    0.0 deg   odometry ( 0.599,  0.000) m   -0.0 deg   off by   6 mm
[sim]  t =  3.00 s  truth ( 0.920,  0.001) m    0.0 deg   odometry ( 0.912, -0.000) m    0.0 deg   off by   8 mm
[app]  t =  3.32 s  the odometry says side 1 is done; turning to 90 deg
...
[sim]  t = 20.00 s  truth (-0.056, -0.109) m  -66.0 deg   odometry (-0.012, -0.150) m  -64.0 deg   off by  61 mm
[app]  t = 20.90 s  the odometry says the turn is done; the square is done
```

- `[app]` lines come from the application, when it decides something: a side is done, a turn is
  done. It decides from the odometry only.
- `[sim]` lines come from the observer, once a second: where the robot really is and where its
  odometry thinks it is, and how far apart the two are.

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
