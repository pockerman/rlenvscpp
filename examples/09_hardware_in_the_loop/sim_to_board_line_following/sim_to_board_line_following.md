\page bitsim_example_sim_to_board_line_following The same code in the simulation and on the board

In \ref bitsim_example_pi_camera_line_following a camera on a Raspberry Pi guided a simulated robot,
and in \ref bitsim_example_real_dc_motors real motors moved one. In both, the controller ran on the
laptop, inside the simulation's loop. Here the controller leaves the simulation: the same line
follower, compiled from the same source, drives a simulated robot around a track and then runs on
the Pi on the robot, with the Pi camera and the real motors.

| Run | The robot | Time |
| --- | --------- | ---- |
| `./sim_to_board_line_following` | a `CHRONO_DiffDriveRobot` that follows a line drawn on the floor | a `SimulationClock`: waiting steps Chrono |
| `./sim_to_board_line_following --board` | a `BoardDiffDriveRobot`: motors on an Arduino over MQTT, the Pi camera's stream | a `RealTimeClock`: waiting sleeps |

## Why the controller usually cannot leave the simulation

Look at the loop of \ref bitsim_example_pi_camera_line_following. It steps Chrono, decides when the
camera is due, runs the controller, measures how far the robot is from the line, draws the window,
and sleeps to keep pace with the wall clock, all in one `while`. The controller is woven into it, and
the line follower of \ref bitsim_example_line_following_infrared_sonar even steers with where Chrono
says the robot is, which no real robot knows. To run such a controller on the robot, you rewrite it.

## The runtime

`bitsim::runtime` separates the controller from where it runs:

| Piece | What it does |
| ----- | ------------ |
| \ref bitsim::runtime::DiffDriveInterfaceBase "DiffDriveInterfaceBase" | what the controller sees of the robot: its sensors, `set_velocity(v, omega)`, and its odometry from the wheel encoders |
| \ref bitsim::runtime::RobotApp "RobotApp" | the controller: `setup()`, `on_sensors()` whenever sensors were read, `step()` at its control rate, `done()` |
| \ref bitsim::runtime::Clock "Clock" | time: `now()` and `wait_until(t)` |
| \ref bitsim::runtime::Runner "Runner" | the loop, the same everywhere: sync the robot, read the sensors that are due, call the application, call the observers, wait for the next tick |

In the simulation, the robot is a `CHRONO_DiffDriveRobot`, which implements `DiffDriveInterfaceBase`, and the clock is
a `SimulationClock`, whose `wait_until` steps the motors and Chrono until the time comes. On the board
the robot is a `BoardDiffDriveRobot`, built without Chrono from a robot file whose backends are real,
and the clock is a `RealTimeClock`, whose `wait_until` sleeps. The application cannot tell the
difference, because it only ever sees a `DiffDriveInterfaceBase` and the times the runner gives it.

What only the simulation knows, such as where the robot really is, goes in an **observer**: a
function the runner calls after every tick, which sees the robot but is not part of the application.
Here the simulation's observer measures how far the robot is from the line and counts the lap; the
board's prints the odometry and stops the robot on Ctrl+C.

\f[
\underbrace{\text{camera}}_{\text{simulated or Pi}} \xrightarrow{\text{on\_sensors}}
\text{LineFollowerApp} \xrightarrow{\text{step}} (v, \omega)
\xrightarrow{\text{set\_velocity}} \underbrace{\text{motors}}_{\text{Chrono or Arduino}}
\f]

## The application

`LineFollowerApp`, in `line_follower_app.h`, is the whole controller. Its camera is the robot's
`FrontCamera`, a \ref bitsim::sensors::DownwardCamera "DownwardCamera", which it finds by name in
`setup()`. Whenever the runner has read the camera, `on_sensors()` finds the middle of the dark
pixels of the image, which `DownwardCamera::to_robot` turns into a point `forward` metres ahead of
the axle and `left` metres to its left. `step()` steers along the arc to that point, the pure pursuit
law

\f[
\kappa = \frac{2\,\ell}{f^2 + \ell^2}, \qquad v = v_{cruise} \max\left(1 - \frac{|\ell|}{w/2},\ r_{min}\right),
\qquad \omega = v\,\kappa
\f]

with \f$w\f$ the width of floor the camera sees, slowing down when the line is far to a side. With no
line it turns on the spot towards where it saw the line last, and after 5 s it gives up, which ends
the run.

The camera is the same class in both places. In the simulation it renders the part of the drawn floor
it sees from where the robot is. On the board it has a camera backend, `set_backend()`, and each read
takes the latest frame of the backend, resized to the camera's image size: the Pi camera's picture
must show the rectangle of floor that the camera's `offset`, `view_length` and `view_width` describe.

## In the simulation

```
./sim_to_board_line_following [--real-time] [--time-limit s]
```

The track is a stadium, two straights of 2 m joined by half circles of radius 0.8 m, drawn as a
2.5 cm dark line. The robot, the one of `robots/bitsim_diff_drive_robot.json`, starts on the bottom
straight and drives one lap counterclockwise. The simulation runs as fast as it can, or in real time
with `--real-time`.

```
   t [s]   odometry x [m]   y [m]   yaw [deg]   line left [m]   v [m/s]   omega [rad/s]   off line [m]
    0.00            0.000   0.000         0.0          -0.002     0.247          -0.010         0.000
    5.00            1.244  -0.002         0.3          0.0107     0.237           0.041         0.002
   10.00            2.056   0.246        43.9          0.0843     0.145           0.183         0.014
  ...
   49.00           -0.112  -0.011         1.2          0.0008     0.249           0.004         0.011

The robot went once around the track in 49.410 s of simulation
  989 steps of the application, 989 camera images, 0 without the line
  off the line: mean 0.008 m, max 0.019 m
  the odometry is 0.003 m from where the robot really is
```

The odometry columns are what the application knows: where the encoders say the robot is, from where
it started. The last column, how far the robot really is from the line, only the observer knows.

## On the board

On the robot:

- a Raspberry Pi, with a camera module looking straight down at the floor ahead of the robot;
- the Arduino of \ref bitsim_example_real_dc_motors, running its sketch, with the two wheel motors and
  their encoders;
- an MQTT broker the Pi and the Arduino both reach, such as Mosquitto on the Pi;
- the camera server of \ref bitsim_example_pi_camera_line_following on the Pi,
  `python camera_server.py`, which streams the camera at `/odysseus/camera`.

Build _bitsim_ on the Pi without Chrono, which the board does not need:

```
cmake .. -DENABLE_CHRONO=OFF -DENABLE_MQTT=ON -DENABLE_OPENCV=ON -DENABLE_EXAMPLES=ON
cmake --build . --target sim_to_board_line_following --parallel 4
```

Then put the measurements of your robot in `board_robot.json`, next to the executable: the wheel
radius and axle length, and where the camera looks. It is the same robot file as the simulation's,
with real backends: `"MQTT"` for the motors, and `"MJPEG_HTTP"` with the stream's `url` for the camera.
A device with the backend `SIMULATION` is an error on the board. Place the robot on a dark line and
run

```
./sim_to_board_line_following --board [--broker tcp://localhost:1883] [--camera-url url]
```

The robot is `odysseus` in the `mqtt` section of the file, so the Arduino talks on
`odysseus/motors/command` and `odysseus/motors/state`, as in \ref bitsim_example_real_dc_motors.
It waits until the Arduino reports on both motors and the camera sends frames, then runs the line
follower until it loses the line for 5 s, the time limit passes, or you press Ctrl+C. When the board
or the camera goes quiet, it stops the robot. At the end it prints how many ticks were late: a Pi that
keeps up has none.

### Without the robot

Everything but the hardware can run on one computer, with Mosquitto, the fake board of
\ref bitsim_example_real_dc_motors, and the camera server's synthetic camera:

```
python camera_server.py --synthetic --port 8010
./real_dc_motors --fake-board
./sim_to_board_line_following --board --camera-url http://localhost:8010/odysseus/camera --time-limit 6
```

The synthetic camera shows a fixed square, so the robot sees the same line wherever its wheels take
it, but every piece of the board's path runs: the stream, the camera backend, the MQTT motors, the
odometry from the board's reports and the real-time clock.

## What to try

- Lower the control period in `LineFollowerApp::Settings` and see how the runner's tick follows it.
- Add the sonars to `board_robot.json` with the backend `"MQTT"` and stop the robot in front of an
  obstacle: the application reads them by name, in both places. The board publishes each one's
  readings on `odysseus/<its key>/data`, with the robot's name from the file's `mqtt` section; see
  \ref bitsim_mqtt.
- Write an application of your own as a `DiffDriveApp`, test it in the simulation with an observer
  that checks what matters, and run it on the board unchanged.
