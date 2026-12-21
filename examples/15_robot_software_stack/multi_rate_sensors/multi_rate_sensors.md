\page bitsim_example_multi_rate_sensors Sensors at different rates, feeding an estimator, on the robot

In \ref bitsim_example_messages_and_clocks the messages carried made-up values and nothing
listened to `/cmd_vel`. Here the robot is at both ends of the chain. Sensor tasks read the Chrono
robot's IMU and sonar and its wheel encoders, an estimator and a controller work out what to do,
and a motor driver applies each command to the wheels. The StackSimulation steps the robot
between the tasks' jobs, so a sensor measures the robot as it is when its job starts, and a
command moves the wheels only once it has crossed the stack.

The robot drives a square of 1 m sides, from the pose its estimator gives:

- `imu_driver` reads the IMU every 5 ms (200 Hz) and publishes on `/imu`;
- `odometry` reads the wheel encoders every 20 ms (50 Hz) and publishes on `/odom`;
- `sonar_driver` reads the front sonar every 100 ms (10 Hz) and publishes on `/sonar`;
- `estimator` integrates the gyroscope into a heading, by the stamps of the samples, and lays the
  distance the odometry says the robot drove along that heading; it publishes the pose on `/pose`;
- `controller`, every 20 ms, drives the square from the latest pose, stops if the sonar hears
  something closer than 0.25 m ahead, and publishes a command on `/cmd_vel`;
- `motor_driver`, released by each command, applies it to the wheels.

They are threads of one process on one core, `FIFO`, by rate: the motor driver at 95, then the IMU,
the odometry, the sonar, the estimator and the controller, from 90 down to 70. The example runs the
square twice: with the estimator released by each IMU sample, and with it every 20 ms, taking the
samples queued since its last job.

## What you need

bitsim built with Chrono, `ENABLE_CHRONO=ON`.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::PlantBase "PlantBase", `StackSimulation::set_plant()` | the robot and its world, stepped by the simulation in fixed steps: before the events of a time it is advanced to the last step at or before it | steps of 5 ms |
| \ref bitsim::runtime::CHRONO_DiffDrivePlant "CHRONO_DiffDrivePlant" | the Chrono robot in its system as a plant: a step steps its motors and the system | the robot of `robots/bitsim_diff_drive_robot.json` |
| \ref bitsim::runtime::SensorTask "SensorTask" | a sensor's driver: each job reads the sensor and publishes a \ref bitsim::sensors::SensorReading "SensorReading" | `imu_driver`, `sonar_driver` |
| \ref bitsim::runtime::DiffDriveOdometryTask "DiffDriveOdometryTask" | reads the wheel encoders and publishes the odometry's pose | `odometry` |
| \ref bitsim::runtime::DiffDriveCommandTask "DiffDriveCommandTask" | the motor driver: applies the newest \ref bitsim::control::DiffDriveVelocityCmd "DiffDriveVelocityCmd" to the robot | `motor_driver`, released by `/cmd_vel` |

The tasks reach the robot only through its interface, \ref bitsim::runtime::DiffDriveInterfaceBase
"DiffDriveInterfaceBase", so the same tasks could drive the robot on a board. The plant only moves
time on.

## How to run

```
./multi_rate_sensors
```

It takes about a minute: Chrono steps the robot every 5 ms, as in \ref bitsim_example_first_robot_app,
for two squares of about 21 s each. The output:

```
1. The estimator released by each IMU sample, at 200 Hz

t [ms]                2000      2001      2002      2003      2004      2005      2006      2007      
motor_driver (core0)  ........................................#.......................................
imu_driver (core0)    ##................................................##............................
odometry (core0)      --###...........................................................................
sonar_driver (core0)  -----#####......................................................................
estimator (core0)     ..--------##########................................##########..................
controller (core0)    --------------------####################........................................

The run: 20.90 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         robot           core0      1045  1045     0                 0.100   0.100   0.100         0.5
imu_driver           robot           core0      4181  4180     0                 0.200   0.200   0.200         4.0
odometry             robot           core0      1046  1045     0                 0.500   0.500   0.500         1.5
sonar_driver         robot           core0       210   209     0                 1.000   1.000   1.000         0.5
estimator            robot           core0      4180  4180     0                 1.000   1.100   1.800        20.0
controller           robot           core0      1046  1045     0                 3.500   3.600   4.000        10.0

core       load [%]  context switches
core0          36.5             11705

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/cmd_vel                   1045       1045     0        0                0.000           43.200  83.000
/imu                       4180       4180     0        0                0.000            0.300   1.000
/odom                      1045       1045     0        0                0.000            7.600  15.000
/sonar                      209        209     0        0                0.000           41.100  81.000
/pose                      4180       4180     0        0                0.000            1.600   2.000

How old the data behind each input was when it was used [ms]:
  estimator   /imu     mean   0.30   max   1.00
  estimator   /odom    mean   7.60   max  15.00
  controller  /pose    mean   1.60   max   2.00
  controller  /sonar   mean  41.10   max  81.00

The square was done at 20.88 s. Where the robot ended:
  truth      x =  -0.059 m   y =  -0.116 m   yaw =   -0.73 deg
  estimate   x =  -0.034 m   y =  -0.143 m   yaw =    1.32 deg
The estimate is 37.0 mm and 2.05 deg from the truth

2. The estimator every 20 ms, taking the samples queued since its last job

t [ms]                2000      2001      2002      2003      2004      2005      2006      2007      
motor_driver (core0)  ........................................#.......................................
imu_driver (core0)    ##................................................##............................
odometry (core0)      --###...........................................................................
sonar_driver (core0)  -----#####......................................................................
estimator (core0)     ----------##########............................................................
controller (core0)    --------------------####################........................................

The run: 20.90 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         robot           core0      1045  1045     0                 0.100   0.100   0.100         0.5
imu_driver           robot           core0      4181  4180     0                 0.200   0.200   0.200         4.0
odometry             robot           core0      1046  1045     0                 0.500   0.500   0.500         1.5
sonar_driver         robot           core0       210   209     0                 1.000   1.000   1.000         0.5
estimator            robot           core0      1046  1045     0                 1.500   1.600   2.000         5.0
controller           robot           core0      1046  1045     0                 3.500   3.600   4.000        10.0

core       load [%]  context switches
core0          21.5              5435

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/cmd_vel                   1045       1045     0        0                0.000           46.186  83.000
/imu                       4180       4180     0        0                0.000            8.098  16.000
/odom                      1045       1045     0        0                0.000            0.400   0.800
/sonar                      209        209     0        0                0.000           41.100  81.000
/pose                      1045       1045     0        0                0.000           16.586  17.000

How old the data behind each input was when it was used [ms]:
  estimator   /imu     mean   8.10   max  16.00
  estimator   /odom    mean   0.40   max   0.80
  controller  /pose    mean  16.59   max  17.00
  controller  /sonar   mean  41.10   max  81.00

The square was done at 20.88 s. Where the robot ended:
  truth      x =  -0.059 m   y =  -0.116 m   yaw =   -0.73 deg
  estimate   x =  -0.034 m   y =  -0.143 m   yaw =    0.47 deg
The estimate is 37.0 mm and 1.20 deg from the truth
```

Each run shows the chart of 2000 to 2008 ms, in columns of 0.1 ms, the summary, how old the data
behind each input was when it was used, and where the robot ended: really, and by its estimate.

- **1. The estimator released by each IMU sample.** At 2000 ms every periodic task is released at
  once, and they run by priority: the IMU driver, the odometry, the sonar, the estimator, which the
  IMU sample released, and the controller, which reads the pose at 2002 ms. At 2004 ms its command
  reaches the motor driver, which applies it within 0.1 ms. At 2005 ms the next IMU sample
  releases the estimator again. The estimator uses each sample 0.3 ms after it was taken on
  average, and the controller's pose is 1.6 ms old. The estimator runs 4180 times and takes 20 %
  of the core.
- **2. The estimator every 20 ms.** The estimator now runs once a period, just after the drivers,
  and takes the four IMU samples queued since its last job; it takes 5 % of the core instead of
  20 %. The ages say its pose is ten times older, 16.6 ms against 1.6 ms. But the robot drives
  exactly the same square, to the millimetre. The estimator still runs right before the controller
  and has every sample up to the one of the same period, so the controller reads the same pose as
  in run 1. A message's age is that of the oldest data behind it, and the batch of four samples
  starts 15 ms back. The age says how old the oldest data is, not whether newer data was left
  out. Had the estimator run out of phase with the controller, the pose would really be older.
- **The topics.** The age of `/cmd_vel` is that of the sonar reading the controller used, the
  oldest of its inputs: the sonar reads every 100 ms and the controller every 20 ms, so its reading
  is 1, 21, 41, 61 or 81 ms old, 41 on average. The odometry is 7.6 ms old on average in run 1,
  since the estimator reads it every 5 ms and it changes every 20 ms, and 0.4 ms in run 2, where
  they run in step.
- **The robot.** In both runs the square closes 13 cm from where it started, and the estimate
  ends 37 mm from the truth. The odometry measures the wheels, which slip in the turns, and the
  gyroscope drifts a little: the timing of the software is not what limits the estimate here. The
  estimated headings differ at the end, by 2.05 and 1.20 degrees from the truth, only because the
  robot is still turning at about 1 rad/s when the controller finds the last turn done. Run 1's
  estimator goes on integrating samples to 20.895 s; run 2's last job is at 20.88 s.

## Summary

- With a plant, the stack simulation steps the robot between the jobs of its tasks: sensor tasks
  read it as it is when their jobs start, and commands reach it only when the motor driver runs.
- Sensor tasks, the odometry and the motor driver reach the robot only through its interface, so
  the software above them sees only topics.
- Running the estimator less often cost nothing here, because it ran in phase with the controller.
  Data age, the age of the oldest data behind a message, is an upper bound: when it grows, check
  what the decision actually used.

## Next

Everything here ran in one process on one core. The next example splits the same stack into
processes and puts them on two cores, and shows the latency each crossing adds from the sensors to
the motors.
