\page bitsim_example_processes_and_messages The software stack in processes, on one core and on two

In \ref bitsim_example_multi_rate_sensors the whole stack ran in one process on one core, and a
message reached its subscriber at the moment it was published. On a robot the stack is split into
processes: the drivers in one, so a crash in the estimator does not stop the motors; the
estimation and the control in others, which may run on another core. Each message then takes the
time its crossing takes: a copy within a process, a context switch to another process on the
same core, a transfer between cores. This example runs the stack of
\ref bitsim_example_multi_rate_sensors, the estimator released by each IMU sample, three ways:

1. one process, `robot`, on `core0`;
2. three processes on `core0`: `drivers` (the motor driver, the IMU, the odometry and the sonar),
   `estimation` (the estimator) and `control` (the controller);
3. the same three processes, `drivers` on `core0`, `estimation` and `control` on `core1`.

The tasks keep their priorities, `FIFO` from 95 down to 70, in every run. Every topic takes 20 µs
within a process, 0.1 ms between processes on one core and 0.5 ms between cores, as in
\ref bitsim_example_messages_and_clocks. It needs bitsim built with Chrono, `ENABLE_CHRONO=ON`.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::ProcessConfig "ProcessConfig" for the robot's stack | the processes the tasks of a robot run in, each pinned to a core | `drivers`, `estimation`, `control` |
| \ref bitsim::runtime::TopicConfig "TopicConfig" on the robot's topics | the time a message takes, by where its publisher and its subscriber are | `/imu`, `/odom`, `/sonar`, `/pose`, `/cmd_vel` |
| \ref bitsim::runtime::StackReport "StackReport" `trace` | every event of the run, in order: here the time from each controller release to the motor driver's job that applied its command | "From the controller's release to the wheels" |

## How to run

```
./processes_and_messages
./processes_and_messages --config my_runs.json
```

Every parameter is in `processes_and_messages.json`, which the build copies next to the
executable: the robot file, the plant step, the chart's window, the topics' latencies and depth,
each task's period, priority and execution time, the square and the controller's gains, and the
runs. Change it, or give another file with `--config`, and run again without compiling. An
execution time is any model \ref bitsim::runtime::ExecutionTimeBase "ExecutionTimeBase" builds
from JSON: `{"constant": 0.001}`, `{"uniform": [0.0008, 0.0012]}`, ...

It takes a little over a minute: three squares of about 21 s, with Chrono stepping the robot
every 5 ms. The output:

```
1. One process on core0

t [ms]                2000      2001      2002      2003      2004      2005      2006      2007      
motor_driver (core0)  ........................................#.......................................
imu_driver (core0)    ##................................................##............................
odometry (core0)      --###...........................................................................
sonar_driver (core0)  -----#####......................................................................
estimator (core0)     ..--------##########................................##########..................
controller (core0)    --------------------####################........................................

The run: 20.90 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         robot           core0      1044  1044     0                 0.100   0.100   0.100         0.5
imu_driver           robot           core0      4181  4180     0                 0.200   0.200   0.200         4.0
odometry             robot           core0      1046  1045     0                 0.500   0.500   0.500         1.5
sonar_driver         robot           core0       210   209     0                 1.000   1.000   1.000         0.5
estimator            robot           core0      4180  4180     0                 1.000   1.095   1.780        20.0
controller           robot           core0      1046  1045     0                 3.500   3.600   4.000        10.0

core       load [%]  context switches
core0          36.5             11704
core1           0.0                 0

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                       4180       4180     0        0                0.020            0.315   1.000
/odom                      1045       1045     0        0                0.020           11.615  20.300
/sonar                      209        209     0        0                0.020           41.062  81.000
/pose                      4180       4180     0        0                0.020           21.400  21.800
/cmd_vel                   1044       1044     0        0                0.020           47.186  83.020

What each crossing took [ms]:
  /imu      within the process                            0.02
  /odom     within the process                            0.02
  /sonar    within the process                            0.02
  /pose     within the process                            0.02
  /cmd_vel  within the process                            0.02

How old the data behind each input was when it was used [ms]:
  estimator     /imu     mean   0.32   max   1.00
  estimator     /odom    mean  11.61   max  20.30
  controller    /pose    mean  21.40   max  21.80
  controller    /sonar   mean  41.06   max  81.00
  motor_driver  /cmd_vel mean  47.19   max  83.02

From the controller's release to the wheels [ms]: mean 3.72   max 4.12

The square was done at 20.86 s. Where the robot ended:
  truth      x =  -0.032 m   y =   0.066 m   yaw =   -0.68 deg
  estimate   x =  -0.000 m   y =   0.030 m   yaw =    2.73 deg
The estimate is 47.9 mm and 3.41 deg from the truth

2. Three processes on core0: the drivers, the estimation and the control

t [ms]                2000      2001      2002      2003      2004      2005      2006      2007      
motor_driver (core0)  .........................................#......................................
imu_driver (core0)    ##................................................##............................
odometry (core0)      --###...........................................................................
sonar_driver (core0)  -----#####......................................................................
estimator (core0)     ...-------##########.................................##########.................
controller (core0)    --------------------####################........................................

The run: 21.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         drivers         core0      1049  1049     0                 0.100   0.100   0.100         0.5
imu_driver           drivers         core0      4201  4200     0                 0.200   0.200   0.200         4.0
odometry             drivers         core0      1051  1050     0                 0.500   0.500   0.500         1.5
sonar_driver         drivers         core0       211   210     0                 1.000   1.000   1.000         0.5
estimator            estimation      core0      4200  4200     0                 1.000   1.075   1.700        20.0
controller           control         core0      1051  1050     0                 3.500   3.600   4.000        10.0

core       load [%]  context switches
core0          36.5             11760
core1           0.0                 0

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                       4200       4200     0        0                0.100            0.375   1.000
/odom                      1050       1050     0        0                0.100           11.675  20.300
/sonar                      210        210     0        0                0.100           41.062  81.000
/pose                      4200       4200     0        0                0.100           21.400  21.800
/cmd_vel                   1049       1049     0        0                0.100           47.267  83.100

What each crossing took [ms]:
  /imu      drivers -> estimation, same core              0.10
  /odom     drivers -> estimation, same core              0.10
  /sonar    drivers -> control, same core                 0.10
  /pose     estimation -> control, same core              0.10
  /cmd_vel  control -> drivers, same core                 0.10

How old the data behind each input was when it was used [ms]:
  estimator     /imu     mean   0.37   max   1.00
  estimator     /odom    mean  11.67   max  20.30
  controller    /pose    mean  21.40   max  21.80
  controller    /sonar   mean  41.06   max  81.00
  motor_driver  /cmd_vel mean  47.27   max  83.10

From the controller's release to the wheels [ms]: mean 3.80   max 4.20

The square was done at 20.96 s. Where the robot ended:
  truth      x =  -0.072 m   y =  -0.112 m   yaw =    0.12 deg
  estimate   x =  -0.047 m   y =  -0.141 m   yaw =    2.19 deg
The estimate is 38.6 mm and 2.07 deg from the truth

3. The drivers on core0, the estimation and the control on core1

t [ms]                2000      2001      2002      2003      2004      2005      2006      2007      
motor_driver (core0)  ...................................#............................................
imu_driver (core0)    ##................................................##............................
odometry (core0)      --###...........................................................................
sonar_driver (core0)  -----#####......................................................................
estimator (core1)     .......##########........................................##########.............
controller (core1)    #######----------#############..................................................

The run: 21.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         drivers         core0      1049  1049     0                 0.100   0.100   0.100         0.5
imu_driver           drivers         core0      4201  4200     0                 0.200   0.200   0.200         4.0
odometry             drivers         core0      1051  1050     0                 0.500   0.500   0.500         1.5
sonar_driver         drivers         core0       211   210     0                 1.000   1.000   1.000         0.5
estimator            estimation      core1      4200  4200     0                 1.000   1.000   1.000        20.0
controller           control         core1      1051  1050     0                 3.000   3.000   3.000        10.0

core       load [%]  context switches
core0           6.5              3360
core1          30.0              4201

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                       4200       4200     0        0                0.500            0.700   0.700
/odom                      1050       1050     0        0                0.500           12.998  20.500
/sonar                      210        210     0        0                0.500           59.443  99.500
/pose                      4200       4200     0        0                0.100           19.800  19.800
/cmd_vel                   1049       1049     0        0                0.500           62.946 103.000

What each crossing took [ms]:
  /imu      drivers -> estimation, core0 -> core1         0.50
  /odom     drivers -> estimation, core0 -> core1         0.50
  /sonar    drivers -> control, core0 -> core1            0.50
  /pose     estimation -> control, same core              0.10
  /cmd_vel  control -> drivers, core1 -> core0            0.50

How old the data behind each input was when it was used [ms]:
  estimator     /imu     mean   0.70   max   0.70
  estimator     /odom    mean  13.00   max  20.50
  controller    /pose    mean  19.80   max  19.80
  controller    /sonar   mean  59.44   max  99.50
  motor_driver  /cmd_vel mean  62.95   max 103.00

From the controller's release to the wheels [ms]: mean 3.60   max 3.60

The square was done at 20.96 s. Where the robot ended:
  truth      x =  -0.072 m   y =  -0.112 m   yaw =    0.12 deg
  estimate   x =  -0.047 m   y =  -0.141 m   yaw =    2.19 deg
The estimate is 38.7 mm and 2.07 deg from the truth
```

Each run shows the chart of 2000 to 2008 ms, in columns of 0.1 ms, the summary, what each
crossing took, how old the data behind each input was when it was used, the time from the
controller's release to the wheels, and where the robot ended.

- **1. One process.** The 20 µs a message takes within the process is enough to change what the
  controller reads. The estimator finishes at 2002.0 ms and the controller starts at once, but the
  new pose arrives 20 µs later: the controller uses the pose of the estimator's job before, 5 ms
  earlier. In \ref bitsim_example_multi_rate_sensors, where messages took no time, it used the new
  one. The pose's age is that of the oldest data behind it, the odometry, so it shows as 21.4 ms
  against 1.6 ms there. A command reaches the wheels 3.7 ms after the controller is released: it
  waits for the drivers and the estimator, computes for 2 ms, and the motor driver applies it.
- **2. Three processes on one core.** Each crossing now takes 0.1 ms. Everything runs as in run 1,
  0.1 ms later at each crossing: the motor driver at 2004.1 ms instead of 2004.0 ms, 3.8 ms from
  the controller's release to the wheels. The core does the same work, with the same number of
  context switches: in the simulation a switch to another process costs the core nothing, only
  the message's 0.1 ms.
- **3. Two cores.** Each crossing between the cores takes 0.5 ms, five times longer, yet a command
  reaches the wheels sooner, 3.6 ms after the controller's release. The controller no longer waits
  for the drivers: it starts at 2000.0 ms on `core1`, the estimator preempts it when the IMU sample
  arrives at 2000.7 ms, and its command leaves at 2003.0 ms and arrives at 2003.5 ms. Starting at
  once has a cost too: when the sonar and the controller are released together, every 100 ms, the
  controller starts before the new reading arrives and uses the one before. The sonar's age goes
  from 41 to 59 ms on average, and from 81 to 99.5 ms at most. `core0` now carries 6.5 % of load
  and `core1` 30 %.
- **The robot.** Runs 2 and 3 drive the same square to the millimetre, and their estimates end
  38.6 and 38.7 mm and 2.07 degrees from the truth. The controller uses the same IMU samples in
  both. The sonar never hears anything closer than 0.25 m, so its older readings in run 3 change
  nothing. And a command acts from the plant step it arrives in: the steps are 5 ms, and the
  commands arrive within the same steps in both runs. Placement changed when each message arrived
  by tenths of a millisecond, too little to move a command into another step.
- **Run 1 ends elsewhere, 18 cm away, and that is not the stack.** The commands of run 1 arrive in
  the same steps too, yet its square ends at (-0.032, 0.066) m, done 0.1 s sooner. The cause is
  Chrono, issue #418: a Chrono step reads memory it never wrote, so a simulation's result depends
  on what the program allocated before. The first step whose result differs moves the robot by
  1e-8 m, and 21 s of closed-loop driving grow that into centimetres. Run 1 differed from runs 2
  and 3 only once this example read its parameters from a file, which changed nothing but its
  allocations. Until #418 is fixed, read the robot's end pose as one sample, and compare runs by
  the stack's numbers: the latencies, the ages and the time to the wheels.

## Summary

- Splitting a stack into processes and cores adds a latency at each crossing, which a
  \ref bitsim::runtime::TopicConfig "TopicConfig" gives by where the two ends are.
- A latency matters most when it changes what a task reads: a message that arrives just after its
  subscriber starts waits a whole period, however small the latency.
- A second core can make a chain faster despite slower crossings, because tasks stop waiting for
  each other; and it can make inputs older, because a task no longer waits for the data it reads.

## Next

The cores here were lightly loaded. The next example loads them until the tasks no longer fit,
and shows which deadlines are missed first and what that does to the robot.
