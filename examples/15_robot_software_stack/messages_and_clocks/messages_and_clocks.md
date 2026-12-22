\page bitsim_example_messages_and_clocks Messages between tasks, and the clocks that stamp them

In \ref bitsim_example_processes_and_policies each job computed for a while and finished; no task
used anything another task produced. On a robot the tasks pass data along a chain: a driver
publishes each IMU sample, an estimator runs on each sample and publishes a pose, and a controller
and a planner read the latest pose. Each message takes time to arrive and waits in a queue until
its subscriber reads it. It also carries a stamp from its publisher's clock, and each process
has a clock of its own, which may not agree with the others. No robot is simulated yet, only its
software: the example follows the data from the IMU to the controller and measures how old it is
when it is used.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::TaskContextBase "TaskContextBase" `subscribe()`, `advertise()` | a task's topics, set up in its `setup()` | `/imu`, `/pose`, `/cmd_vel` |
| `take()`, `latest()`, `publish()` | a job reads every queued message, or only the newest, when it starts; what it publishes leaves when it finishes | the estimator takes every sample; the controller and the planner the latest pose |
| \ref bitsim::runtime::Message "Message" | a value with its **stamp**, the publisher's clock when its job ran, and its **origin**, the true time of the sensor data behind it | the library's own: \ref bitsim::sensors::IMUMessage "IMUMessage", \ref bitsim::geometry::Pose "Pose", \ref bitsim::control::cmds::DiffDriveVelocityCmd "DiffDriveVelocityCmd" |
| \ref bitsim::runtime::TopicConfig "TopicConfig" | a topic's queue depth, the time a message takes within a process, between processes on a core and between cores, and its losses | 20 µs, 0.1 ms and 0.5 ms, queues of 10 |
| \ref bitsim::runtime::StackSimulation "StackSimulation" `add_cores()` | several cores by name; the `add_` methods return the simulation, so calls chain | `core0`, `core1` |
| `TaskConfig::triggers` | a task released by messages instead of a clock | the estimator, by `/imu` |
| \ref bitsim::runtime::ClockConfig "ClockConfig" | a process's clock: an offset, a drift and a read jitter | the drivers' clock, in run 3 |
| `TaskStats::input_ages`, \ref bitsim::runtime::TopicStats "TopicStats" | how old the data behind each input was when it was used, by task and topic; what went through each topic | the tables below |

The tasks: an IMU driver every 5 ms that computes for 0.5 ms and publishes on `/imu`; an
estimator, released by each sample, 1 ms, which publishes on `/pose`; a controller every 10 ms,
2 ms, which reads the latest pose and publishes on `/cmd_vel`; and a planner every 100 ms, 30 ms,
which reads the latest pose too. The driver, the estimator and the controller are real-time
threads, `FIFO` at 90, 85 and 80; the planner is `NORMAL`. Nothing subscribes to `/cmd_vel` yet:
the robot comes in the next example.

## How to run

```
./messages_and_clocks
```

The output:

```
1. One process on core0, its threads FIFO by rate; the planner NORMAL on core1

t [ms]              200       205       210       215       220       225       230       235       240       245       
imu_driver (core0)  #.........#.........#.........#.........#.........#.........#.........#.........#.........#.........
estimator (core0)   .##........##........##........##........##........##........##........##........##........##.......
controller (core0)  ---####.............---####.............---####.............---####.............---####.............
planner (core1)     ############################################################........................................

The run: 1.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
imu_driver           robot           core0       201   200     0                 0.500   0.500   0.500        10.0
estimator            robot           core0       200   200     0                 1.000   1.000   1.000        20.0
controller           robot           core0       101   100     0                 3.500   3.500   3.500        20.0
planner              navigation      core1        11    10     0                30.000  30.000  30.000        30.0

core       load [%]  context switches
core0          50.0               601
core1          30.0                 1

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                        200        200     0        0                0.020            0.520   0.520
/pose                       200        400     0      109                0.500            5.454   5.500
/cmd_vel                     99          0     0        0                0.000            0.000   0.000

How old the IMU data behind each input was when it was used [ms]:
  estimator   /imu    mean  0.520   max  0.520   believed, by its clock  0.520
  controller  /pose   mean  5.500   max  5.500
  planner     /pose   mean  5.000   max  5.000

2. A process each: the drivers and the controller on core0, the estimator and the planner on core1

t [ms]              200       205       210       215       220       225       230       235       240       245       
imu_driver (core0)  #.........#.........#.........#.........#.........#.........#.........#.........#.........#.........
estimator (core1)   ..##........##........##........##........##........##........##........##........##........##......
controller (core0)  -####...............-####...............-####...............-####...............-####...............
planner (core1)     ##--########--########--########--########--########--########--########--##........................

The run: 1.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
imu_driver           drivers         core0       201   200     0                 0.500   0.500   0.500        10.0
estimator            estimation      core1       200   200     0                 1.000   1.000   1.000        20.0
controller           control         core0       101   100     0                 2.500   2.500   2.500        20.0
planner              navigation      core1        11    10     0                38.000  38.000  38.000        30.0

core       load [%]  context switches
core0          30.0               201
core1          50.0               181

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                        200        200     0        0                0.500            1.000   1.000
/pose                       200        400     0      109                0.500            5.454   5.500
/cmd_vel                     99          0     0        0                0.000            0.000   0.000

How old the IMU data behind each input was when it was used [ms]:
  estimator   /imu    mean  1.000   max  1.000   believed, by its clock  1.000
  controller  /pose   mean  5.500   max  5.500
  planner     /pose   mean  5.000   max  5.000

3. As 2, the drivers' clock 3 ms ahead and 200 ppm fast

t [ms]              200       205       210       215       220       225       230       235       240       245       
imu_driver (core0)  ....#.........#.........#.........#.........#.........#.........#.........#.........#.........#.....
estimator (core1)   ......##........##........##........##........##........##........##........##........##........##..
controller (core0)  ####-...............####-...............####-...............####-...............####-...............
planner (core1)     ######--########--########--########--########--########--########--######..........................

The run: 1.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
imu_driver           drivers         core0       200   200     0                 0.500   0.500   0.500        10.0
estimator            estimation      core1       200   200     0                 1.000   1.000   1.000        20.0
controller           control         core0       101   100     0                 2.500   2.500   2.500        20.0
planner              navigation      core1        11    10     0                37.000  37.000  37.000        30.0

core       load [%]  context switches
core0          30.0               401
core1          50.0               161

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                        200        200     0        0                0.500            1.000   1.000
/pose                       200        400     0      109                0.500            3.101   3.199
/cmd_vel                     99          0     0        0                0.000            0.000   0.000

How old the IMU data behind each input was when it was used [ms]:
  estimator   /imu    mean  1.000   max  1.000   believed, by its clock -2.100
  controller  /pose   mean  3.100   max  3.199
  planner     /pose   mean  3.109   max  3.199
```

Each run shows the chart of 200 to 250 ms, the summary, now with a table of the topics, and how
old the IMU data behind each task's input was when the task used it. The age of an input is the
time from its origin, the IMU sample, to the read: the estimator's `/imu` age is how long the
sample waited; the controller's `/pose` age adds the estimator's time and the waiting before the
controller read the pose.

- **1. One process on `core0`.** The estimator uses each sample 0.52 ms after it was taken: the
  driver's 0.5 ms of computing and 20 µs to cross the process. The controller's pose is 5.5 ms
  old, a whole IMU period more than it could be. At 200 ms the driver and the controller are
  released together; the driver runs first and finishes at 200.5 ms, and its sample needs 20 µs to
  reach the estimator. In those 20 µs the controller, ready since 200 ms, gets the core, reads the
  latest pose, which is the one from the sample of 195 ms, and is preempted when the estimator
  wakes. The chart's 0.5 ms columns cannot show it; the ages do. The latency inside a process is
  tiny, but it is enough to change which pose a decision uses.
- **2. A process each, on two cores.** The sample now takes 0.5 ms to reach the estimator on
  `core1`, so the estimator's input is 1 ms old. The controller, on `core0` with the driver, runs
  as soon as the driver is done, and uses the pose of 195 ms: 5.5 ms again. The planner shares
  `core1` with the estimator now, and its response grows from 30 to 38 ms.
- **3. The drivers' clock 3 ms ahead and 200 ppm fast.** The data is as fresh as before, 1 ms
  old, but the estimator, which judges the age of a sample by its own clock against the sample's
  stamp, believes it is -2.1 ms old: from the future. Every stamp is 3 ms ahead, and the drift adds
  up to 0.2 ms more over the second, 0.1 ms on average: 1 - 3 - 0.1 = -2.1. An estimator that weights or rejects samples by their age would get
  it wrong. The driver's releases also move, since its clock releases them, so the controller now
  reads a pose 3.1 ms old.
- **The topics.** `/pose` is published 200 times and delivered 400: once to the controller and
  once to the planner. The planner reads it ten times a second, so its queue of 10 overflows, and
  109 old poses are dropped; it only wants the latest, so nothing is lost that matters. `/cmd_vel`
  has no subscriber.

## Summary

- A message's origin travels with the data through every task, so the age of what a decision is
  based on can be measured at each step, not only the response times of the tasks.
- Small latencies decide races: 20 µs inside one process was enough for the controller to read an
  older pose.
- A stamp is only as good as the clock that made it: an estimator comparing stamps from two
  processes needs their clocks synchronised.

## Next

The messages so far carry made-up values. The next example puts the robot at the end of the
chain: sensor tasks read its simulated sensors, the command topic drives its motors, and the
timing of the software shows in how the robot moves.
