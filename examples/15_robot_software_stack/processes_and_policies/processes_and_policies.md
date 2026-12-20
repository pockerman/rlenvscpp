\page bitsim_example_processes_and_policies Processes, executors, policies and cores

In \ref bitsim_example_task_scheduling each task had a thread of its own, with a fixed priority
chosen by hand. On a robot, tasks do not get the core by priority alone: they run in processes, a
process runs its tasks on threads by its executor, each thread has a scheduling policy, and
processes are pinned to cores. This example takes the same three tasks, so that the results compare
directly, and places them as a robot's software is placed, four ways, with a
\ref bitsim::runtime::StackSimulation "StackSimulation": the first three on one core, `core0`, the
last on two, `core0` and `core1`. Like the previous example it is only about scheduling, so no
robot is simulated.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::ProcessConfig "ProcessConfig" | a process: its core, its executor, the policy and priority or nice value of its threads | `drivers`, `control`, `navigation`, `robot_node` |
| \ref bitsim::runtime::Executor "Executor" | how a process runs its tasks: `THREAD_PER_TASK`, or `SINGLE_THREADED`, one job at a time, as the default executor of ROS 2 | `robot_node` is single-threaded |
| `SchedulingPolicy::NORMAL` | what a process gets unless it asks for another: Linux's fair scheduler, a share of the core weighted by the nice value, after every real-time thread | the default of every process here but two |
| \ref bitsim::runtime::CoreConfig "CoreConfig" | a core, and the settings of its fair scheduler | one core, then two |
| \ref bitsim::runtime::StackReport::chart "StackReport::chart" | the tasks' states over a stretch of time, drawn as text, each line labelled with its core | the charts below |

The tasks are those of \ref bitsim_example_task_scheduling. An IMU driver runs every 5 ms and
computes for 0.5 ms, a controller every 10 ms for 2 ms, and a planner every 100 ms for 30 ms. Each
deadline is the task's period.

## How to run

```
./processes_and_policies
```

The output:

```
1. A process each, all NORMAL, all on core0

t [ms]              200       205       210       215       220       225       230       235       240       245       
imu_driver (core0)  ----#.....#.........#.........#.........#.........#.........#.........#.........#.........#.........
controller (core0)  -----------####.....-####...............-####...............-####...............-####...............
planner (core0)     ####-#####-----#####-----#####-#########-----#####-#########-----#####-#########-----####...........

The run: 1.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
imu_driver           drivers         core0       201   200     0                 0.500   0.690   2.500        10.0
controller           control         core0       101   100     0                 2.000   2.900   7.500        20.0
planner              navigation      core0        11    10     0                44.500  44.500  44.500        30.0

core       load [%]  context switches
core0          60.0               350

2. The controller and the planner in one single-threaded process, all on core0

t [ms]              200       205       210       215       220       225       230       235       240       245       
imu_driver (core0)  #.........#.........#.........#.........#.........#.........#.........#.........#.........#.........
controller (core0)  --------------------!-------------------!-------------------!------###-#########!########...........
planner (core0)     -#########-#########-#########-#########-#########-#########-######.................................

The run: 1.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
imu_driver           drivers         core0       201   200     0                 0.500   0.515   3.500        10.0
controller           robot_node      core0       101   100    39                 2.000  11.010  36.000        20.0
planner              robot_node      core0        11    10     0                33.500  33.750  36.000        30.0

core       load [%]  context switches
core0          60.0               282

3. The IMU driver and the controller FIFO, the planner NORMAL, all on core0

t [ms]              200       205       210       215       220       225       230       235       240       245       
imu_driver (core0)  #.........#.........#.........#.........#.........#.........#.........#.........#.........#.........
controller (core0)  -####...............-####...............-####...............-####...............-####...............
planner (core0)     -----#####-#########-----#####-#########-----#####-#########-----#####-#########-----####...........

The run: 1.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
imu_driver           drivers         core0       201   200     0                 0.500   0.500   0.500        10.0
controller           control         core0       101   100     0                 2.500   2.500   2.500        20.0
planner              navigation      core0        11    10     0                44.500  44.500  44.500        30.0

core       load [%]  context switches
core0          60.0               331

4. As 1, but on two cores: the IMU driver and the controller on core0, the planner on core1

t [ms]              200       205       210       215       220       225       230       235       240       245       
imu_driver (core0)  #.........#.........#.........#.........#.........#.........#.........#.........#.........#.........
controller (core0)  -####...............-####...............-####...............-####...............-####...............
planner (core1)     ############################################################........................................

The run: 1.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
imu_driver           drivers         core0       201   200     0                 0.500   0.500   0.500        10.0
controller           control         core0       101   100     0                 2.500   2.500   2.500        20.0
planner              navigation      core1        11    10     0                30.000  30.000  30.000        30.0

core       load [%]  context switches
core0          30.0               201
core1          30.0                 1
```

Each run's heading says which cores it uses, and each line of its chart names the task's core.
The charts show 200 to 250 ms, after the planner's third release; a column is 0.5 ms: `#` running,
`-` ready and waiting for the core, `.` sleeping, `!` a missed deadline. At 0 every thread starts
level, and the fair scheduler has had no chance yet to tell them apart; by 200 ms it has.

- **1. A process each, all `NORMAL`**, what a robot gets when nobody sets a policy. Most of the
  time the IMU driver and the controller, which sleep between their short jobs, wake behind the
  planner in their share of the core and preempt it at once, as with rate-monotonic priorities.
  But every 100 ms the three are released together, and the planner, back from 55 ms of sleep, is
  the one furthest behind: the fair scheduler runs it first, for a slice of 2 ms (the latency of
  6 ms shared by three threads), and keeps choosing it over the controller until it has caught up.
  The controller starts only at 205.5 ms: its worst response is 7.5 ms instead of 2.5, the IMU
  driver's 2.5 ms instead of 0.5. No deadline is missed, but nothing guarantees it: the load is
  light enough.
- **2. The controller and the planner in one single-threaded process**, two callbacks of one node.
  The executor runs one job at a time, in the order they were released, so the controller's jobs
  released while the planner computes wait for all 30 ms of it, whatever the controller's urgency:
  they miss their deadlines at 210, 220, 230 and 240 ms, 39 of 101 over the second. The scheduler
  cannot help: it sees one thread. The IMU driver's worst response, 3.5 ms, is at the start, when
  every thread is level and the node's thread, created first, is chosen first.
- **3. The IMU driver and the controller `FIFO`**, real time, at priorities 90 and 80, the planner
  left `NORMAL`. Real-time threads run before every `NORMAL` one, and among themselves by priority:
  the responses are those of \ref bitsim_example_task_scheduling, 0.5, 2.5 and 44.5 ms, every
  time.
- **4. The planner on a second core**, everything `NORMAL` again. The IMU driver and the controller
  stay on `core0` and the planner moves to `core1`, as the chart's labels and the summary's core
  column show. The planner no longer shares a core: it responds in its own 30 ms, and the drivers
  and the controller have `core0`, 30 % loaded, to themselves.

## Summary

- Where a task runs matters as much as its priority: its process's executor, its thread's policy,
  and its core.
- The default `NORMAL` policy is fair, not on time: it favours threads that sleep, which helps
  short periodic tasks, but promises nothing.
- A single-threaded executor serialises its tasks: one long callback delays every other one of
  the process, and no priority can help.
- Real-time policies for the drivers and the control loop, and long work at `NORMAL` or on another
  core, are the usual remedies; the simulator shows what each costs before it is tried on a board.

## Next

So far the tasks only take time. The next step gives them something to say: tasks that publish
messages on topics, with stamps, queues and latencies, tasks woken by a message rather than a
clock, and a clock for each process; and then a robot at the end of the chain.
