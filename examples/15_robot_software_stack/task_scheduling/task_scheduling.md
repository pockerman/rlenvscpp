\page bitsim_example_task_scheduling Scheduling a robot's tasks on one core

In \ref bitsim_example_first_robot_app the application took no time: the computer was ideal, and
every decision was made the moment its readings arrived. A real computer runs many tasks on few
cores, and when each task runs decides how late its results are. This example is only about
scheduling tasks, so no robot is simulated: the tasks only take time. It schedules three tasks on
one core with a
\ref bitsim::runtime::StackSimulation "StackSimulation", the core of bitsim's simulation of a
robot's software stack, and shows when every job ran and how long each task took to respond.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::StackSimulation "StackSimulation" | a discrete-event simulation of tasks in processes on cores, in simulated time | one core, three periodic tasks, each a process of its own, run for 1 s |
| \ref bitsim::runtime::TaskConfig "TaskConfig" | a periodic task: period, priority, policy, core and execution time | an IMU driver, a controller and a planner |
| \ref bitsim::runtime::ExecutionTimeBase "ExecutionTimeBase" | how long a job computes: a constant, a distribution, samples measured on a board, or a model of one's own, built in C++ or from JSON | \ref bitsim::runtime::ConstantExecutionTime "ConstantExecutionTime": 0.5, 2 and 30 ms |
| \ref bitsim::runtime::SchedulingPolicy "SchedulingPolicy" | how the core chooses among ready threads, as Linux: `FIFO` or `ROUND_ROBIN` | `FIFO`, by priority |
| \ref bitsim::runtime::StackReport "StackReport" | the trace of every job, the state of each task's thread over time, and the statistics of each task and core | the states drawn as a chart; the statistics summarised |

The tasks:

| Task | Period | Execution time | Share of the core |
| ---- | ------ | -------------- | ----------------- |
| `imu_driver` | 5 ms | 0.5 ms | 10 % |
| `controller` | 10 ms | 2 ms | 20 % |
| `planner` | 100 ms | 30 ms | 30 % |

The core is busy 60 % of the time. Each task's deadline is its period: a job must finish before
the next one is released.

## How to run

```
./task_scheduling [--trace <file>]
```

`--trace` writes the trace of the second run to a CSV file: the time, the event (`release`,
`start`, `preempt`, `resume`, `finish`, `deadline_miss`), the task, the job and the core.

The output:

```
Three tasks on one core: utilisation 0.5/5 + 2/10 + 30/100 = 0.6

1. Rate-monotonic priorities: imu_driver 3, controller 2, planner 1

t [ms]              0         5         10        15        20        25        30        35        40        45        
imu_driver (core0)  #.........#.........#.........#.........#.........#.........#.........#.........#.........#.........
controller (core0)  -####...............-####...............-####...............-####...............-####...............
planner (core0)     -----#####-#########-----#####-#########-----#####-#########-----#####-#########-----####...........

The run: 1.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
imu_driver           imu_driver      core0       201   200     0                 0.500   0.500   0.500        10.0
controller           controller      core0       101   100     0                 2.500   2.500   2.500        20.0
planner              planner         core0        11    10     0                44.500  44.500  44.500        30.0

core       load [%]  context switches
core0          60.0               331

2. The planner above the controller: imu_driver 3, planner 2, controller 1

t [ms]              0         5         10        15        20        25        30        35        40        45        
imu_driver (core0)  #.........#.........#.........#.........#.........#.........#.........#.........#.........#.........
controller (core0)  --------------------!-------------------!-------------------!------###-#########!########...........
planner (core0)     -#########-#########-#########-#########-#########-#########-######.................................

The run: 1.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
imu_driver           imu_driver      core0       201   200     0                 0.500   0.500   0.500        10.0
controller           controller      core0       101   100    40                 2.500  11.350  36.000        20.0
planner              planner         core0        11    10     0                33.500  33.500  33.500        30.0

core       load [%]  context switches
core0          60.0               291
```

The charts show the first 50 ms; a column is 0.5 ms. They draw the state of each task's thread,
\ref bitsim::runtime::TaskState "TaskState", as Linux sees a thread: `#` running, `-` ready, a job
released and waiting for the core, `.` sleeping, with nothing to do; `!` marks a missed deadline.

- **1. Rate-monotonic priorities**: the shorter the period, the higher the priority. At 0 all three
  tasks are released together. The IMU driver runs first, then the controller, then the planner,
  which the IMU driver and the controller preempt whenever they are released: in the chart its
  bar has gaps every 5 ms. The worst response times, 0.5, 2.5 and 44.5 ms, are exactly those that
  response-time analysis gives by hand, as the guide to simulating a robot's software stack works
  out, and no deadline is missed. The jobs released at 1 s are not finished when the run ends, so
  each task has one more job than it has done.
- **2. The planner above the controller**: the same tasks, and the same load of 60 %, but the
  planner now preempts the controller. The controller waits behind 30 ms of planning for every
  100 ms: its jobs pile up and miss their deadlines, 40 of 101, and its worst response is 36 ms
  for a task that must answer in 10. The planner responds sooner, in 33.5 ms, which it did not need.
- **context switches**: how many times the core went from one thread to another.

## Summary

- A task's response time depends on what else runs on its core and with which priority, not only
  on its own execution time.
- With fixed priorities, giving the shortest periods the highest priorities (rate-monotonic) is a
  good start: here every deadline is met at 60 % load.
- The same load with the wrong priorities misses deadlines: utilisation alone does not tell whether
  a stack is on time.
- The simulator reproduces the results worked out by hand, which is how it is tested; from here
  it takes over where the hand results stop: execution times that vary, several processes and
  cores, messages and clocks.

## Next

Here each task had a thread of its own with a fixed priority. The next example,
\ref bitsim_example_processes_and_policies, places the same three tasks as a robot's software is
placed: in processes, with the policy a process gets unless it asks for another, an executor that
may run several tasks on one thread, and a second core.
