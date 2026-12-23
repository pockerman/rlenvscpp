\page bitsim_example_end_to_end_latency From a sensor to the motors: end-to-end latency and data age

A robot acts on what its sensors saw a while ago. Between an IMU reading and the motors the data
passes through a driver, an estimator, a controller and a motor driver, each of which waits for its
release, for its core and for its message. This example follows that path, a **chain** of topics,
and measures it two ways:

- the **end-to-end latency** of a reading: from the reading to the first command that acts on it,
  or on a newer one. A reading the controller never reads, because a newer pose came first, is
  acted on with the newer one, and its latency includes the wait;
- the **data age** of a command: from the oldest reading behind it to the motor driver reading it.
  How old the data the motors act on is.

The stack: an IMU driver every 5 ms on `core0`; an estimator, woken by each reading, and a
controller on `core1`; a motor driver, woken by each command, on `core0`. The data goes `/imu`,
`/pose`, `/cmd_vel`. The tasks are stand-ins that only pass the data on and take time; what they
would compute does not matter here. Three runs of 10 s, each from its own stack file:

1. the controller every 20 ms;
2. the same controller, released 2.5 ms after the IMU, when a fresh pose is there;
3. the controller woken by every pose.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::StackSimulation::from_file "StackSimulation::from_file" | a stack from a stack file: cores, processes, topics, tasks and chains in JSON | each run is a stack file |
| \ref bitsim::runtime::TaskRegistry "TaskRegistry" `register_type` | a type of task a stack file can name, with the keys it takes | `"stage"`, the example's stand-in task |
| \ref bitsim::runtime::ChainConfig "ChainConfig", `"chains"` | a path of topics to follow, from a sensor's topic to the one the motors read | `imu_to_motors`: `/imu`, `/pose`, `/cmd_vel` |
| \ref bitsim::runtime::ChainStats "ChainStats" | a chain's end-to-end latency of every reading and data age of every end, with their percentiles; the summary's `chain` table | the comparison of the three runs |
| `bitsim.stack_trace` | a Python module that draws a trace's CSV file as a Gantt chart | the three charts below |

## How to run

```
./end_to_end_latency
./end_to_end_latency --config my_runs.json
```

`end_to_end_latency.json`, which the build copies next to the executable with the three stack
files, holds the seed, how long a run lasts, the interval of the text chart, and the runs: a
title, a stack file, found next to the configuration file, and the CSV file the trace goes to. A
stack file holds everything about a stack, the tasks' periods, execution times and priorities, the
topics' latencies, the chains. The three differ in one line, the controller's:

```json
{"name": "controller", "process": "control", "type": "stage", "input": "/pose",
 "output": "/cmd_vel", "period": 0.02, "priority": 50,
 "execution": {"uniform": [0.001, 0.002]}},
```

with `"offset": 0.0025` added in the second and `"triggers": ["/pose"]` instead of the period in
the third. The chain is declared at the end of each:

```json
"chains": [
  {"name": "imu_to_motors", "topics": ["/imu", "/pose", "/cmd_vel"]}
]
```

The code is in three files: `end_to_end_latency_config.h` reads the configuration;
`end_to_end_latency_tasks.h` holds the stand-in task and registers it as the type `"stage"`;
`end_to_end_latency.cpp` reads each stack file, runs it and reports. It takes a fraction of a
second.

### 1. A controller every 20 ms

```
t [ms]                18        20        22        24        26        28        30        32
imu_driver (core0)    ..........#........................#........................#...................
estimator (core1)     .............#####.....................#####...................###..............
controller (core1)    ..........###-----##............................................................
motor_driver (core0)  ................................................................................
```

At 20 ms the controller and the IMU driver are released together. The controller reads the latest
pose at once: the one from the reading of 15 ms, since the reading of 20 ms is still in the IMU
driver. The estimator, above the controller in priority, preempts it at 20.7 ms (`-`) with that
new reading, and the command reaches the motor driver at 22.6 ms. Its data is 7.6 ms old.

```
topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                       2000       2000     0        0                0.500            0.699   0.750
/pose                      2000       2000     0        0                0.100            5.000   5.000
/cmd_vel                    499        499     0        0                0.500            7.833   8.676

chain                readings  ends   latency [ms]: mean     p95     max   age [ms]: mean     p95     max
imu_to_motors             2000   499              15.333  23.181  23.676            7.833   8.445   8.676
```

The `/pose` the controller reads is always exactly 5 ms old: it reads at 20 ms the pose of 15 ms.
The chain's 2000 readings reach 499 ends: the controller's first job, at 0 ms, finds no pose and
publishes nothing. The ages are those of `/cmd_vel`, since this chain is the only path to it. The
latencies are not: each command acts on four readings, those of 20, 15, 10 and 5 ms before the
controller's release, which wait for it about 23, 18, 13 and 8 ms. Half of the readings wait more
than 13.7 ms, and the worst 23.7 ms: three times the data age.

![A controller every 20 ms: it reads the pose of 15 ms at 20 ms, and the estimator preempts it](end_to_end_latency_sampled.png)

### 2. The same controller, 2.5 ms after the IMU

```
t [ms]                18        20        22        24        26        28        30        32
imu_driver (core0)    ..........#........................#........................#...................
estimator (core1)     .............###.......................#####...................###..............
controller (core1)    ......................########..................................................
motor_driver (core0)  ................................................................................
```

Released at 22.5 ms, the controller finds the pose of the reading of 20 ms, which the estimator
published at 21.2 ms, and runs without being preempted:

```
chain                readings  ends   latency [ms]: mean     p95     max   age [ms]: mean     p95     max
imu_to_motors             2000   500              12.005  19.813  19.999            4.509   4.962   4.999
```

The data age falls from 7.8 to 4.5 ms on average, and the controller's response from 2.3 to
1.5 ms, for the same work: the controller still takes 7.5 % of `core1`. The latencies fall by as
much, 3.3 ms on average, and no more: the readings still wait for a controller that runs every
20 ms.

![The same controller, released 2.5 ms after the IMU: it finds a fresh pose](end_to_end_latency_aligned.png)

### 3. A controller woken by every pose

```
chain                readings  ends   latency [ms]: mean     p95     max   age [ms]: mean     p95     max
imu_to_motors             2000  2000               3.651   4.256   4.500            3.651   4.256   4.500
```

Every reading reaches the motors, so the latency and the age are the same: 3.7 ms on average and
4.5 ms at most, the time the four tasks and the three messages take. It costs four times the
controller's jobs: it takes 30.1 % of `core1` instead of 7.5 %.

![The controller woken by every pose](end_to_end_latency_triggered.png)

### The three runs

```
run                                          latency: median    p95    max   age: median    p95    max   controller cpu [%]
A controller every 20 ms                                13.68  23.18  23.68         7.82   8.44   8.68                 7.38
The same controller, 2.5 ms after the IMU               10.00  19.81  20.00         4.51   4.96   5.00                 7.54
A controller woken by every pose                         3.65   4.26   4.50         3.65   4.26   4.50                30.12
```

### The Gantt charts

Each run writes its trace to a CSV file, `StackReport::write_trace`. The Python module
`bitsim.stack_trace` reads it back and draws it, a lane per task: its time on the core in the
colour of the core, its waits for the core in grey, what it published as ticks, missed deadlines
as red crosses. The charts above are drawn with

```
python -m bitsim.stack_trace end_to_end_latency_sampled.csv --output end_to_end_latency_sampled.png \
    --from 0.015 --to 0.045 --tasks imu_driver estimator controller motor_driver
```

It needs matplotlib, and the bitsim Python package; the module uses nothing else of it, so
`python python/bitsim/stack_trace.py` with the same arguments runs it from the source tree too.
From Python, `read_trace()`, `timeline()` and `plot_gantt()` give the same.

## Summary

- A chain is declared by its topics; the report follows the readings of its first topic to the
  reads of its last.
- The end-to-end latency counts every reading, also those a newer one overtook; the data age only
  those the motors acted on. Where a task samples slower than the sensor, the latency is the larger
  and is set by the slower rate.
- The phase of a periodic task matters as much as its rate: released when a fresh input is there,
  the controller acts on data 3.3 ms younger for the same work.
- Waking a task by its input gives the least latency and age, at the cost of a job per message.
