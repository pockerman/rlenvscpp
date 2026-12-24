\page bitsim_example_navigation_stack A navigation application on the stack, as tasks

This example follows \ref bitsim_example_clock_sync. Until now the tasks of a stack were written as
tasks. A robot's application is often written as one program: \ref bitsim_example_first_robot_app
wrote one for a Runner, a \ref bitsim::runtime::DiffDriveApp "DiffDriveApp", which reads its sensors
in `on_sensors()` and commands the robot in `step()`. Here such an application runs on the stack
unchanged, as tasks, so that the computer it runs on can be given times, threads and cores.

The application drives a mission across the warehouse of the planning examples, built in Project
Chrono: four goals in turn. It is a whole navigation stack in one program:

- **localisation**: an EKF predicts with the distance the odometry drove and the IMU's gyroscope,
  and corrects with 16 beams of each lidar scan against the walls and shelves it knows;
- **mapping**: every scan is folded into an occupancy map, at the pose the EKF gives;
- **planning**: Theta* on the known warehouse, from where the EKF says the robot is to the goal;
- **control**: pure pursuit along the path, on the EKF's pose;
- **the mission**: a state machine, plan and then drive, for each goal in turn.

The robot's drivers are tasks of their own: the IMU every 10 ms, the odometry every 20 ms, the lidar
every 100 ms, and the motor driver woken by each command. The application is three tasks: one woken
by the lidar's scans, one by the IMU's samples, and its step every 50 ms. The same mission runs four
times, each from its own stack file:

1. on the ideal computer: nothing takes time;
2. on one core, with times: the application in one thread, a scan taking 12 ms;
3. as 2, with a scan taking 60 ms, longer than the step's period;
4. as 3, with each of the application's tasks in a thread of its own, the step's above the scan's.

The four runs are independent simulations, each with its own Chrono system, and run at once.

## What you need

bitsim built with Chrono, `ENABLE_CHRONO=ON`.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::DiffDriveAppTasks "DiffDriveAppTasks" | a DiffDriveApp written for a Runner, as tasks of a stack: sensor tasks hand it the readings that arrived on their topics, and a step task calls its `step()` with the robot over topics, the odometry that arrived and commands published | the navigation application |
| the stack file types `"diff_drive_app_sensors"` and `"diff_drive_app_step"`, and \ref bitsim::runtime::StackContext "StackContext" `apps` | the application's tasks in a stack file, the application found by its name in the context | `app_scan`, `app_imu`, `app_step` |
| \ref bitsim::sensors::SensorBase::set_values "SensorBase::set_values" | a reading that arrived in a message, put back in the sensor so that its getters return it | what the sensor tasks give the application |
| \ref bitsim::worlds::add_chrono_box_world "add_chrono_box_world" | a BoxWorld's walls and obstacles in a Chrono system | the warehouse |
| `bitsim::utils::concurrency::parallel_map` on simulations | independent runs, each with its own Chrono system, at once | the four stacks |

## How it is built

The application, `navigation_stack_app.h`, is a DiffDriveApp like any other: it finds its IMU and
its lidar in `setup()`, reads them in `on_sensors()`, and decides in `step()`. Nothing in it knows
about the stack. `navigation_stack.cpp` builds the warehouse and the robot, and gives the
application to the stack through the context:

```cpp
auto app = std::make_shared<NavigationApp>(config.app, warehouse, world.lidar_mount(), world.truth());
auto tasks = std::make_shared<DiffDriveAppTasks>(app, world.robot);

StackContext context;
context.robot = world.robot;
context.plant = std::make_shared<CHRONO_DiffDrivePlant>(world.system, world.robot);
context.apps["navigation"] = tasks;
auto sim = StackSimulation::from_file(run.stack, context, StackSimulationOptions{config.seed, false});
```

and each stack file places the application's tasks like any other:

```json
{"name": "app_step", "process": "app", "type": "diff_drive_app_step", "app": "navigation",
 "odometry": "/odom", "command": "/cmd_vel", "period": 0.05, "execution": {"constant": 0.002}},
{"name": "app_imu", "process": "app", "type": "diff_drive_app_sensors", "app": "navigation",
 "sensors": {"/imu": "IMU"}, "triggers": ["/imu"], "execution": {"constant": 0.0001}},
{"name": "app_scan", "process": "app", "type": "diff_drive_app_sensors", "app": "navigation",
 "sensors": {"/scan": "Lidar"}, "triggers": ["/scan"], "execution": {"constant": 0.012}}
```

The step task's period must be the application's control period. The scan and the IMU have sensor
tasks of their own, as a program has a thread for each, because a job's execution time does not
depend on what it reads: in one task, every IMU sample would cost as much as a scan.

What the application sees differs from a Runner in two ways. Its sensors hold what arrived, as late
as the topics and the tasks made it, not the newest read. And its robot is the topics: `odometry()`
is the newest pose on `/odom`, and `set_velocity()` publishes on `/cmd_vel`, for the motor driver.

## How to run

```
./navigation_stack
./navigation_stack --config my_runs.json
./navigation_stack --time-limit 5      # the first 5 s of each run
```

Every parameter is in `navigation_stack.json` and the four stack files it names, which the build
copies next to the executable: the seed, the time limit, the mission's start and goals, the
application's gains and grids, and each run's processes, priorities and execution times. Change
them and run again. The whole mission takes about 4 minutes of wall time, the four runs at once:
Chrono steps the robot every 2 ms and the lidar casts 360 beams ten times a second.

Each run prints its summary, then when each goal was reached. The first, on the ideal computer:

```
The run: 55.50 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         drivers         core0      1107  1107     0                 0.000   0.000   0.000         0.0
imu_driver           drivers         core0      5551  5551     0                 0.000   0.000   0.000         0.0
odometry             drivers         core0      2776  2776     0                 0.000   0.000   0.000         0.0
lidar_driver         drivers         core0       556   556     0                 0.000   0.000   0.000         0.0
app_step             app             core0      1111  1111     0                 0.000   0.000   0.000         0.0
app_imu              app             core0      5551  5551     0                 0.000   0.000   0.000         0.0
app_scan             app             core0       556   556     0                 0.000   0.000   0.000         0.0

core       load [%]  context switches
core0           0.0             15541

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/scan                       556        556     0        0                0.000            0.000   0.000
/imu                       5551       5551     0        0                0.000            0.000   0.000
/odom                      2776       2776     0        0                0.000            4.995  10.000
/cmd_vel                   1107       1107     0        0                0.000            5.005  10.000

chain                readings  ends   latency [ms]: mean     p95     max   age [ms]: mean     p95     max
odom_to_cmd               2776  1107              20.155  40.000  90.000            5.005  10.000  10.000
```

Nothing takes time, so every response is 0 and the core is idle. The chain `odom_to_cmd` is from
the odometry to the command that acts on it: a pose waits for the next step, every 50 ms, so the
latency is 20 ms on the mean, and up to 90 ms when a step only plans, at a new goal, and commands
nothing until the next.

The third, with a scan that takes 60 ms in the application's one thread:

```
The run: 55.60 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         drivers         core0      1107  1107     0                 0.100   0.100   0.100         0.2
imu_driver           drivers         core0      5561  5560     0                 0.200   0.300   0.400         2.0
odometry             drivers         core0      2781  2780     0                 0.200   0.200   0.400         1.0
lidar_driver         drivers         core0       557   556     0                 2.400   2.400   2.400         2.0
app_step             app             core0      1113  1112     0                 4.400  11.600  18.800         4.0
app_imu              app             core0      5560  5560     0                 0.100  19.650  56.200         1.0
app_scan             app             core0       556   556     0                63.400  63.499  63.500        60.0

core       load [%]  context switches
core0          70.2             16671

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/scan                       556        556     0        0                0.500            4.100   4.100
/imu                       5560       5560     0        0                0.100           19.290  56.400
/odom                      2780       2780     0        0                0.100            4.598   6.800
/cmd_vel                   1107       1107     0        0                0.100            6.702   8.900

chain                readings  ends   latency [ms]: mean     p95     max   age [ms]: mean     p95     max
odom_to_cmd               2780  1107              23.287  48.900  88.800            6.702   8.900   8.900
```

The application's thread now does a scan for 63.5 ms out of every 100, with the drivers above it,
and its IMU samples wait behind the scans: they reach the application up to 56 ms after they were
read. The step waits too, and starts up to 16.8 ms after its release, but not 60 ms: the scan
arrives 3 ms after a step's release, so the step at 0.10 s runs first, and only the step at 0.15 s
waits for the scan to finish. With its 2 ms of work, its response is up to 18.8 ms.

Then the table compares the four runs:

```
run  goals    time [s]   EKF error [cm]     step start delay [ms]   odometry to command [ms]   map right [%]
                         mean      max      mean      max           mean      max
  1  4 of 4       55.5      1.08     2.35      0.00     0.00          20.15    90.00          98.1
  2  4 of 4       55.6      2.39     4.16      1.30     2.40          23.77    92.30          98.4
  3  4 of 4       55.6      1.85     3.34      9.60    16.80          23.29    88.80          98.4
  4  4 of 4       55.6      2.39     4.16      1.30     2.40          23.77    92.30          98.4
```

- **The mission** is the same in every run: the four goals, at 15.0, 33.5, 45.7 and 55.5 s. At
  0.35 m/s, a step that starts 17 ms late moves the robot 6 mm, which pure pursuit absorbs.
- **The EKF** is 1.1 cm from the truth on the mean on the ideal computer, and 1.9 to 2.4 cm with
  times, where the IMU, the odometry and the scans reach it later than they were read.
- **The steps** start 1.3 ms late on the mean with times, behind the drivers, which run above the
  application, and 9.6 ms in run 3, behind the scans.
- **Runs 2 and 4 are the same, to the last digit.** A StackSimulation runs a job's code when the job
  starts, so a scan is folded in when its job starts, however long the job then takes. What the
  computer changes is when the jobs start. In run 2 the 12 ms scan never overlaps a step's release,
  and in run 4 the step's thread is above the scan's: either way, only the drivers delay the
  steps, and every job starts when it did in run 2.
- **The map** is as good in every run: 98 % of the cells it believes occupied are on a wall or a
  shelf.

The four runs took 228 s of wall time together, on a laptop with 8 cores.

## Summary

- \ref bitsim::runtime::DiffDriveAppTasks "DiffDriveAppTasks" runs a DiffDriveApp written for a
  Runner on the stack, unchanged, as a sensor task per group of sensors and a step task, over
  topics.
- The stack file places the application's tasks, with types `"diff_drive_app_sensors"` and
  `"diff_drive_app_step"` and the application named in the context.
- In one thread, a slow callback delays everything after it: here the IMU samples by up to 56 ms,
  and the steps' starts by up to 16.8 ms. Threads of their own, by priority, keep the step on time.
- A job's code runs when the job starts; what its execution time changes is when the jobs after it
  start.
- Independent simulations, each with its own Chrono system, run at once with parallel_map.
