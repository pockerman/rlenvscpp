\page bitsim_example_cpu_overload A loaded core: which deadlines go first, and what the robot feels

In \ref bitsim_example_processes_and_messages the stack loaded its core to 36.5 %. A robot's core
is rarely that idle: a mapper, a vision task or a logger shares it. This example runs the stack of
\ref bitsim_example_processes_and_messages, in one process, `robot`, on `core0`, with a mapper in a
process of its own, `mapping`, on the same core. The mapper is released every 50 ms and only
computes: it reads and publishes nothing. Five runs:

1. the stack alone;
2. a mapper of 25 ms every 50 ms, 50 % of the core, above the controller in priority;
3. the same mapper below the controller;
4. a mapper of 40 ms every 50 ms, 80 %, below the controller: with the stack's 36.5 % the core is
   asked for 116.5 %;
5. the same overload with both processes `NORMAL`, as ordinary processes on Linux.

A periodic task's deadline is its period: a job of the controller released at 2000 ms misses its
deadline if it has not finished by 2020 ms. It needs bitsim built with Chrono, `ENABLE_CHRONO=ON`.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::TaskConfig "TaskConfig" `deadline` | the time a job has to finish; 0, the default, gives a periodic task its period | every periodic task, and the mapper |
| \ref bitsim::runtime::TraceEventType "DEADLINE_MISS" | the trace's event for a job still unfinished at its deadline; the summary counts them under `late` | "Deadlines missed", and when the first one was |
| \ref bitsim::runtime::StackSimulation::add_task "add_task" without code | a task that only takes time on its core | the mapper |
| \ref bitsim::runtime::SchedulingPolicy "SchedulingPolicy" `NORMAL` against `FIFO` | the fair scheduler every ordinary process gets, against the real-time one | run 5 against run 4 |

## How to run

```
./cpu_overload
./cpu_overload --config my_runs.json
```

Every parameter is in `cpu_overload.json`, which the build copies next to the executable: the
stack's tasks, the topics, the square, where the tasks find the gyroscope's vertical axis and the
sonar's range in a sensor's reading, and the runs, each with the policy of the stack's process and
its mapper's policy, period, execution time and priority. Change it, or give another file with
`--config`, and run again without compiling. A run without a `"mapper"` has none.

The code is in three files: `cpu_overload_config.h` reads and checks the configuration, with the checked reads
`get_positive` and `get_not_negative` of \ref bitsim::utils::io::JSONFileReader "JSONFileReader";
`cpu_overload_tasks.h` holds the estimator and the controller, the two tasks the library does not
have; `cpu_overload.cpp` builds the stack, runs it and reports.

It takes about two minutes: five squares of about 21 s, with Chrono stepping the robot every 5 ms.
The output:

```
1. The stack alone

t [ms]                2000      2005      2010      2015      2020      2025      2030      2035      2040      2045      2050      2055      
motor_driver (core0)  ........................................................................................................................
imu_driver (core0)    ........................................................................................................................
odometry (core0)      #.......................................#.......................................#.......................................
sonar_driver (core0)  -#......................................................................................................................
estimator (core0)     --##......##........##........##........-##.......##........##........##........-##.......##........##........##........
controller (core0)    ----####................................---####.................................---####.................................

The run: 21.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         robot           core0      1049  1049     0                 0.100   0.100   0.100         0.5
imu_driver           robot           core0      4201  4200     0                 0.200   0.200   0.200         4.0
odometry             robot           core0      1051  1050     0                 0.500   0.500   0.500         1.5
sonar_driver         robot           core0       211   210     0                 1.000   1.000   1.000         0.5
estimator            robot           core0      4200  4200     0                 1.000   1.095   1.780        20.0
controller           robot           core0      1051  1050     0                 3.500   3.600   4.000        10.0

core       load [%]  context switches
core0          36.5             11760

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                       4200       4200     0        0                0.020            0.315   1.000
/odom                      1050       1050     0        0                0.020           11.615  20.300
/sonar                      210        210     0        0                0.020           41.062  81.000
/pose                      4200       4200     0        0                0.020           21.400  21.800
/cmd_vel                   1049       1049     0        0                0.020           47.187  83.020

Deadlines missed:
  imu_driver         0 of  4201
  odometry           0 of  1051
  sonar_driver       0 of   211
  controller         0 of  1051

The controller's response [ms]: mean 3.60   max 4.00
From the controller's release to the wheels [ms]: mean 3.72   max 4.12
Between two commands at the wheels [ms]: mean 20.00   max 20.50

How old the data behind each input was when it was used [ms]:
  estimator     /imu     mean   0.32   max   1.00
  estimator     /odom    mean  11.61   max  20.30
  controller    /pose    mean  21.40   max  21.80
  controller    /sonar   mean  41.06   max  81.00
  motor_driver  /cmd_vel mean  47.19   max  83.02

The square was done at 20.96 s. Where the robot ended:
  truth      x =  -0.072 m   y =  -0.112 m   yaw =    0.12 deg
  estimate   x =  -0.047 m   y =  -0.141 m   yaw =    2.19 deg
The estimate is 38.6 mm and 2.07 deg from the truth

2. A mapper of 25 ms every 50 ms, above the controller

t [ms]                2000      2005      2010      2015      2020      2025      2030      2035      2040      2045      2050      2055      
motor_driver (core0)  ...........................................................................#............................................
imu_driver (core0)    ........................................................................................................................
odometry (core0)      #.......................................#.......................................#.......................................
sonar_driver (core0)  -#......................................................................................................................
estimator (core0)     --##......##........##........##........-##.......##........##........##........-##.......##........##........##........
controller (core0)    ----------------------------------------!----------------------------#--###-####---####.................................
mapper (core0)        ----######--########--########--########---#######--########--#######...............................--########--########

The run: 21.60 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         robot           core0      1079  1079     0                 0.100   0.100   0.100         0.5
imu_driver           robot           core0      4321  4320     0                 0.200   0.200   0.200         4.0
odometry             robot           core0      1081  1080     0                 0.500   0.500   0.500         1.5
sonar_driver         robot           core0       217   216     0                 1.000   1.000   1.000         0.5
estimator            robot           core0      4320  4320     0                 1.000   1.095   1.780        20.0
controller           robot           core0      1081  1080   432                 3.500  19.500  37.700        10.0
mapper               mapping         core0       433   432     0                34.000  34.250  34.500        50.0

core       load [%]  context switches
core0          86.5             18144

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                       4320       4320     0        0                0.020            0.315   1.000
/odom                      1080       1080     0        0                0.020           11.615  20.300
/sonar                      216        216     0        0                0.020           56.452  86.700
/pose                      4320       4320     0        0                0.020           16.789  23.800
/cmd_vel                   1079       1079     0        0                0.020           58.992  88.820

Deadlines missed:
  imu_driver         0 of  4321
  odometry           0 of  1081
  sonar_driver       0 of   217
  controller       432 of  1081   the first at 0.020 s
  mapper             0 of   433

The controller's response [ms]: mean 19.50   max 37.70
From the controller's release to the wheels [ms]: mean 19.63   max 37.82
Between two commands at the wheels [ms]: mean 19.99   max 48.40

How old the data behind each input was when it was used [ms]:
  estimator     /imu     mean   0.32   max   1.00
  estimator     /odom    mean  11.61   max  20.30
  controller    /pose    mean  16.79   max  23.80
  controller    /sonar   mean  56.45   max  86.70
  motor_driver  /cmd_vel mean  58.99   max  88.82

The square was done at 21.58 s. Where the robot ended:
  truth      x =  -0.083 m   y =  -0.024 m   yaw =   -2.00 deg
  estimate   x =  -0.056 m   y =  -0.055 m   yaw =    0.12 deg
The estimate is 40.9 mm and 2.11 deg from the truth

3. The same mapper below the controller

t [ms]                2000      2005      2010      2015      2020      2025      2030      2035      2040      2045      2050      2055      
motor_driver (core0)  ........................................................................................................................
imu_driver (core0)    ........................................................................................................................
odometry (core0)      #.......................................#.......................................#.......................................
sonar_driver (core0)  -#......................................................................................................................
estimator (core0)     --##......##........##........##........-##.......##........##........##........-##.......##........##........##........
controller (core0)    ----####................................---####.................................---####.................................
mapper (core0)        --------##--########--########--########-------###--########--########--########....................--########--########

The run: 21.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         robot           core0      1049  1049     0                 0.100   0.100   0.100         0.5
imu_driver           robot           core0      4201  4200     0                 0.200   0.200   0.200         4.0
odometry             robot           core0      1051  1050     0                 0.500   0.500   0.500         1.5
sonar_driver         robot           core0       211   210     0                 1.000   1.000   1.000         0.5
estimator            robot           core0      4200  4200     0                 1.000   1.095   1.780        20.0
controller           robot           core0      1051  1050     0                 3.500   3.600   4.000        10.0
mapper               mapping         core0       421   420     0                39.300  39.650  39.900        50.0

core       load [%]  context switches
core0          86.5             18479

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                       4200       4200     0        0                0.020            0.315   1.000
/odom                      1050       1050     0        0                0.020           11.615  20.300
/sonar                      210        210     0        0                0.020           41.062  81.000
/pose                      4200       4200     0        0                0.020           21.400  21.800
/cmd_vel                   1049       1049     0        0                0.020           47.187  83.020

Deadlines missed:
  imu_driver         0 of  4201
  odometry           0 of  1051
  sonar_driver       0 of   211
  controller         0 of  1051
  mapper             0 of   421

The controller's response [ms]: mean 3.60   max 4.00
From the controller's release to the wheels [ms]: mean 3.72   max 4.12
Between two commands at the wheels [ms]: mean 20.00   max 20.50

How old the data behind each input was when it was used [ms]:
  estimator     /imu     mean   0.32   max   1.00
  estimator     /odom    mean  11.61   max  20.30
  controller    /pose    mean  21.40   max  21.80
  controller    /sonar   mean  41.06   max  81.00
  motor_driver  /cmd_vel mean  47.19   max  83.02

The square was done at 20.96 s. Where the robot ended:
  truth      x =  -0.072 m   y =  -0.112 m   yaw =    0.12 deg
  estimate   x =  -0.047 m   y =  -0.141 m   yaw =    2.19 deg
The estimate is 38.6 mm and 2.07 deg from the truth

4. A mapper of 40 ms every 50 ms, below the controller: the core is overloaded

t [ms]                2000      2005      2010      2015      2020      2025      2030      2035      2040      2045      2050      2055      
motor_driver (core0)  ........................................................................................................................
imu_driver (core0)    ........................................................................................................................
odometry (core0)      #.......................................#.......................................#.......................................
sonar_driver (core0)  -#......................................................................................................................
estimator (core0)     --##......##........##........##........-##.......##........##........##........-##.......##........##........##........
controller (core0)    ----####................................---####.................................---####.................................
mapper (core0)        !-------##--########--########--########-------###--########--########--########-------###--########!-########--########

The run: 21.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         robot           core0      1049  1049     0                 0.100   0.100   0.100         0.5
imu_driver           robot           core0      4201  4200     0                 0.200   0.200   0.200         4.0
odometry             robot           core0      1051  1050     0                 0.500   0.500   0.500         1.5
sonar_driver         robot           core0       211   210     0                 1.000   1.000   1.000         0.5
estimator            robot           core0      4200  4200     0                 1.000   1.095   1.780        20.0
controller           robot           core0      1051  1050     0                 3.500   3.600   4.000        10.0
mapper               mapping         core0       421   333   420                66.900 2222.177 4377.800        63.5

core       load [%]  context switches
core0         100.0             20159

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                       4200       4200     0        0                0.020            0.315   1.000
/odom                      1050       1050     0        0                0.020           11.615  20.300
/sonar                      210        210     0        0                0.020           41.062  81.000
/pose                      4200       4200     0        0                0.020           21.400  21.800
/cmd_vel                   1049       1049     0        0                0.020           47.187  83.020

Deadlines missed:
  imu_driver         0 of  4201
  odometry           0 of  1051
  sonar_driver       0 of   211
  controller         0 of  1051
  mapper           420 of   421   the first at 0.050 s

The controller's response [ms]: mean 3.60   max 4.00
From the controller's release to the wheels [ms]: mean 3.72   max 4.12
Between two commands at the wheels [ms]: mean 20.00   max 20.50

How old the data behind each input was when it was used [ms]:
  estimator     /imu     mean   0.32   max   1.00
  estimator     /odom    mean  11.61   max  20.30
  controller    /pose    mean  21.40   max  21.80
  controller    /sonar   mean  41.06   max  81.00
  motor_driver  /cmd_vel mean  47.19   max  83.02

The square was done at 20.96 s. Where the robot ended:
  truth      x =  -0.072 m   y =  -0.112 m   yaw =    0.12 deg
  estimate   x =  -0.047 m   y =  -0.141 m   yaw =    2.19 deg
The estimate is 38.6 mm and 2.07 deg from the truth

5. The same overload, both processes NORMAL

t [ms]                2000      2005      2010      2015      2020      2025      2030      2035      2040      2045      2050      2055      
motor_driver (core0)  ........................................................................................................................
imu_driver (core0)    ........................................................................................................................
odometry (core0)      #.......................................#.......................................#.......................................
sonar_driver (core0)  -#......................................................................................................................
estimator (core0)     --##......##........##........##........-##.......##........##........##........-##.......##........##........##........
controller (core0)    ----####................................---####.................................---####.................................
mapper (core0)        !-------##--########--########--########-------###--########--########--########-------###--########!-########--########

The run: 21.00 s

task                 process         core       jobs  done  late   response [ms]: min    mean     max     cpu [%]
motor_driver         robot           core0      1049  1049     0                 0.100   0.106   6.080         0.5
imu_driver           robot           core0      4201  4200     1                 0.200   0.201   5.300         4.0
odometry             robot           core0      1051  1050     0                 0.500   0.500   0.500         1.5
sonar_driver         robot           core0       211   210     0                 1.000   1.000   1.000         0.5
estimator            robot           core0      4200  4200     0                 1.000   1.095   1.980        20.0
controller           robot           core0      1051  1050     0                 3.500   3.600   4.000        10.0
mapper               mapping         core0       421   333   420                66.900 2222.177 4377.800        63.5

core       load [%]  context switches
core0         100.0             20153

topic                published  delivered  lost  dropped   latency [ms]: max   age [ms]: mean     max
/imu                       4200       4200     0        0                0.020            0.315   1.200
/odom                      1050       1050     0        0                0.020           11.617  20.300
/sonar                      210        210     0        0                0.020           41.062  81.000
/pose                      4200       4200     0        0                0.020           21.400  21.800
/cmd_vel                   1049       1049     0        0                0.020           47.192  83.020

Deadlines missed:
  imu_driver         1 of  4201   the first at 0.010 s
  odometry           0 of  1051
  sonar_driver       0 of   211
  controller         0 of  1051
  mapper           420 of   421   the first at 0.050 s

The controller's response [ms]: mean 3.60   max 4.00
From the controller's release to the wheels [ms]: mean 3.73   max 10.10
Between two commands at the wheels [ms]: mean 19.99   max 20.50

How old the data behind each input was when it was used [ms]:
  estimator     /imu     mean   0.32   max   1.20
  estimator     /odom    mean  11.62   max  20.30
  controller    /pose    mean  21.40   max  21.80
  controller    /sonar   mean  41.06   max  81.00
  motor_driver  /cmd_vel mean  47.19   max  83.02

The square was done at 20.96 s. Where the robot ended:
  truth      x =  -0.072 m   y =  -0.112 m   yaw =    0.25 deg
  estimate   x =  -0.047 m   y =  -0.141 m   yaw =    2.33 deg
The estimate is 38.5 mm and 2.08 deg from the truth
```

Each run shows the chart of 2000 to 2060 ms in columns of 0.5 ms, the summary, the deadlines missed
and when the first one was, the controller's response time, the time from the controller's release
to the wheels, the time between two commands at the wheels, how old the data behind each input was,
and where the robot ended. A column of the chart shows each task's state at its start, so the jobs
of 0.1 and 0.2 ms of the motor driver and the IMU driver mostly fall between two columns.

- **1. The stack alone** runs as run 1 of \ref bitsim_example_processes_and_messages, with no deadline
  missed, a command at the wheels every 20 ms, 3.7 ms after the controller's release.
- **2. A mapper above the controller.** The core is loaded to 86.5 %, so everything fits in
  principle, yet the controller misses 432 of its 1081 deadlines, the first at 20 ms, the first
  deadline it has. In the chart the controller released at 2000 ms waits behind the mapper,
  which computes until 2034.5 ms, misses its deadline at 2020 ms, and runs after the mapper,
  together with the job released at 2020 ms. Every 100 ms, two of the controller's five jobs come
  after a mapper job: 40 % of its deadlines. The drivers and the estimator, above the mapper, miss
  none. Commands now reach the wheels 19.6 ms after the controller's release on average and up to
  37.8 ms, and up to 48.4 ms apart instead of 20.5. They still all arrive, one per job, so the robot
  drives its square; the square takes 21.58 s instead of 20.96 s.
- **3. The same mapper below the controller.** The same 86.5 %, and no deadline missed. The stack
  runs exactly as in run 1, to the tenth of a millisecond; the mapper takes the time it leaves,
  39.7 ms of response for 25 ms of work. The mapper's priority, not the load, decided run 2: a
  task that runs long and rarely belongs below the short and frequent ones, the rate-monotonic
  order.
- **4. Overload, below the controller.** The core is busy all the time, 100 %, and the stack still
  misses nothing: it runs as in runs 1 and 3. The overload lands on the mapper, the lowest
  priority: it misses 420 of its 421 deadlines, from the first at 50 ms, and its jobs queue up. At
  the end 88 of them wait, and a job waits up to 4.4 s. A real mapper would skip frames rather
  than queue them; here it shows where the time goes.
- **5. Overload, as ordinary processes.** Under `NORMAL` no task has a priority: the scheduler shares
  the core fairly by the time each thread has had. The stack's threads compute little and sleep a
  lot, so each wakes with less time than the mapper's and takes the core from it, and the stack runs
  almost as in run 4. Almost: the IMU driver misses one deadline, a job takes 5.3 ms instead of
  0.2 ms; a job of the motor driver takes 6.1 ms instead of 0.1 ms; and the time from the controller's release
  to the wheels reaches 10.1 ms, against 4.1 ms under `FIFO`. A fair scheduler protects a light
  stack most of the time; a real-time one does it every time.
- **The robot.** Only run 2 changes what the stack does, and it changes it by tens of milliseconds:
  at 0.3 m/s the robot drives 6 to 11 mm between a late command and its time, and the controller
  corrects it at the next one. It finishes 0.6 s later. Runs 1, 3 and 4 do the same thing to the
  tenth of a millisecond, and end in the same place.
- **The same run can end elsewhere, and that is not the stack.** Chrono reads memory it never
  wrote, issue #418, so a run's end depends on the program's allocations: another build of this
  example ended run 1 at 20.86 s at (-0.032, 0.066), 18 cm from runs 3 and 4, with the stack's
  numbers unchanged. Read the end poses as one sample each, and compare the runs by the stack's
  numbers.

## Summary

- A periodic task's deadline is its period by default; the trace marks every job still unfinished
  at its deadline, and the summary counts them.
- Priorities decide who misses deadlines, more than the load: a mapper of 50 % above the controller
  makes it miss 40 % of its deadlines on a core loaded to 86.5 %; below it, nothing is missed.
- Under real-time priorities an overload lands on the lowest-priority task, whose jobs queue without
  end; the tasks above it run as if alone.
- The fair `NORMAL` policy shares the core by the time each thread has had: a light stack mostly
  wins against a heavy task, but now and then a job waits a few milliseconds.
