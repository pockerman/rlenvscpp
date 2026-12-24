\page bitsim_example_clock_sync Clocks that disagree, and synchronising them over topics

This example follows \ref bitsim_example_end_to_end_latency, and builds its stack from stack files
as that one does. In \ref bitsim_example_messages_and_clocks a process's clock had an offset and a
drift, and the stamps it gave were off by them; here two processes' clocks disagree, and a task
corrects one of them.

Each computer on a robot has its own clock, and no two agree: they start apart, and their
crystals run at slightly different rates, tens to hundreds of parts per million. A message is
stamped by the clock of the computer that sent it, so when data from two computers meets, their
stamps say when things happened by two different clocks. A fusion task that pairs data by stamp
pairs the wrong data.

This example puts a camera on a computer of its own. The robot's computer runs an IMU driver every
5 ms and a **fusion** task, which pairs each image with the IMU reading whose stamp is nearest the
image's, as a visual-inertial estimator does. The camera takes an image every 33 ms and sends it
over, in 2 ms. Its clock is 12 ms behind the robot's and runs 150 ppm slow. Then the camera
**synchronises** its clock with the robot's over two topics, as NTP does over a network. Four runs
of 30 s, each from its own stack file:

1. no synchronisation;
2. NTP every second: the camera measures how far its clock is from the robot's, and steps it by
   that;
3. NTP every second, correcting the clock's rate as well;
4. as 3, with a request that takes 3 ms and an answer that takes 0.5 ms.

The drivers are stand-ins that only publish; what matters is the stamps.

## What it introduces

| Piece | What it is | Here |
| ----- | ---------- | ---- |
| \ref bitsim::runtime::TaskContextBase::correct_clock "correct_clock", \ref bitsim::runtime::ClockCorrection "ClockCorrection" | a task corrects its process's clock: a step, and a change of rate in ppm; it takes effect when the job finishes, and the process's periodic tasks are released by the corrected clock | the synchronisation client |
| \ref bitsim::runtime::Message "Message" `received` | the subscriber's clock when a message arrived, the receive timestamp a network stack gives a packet | t2 and t4 of the synchronisation |
| \ref bitsim::runtime::ClockSyncRequestTask "ClockSyncRequestTask", \ref bitsim::runtime::ClockSyncServerTask "ClockSyncServerTask", \ref bitsim::runtime::ClockSyncClientTask "ClockSyncClientTask" | NTP over topics: a timer that sends requests, a server that answers them, a client that measures the offset from each answer and corrects the clock; the stack file types `"clock_sync_request"`, `"clock_sync_server"`, `"clock_sync_client"` | the camera synchronises with the robot |
| \ref bitsim::runtime::StackReport::process "StackReport::process", \ref bitsim::runtime::ProcessStats "ProcessStats" | a process's clock over the whole run, with every correction: `clock.at(t)` is what it showed at the true time t; the summary's `process` table, when a clock was corrected | the table of the clocks |

## How to run

```
./clock_sync
./clock_sync --config my_runs.json
```

`clock_sync.json`, which the build copies next to the executable with the four stack files, holds
the seed, how long a run lasts, how often the table of the clocks samples them, and the runs: a
title and a stack file, found next to the configuration file. The camera's process gives its
clock:

```json
{"name": "camera", "core": "core1", "policy": "FIFO", "priority": 80,
 "clock": {"offset": -0.012, "drift_ppm": -150.0}}
```

The first stack file has the drivers and the fusion only. The others add the synchronisation:
the server in the robot's process, woken by each request; a timer and the client in the camera's,
the client woken by each answer:

```json
{"name": "sync_server", "process": "robot", "type": "clock_sync_server",
 "request": "/sync/request", "response": "/sync/response", "triggers": ["/sync/request"],
 "priority": 70, "execution": {"constant": 0.00005}},
{"name": "sync_timer", "process": "camera", "type": "clock_sync_request",
 "request": "/sync/request", "client": "camera", "period": 1.0, "priority": 70,
 "execution": {"constant": 0.00005}},
{"name": "sync_client", "process": "camera", "type": "clock_sync_client",
 "response": "/sync/response", "client": "camera", "correct_rate": false,
 "triggers": ["/sync/response"], "priority": 70, "execution": {"constant": 0.00005}}
```

with `"correct_rate": true` in the third and fourth, and the request's latency 3 ms instead of
0.5 ms in the fourth. The timer and the client are two tasks because a real client is two
callbacks: a timer that sends, and a socket that takes each answer as it arrives.

The code is in three files: `clock_sync_config.h` reads the configuration; `clock_sync_tasks.h`
holds the driver and the fusion and registers them as the types `"driver"` and `"fusion"`;
`clock_sync.cpp` runs each stack file and reports. It takes a fraction of a second.

### How NTP measures a clock

The timer stamps a request t1 by the camera's clock. The server stamps its arrival t2 and its
answer t3 by the robot's, and the client the answer's arrival t4 by the camera's; the arrivals are
`Message::received`. If the request and the answer take as long, the robot's clock is ahead of the
camera's by

\f[ \theta = \frac{(t_2 - t_1) + (t_3 - t_4)}{2} \f]

and the client steps its clock by \f$\theta\f$. With `"correct_rate"`, the offset it measures at
the next answer is the drift since the step, and it changes the clock's rate by it.

### Each run

Each run prints its summary. That of run 3 ends with the processes' clocks:

```
process         corrections   drift [ppm]   error at the end [ms]
robot                     0         0.000                   0.000
camera                   30        -0.000                  -0.000
```

Thirty answers, one a second; the camera's clock, 150 ppm slow at the start, runs right after
them, and ends where the true time is. In run 2 it still runs 150 ppm slow, 0.150 ms behind at the
end, a second after its last step; in run 4 it ends 1.250 ms ahead. In run 1 the summary has no
such table: no clock was corrected.

### The clocks

```
The camera's clock less the robot's [ms]:

  time [s]     run 1     run 2     run 3     run 4
       0.0   -12.000   -12.000   -12.000   -12.000
       5.0   -12.750    -0.150    -0.000     1.250
      10.0   -13.500    -0.150     0.000     1.250
      15.0   -14.250    -0.150     0.000     1.250
      20.0   -15.000    -0.150     0.000     1.250
      25.0   -15.750    -0.150     0.000     1.250
      30.0   -16.500    -0.150    -0.000     1.250
```

- Run 1: the 12 ms the camera starts with, and 0.15 ms more each second, 150 ppm: 16.5 ms after
  30 s.
- Run 2: the first answer takes the 12 ms out. Between two steps the clock drifts again, from 0 to
  0.150 ms behind; the samples fall just before a step.
- Run 3: the second answer measures the drift, and the client takes it out of the rate: the clock
  stays on the robot's.
- Run 4: the request takes 2.5 ms longer than the answer. NTP takes the two for equal, and so puts
  half the difference, 1.25 ms, into the offset: the camera's clock is set 1.25 ms ahead, and
  stays there. Nothing in the four stamps can tell; only a path of equal latencies, or stamps
  taken by the hardware, as PTP's, can.

### The pairs

```
Each image and the IMU reading the fusion paired it with, apart in true time [ms]:

run                                          images   mean |error|   max |error|   right [%]
No synchronisation                              900         14.235        18.134         0.0
NTP every second, steps only                    900          1.149        12.052        99.9
NTP every second, steps and rate                900          1.130        12.052        99.9
As 3, the request 3 ms, the answer 0.5 ms       900          1.544        12.052        66.6
```

An image is paired right when the fusion takes the IMU reading nearest it in true time. Without
synchronisation it never does: the image's stamp is 12 to 16.5 ms early, so the fusion takes a
reading from that long before the image, two to three readings before the right one. With NTP every image is
paired right but the first, taken before the first answer: the 12.052 ms of the maximum. What is
left of the mean is the IMU's 5 ms: the nearest reading is up to 2.5 ms from the image. The
0.15 ms that run 2 drifts between steps changes no pair here; it would with a longer interval or
a faster IMU.

In run 4 a third of the images are paired wrong. The camera's 30 Hz and the IMU's 200 Hz meet in
three phases, every 100 ms; in one of them an image falls within 1.25 ms of halfway between two
readings, and the clock's 1.25 ms moves it to the wrong side.

## Summary

- Each process has its own clock; a task corrects it with `correct_clock()`, a step and a rate,
  and the process's periodic tasks follow the corrected clock.
- NTP over topics needs four stamps: two by the sender's clock as the jobs start, two by the
  receiver's as the messages arrive, `Message::received`.
- Steps take the offset out; the drift builds it up again until the next step. Correcting the
  rate too keeps the clock where the step put it.
- An asymmetric path biases the clock by half the difference, and no stamp shows it: with 5 ms
  between IMU readings, 1.25 ms pairs a third of the images wrong.
