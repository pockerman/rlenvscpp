\page bitsim_example_sensor_manager Reading a robot's sensors, each at its own rate

A robot reads its sensors at different rates: an IMU a hundred times a second, a sonar twenty times,
because an echo takes time to come back. \ref bitsim_example_chrono_ultrasonic_sensor read one sensor
at every step. This example reads all the sensors of a robot, each at its own rate, through the
robot's *sensor manager*. It then gives the robot more sensors: a sonar on each side, and a sensor
of a type that bitsim does not have, a speedometer, which the example adds itself.

Among the sensors is a camera that looks down at the floor ahead of the robot. It too is read
by the manager, at its own rate.

## What you need

bitsim built with Chrono and OpenCV; see \ref bitsim_install.

## The sensor manager

A \ref bitsim::sensors::SensorManager "SensorManager" holds the sensors of a robot. Each sensor has
a sampling period, \ref bitsim::sensors::SensorBase::sampling_period "sampling_period", or its
inverse, the update rate. The program calls
\ref bitsim::sensors::SensorManager::update "update" with the simulation time at every step. The
manager reads the enabled sensors that are due and returns the ones it read, so that the program
acts only on fresh values:

@code{.cpp}
robot.update(STEP_SIZE);
system.DoStepDynamics(STEP_SIZE);
for (const auto &sensor : robot.get_sensor_manager().update(system.GetChTime()))
{
    // sensor has just been read: sensor->last_read_values()
}
@endcode

Without the manager, a program keeps the time of the next read of every sensor itself, as
\ref bitsim_example_ekf_sensor_fusion does. With the manager, adding a sensor to the robot file is
enough: nothing in the loop changes. A sensor is read on its first update and then every period
after its last read. If the updates come further apart than a period, as when the simulation
pauses, the sensor is read once, not once for every period it missed.
\ref bitsim::sensors::SensorManager::reset "reset" starts the schedule again when the time does,
as at the start of an episode.

## Sensors from the robot file

The robot's manager, \ref bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot::RobotSensorManager
"RobotSensorManager", builds the sensors from the `sensors` section of the robot file. Each entry
has a `type`, which says how to build it, and an `update_rate` in Hz:

@code{.json}
"front-sonar": {
    "type": "ultrasonic-range",
    "name": "FrontSonar",
    "backend": "SIMULATION",
    "update_rate": 20.0,
    ...
}
@endcode

Four types are built in: `ultrasonic-range`, `infrared-array`, `imu` and `downward-camera`. A robot file can have
several sensors of one type, and the program finds each by its name, with its type:

@code{.cpp}
auto left = robot.get_sensor_manager().get<UltrasonicSensor>("LeftSonar");
@endcode

The robot's getters, such as `get_sonar()` and `get_imu()`, still give the sensors with the keys
`front-sonar`, `rear-sonar`, `line-sensor` and `imu`, and `get_camera()` the `front-camera`.

## The camera

The camera, a \ref bitsim::sensors::DownwardCamera "DownwardCamera", needs a floor to look at
before the manager reads it. The robot tells it where it is. Each read takes an image of the floor,
`last_image()`, and the camera's values are the brightness of its pixels, from 0 to 1:

@code{.cpp}
auto camera = robot.get_camera();
camera->set_floor(std::make_shared<FloorImage>(floor));
...
const auto points = camera->line_points(camera->last_image());
@endcode

The floor of the example is white, with a dark line along x 5 cm to the left of the robot.

## A new type of sensor

A sensor of a new type derives from \ref bitsim::sensors::SensorBase "SensorBase", and its
`read_values()` measures. The example's `Speedometer` reads the speed of the chassis from Chrono. To
load it from a robot file, register a factory for its type before loading the robot. The factory
builds the sensor from its entry in the file and where it is mounted: the body, and the world
the simulated sensors measure:

@code{.cpp}
CHRONO_DiffDriveRobot::RobotSensorManager::register_type(
    "speedometer",
    [](const nlohmann::json &entry, std::shared_ptr<chrono::ChBody> chassis)
    {
        auto sensor = std::make_shared<Speedometer>(
            entry.value("name", bitsim::consts::INVALID_STR), chassis);
        sensor->init();
        return sensor;
    });
@endcode

The robot file of the third part, `robots/bitsim_diff_drive_robot_sensor_ring.json`, has the
sensors of the standard robot without its camera, a sonar on the left and one on the right, and a
`speedometer` read ten times a second. Loading a file with a type that has no factory is an error,
which names the type.

## Running the example

@code{.sh}
./sensor_manager
@endcode

## Output

@code
1. The sensors of the robot file
  name           type               backend       rate [Hz]   period [ms]
  FrontCamera    DownwardCamera     SIMULATION         20.0          50.0
  FrontSonar     UltrasonicSensor   SIMULATION         20.0          50.0
  IMU            IMUSensor          SIMULATION        100.0          10.0
  LineSensor     InfraredSensor     SIMULATION        100.0          10.0
  RearSonar      UltrasonicSensor   SIMULATION         20.0          50.0

2. Each sensor at its own rate
  t [ms]   read
     5.0   FrontCamera FrontSonar IMU LineSensor RearSonar
    15.0   IMU LineSensor
    25.0   IMU LineSensor
    35.0   IMU LineSensor
    45.0   IMU LineSensor
    55.0   FrontCamera FrontSonar IMU LineSensor RearSonar

  In 2 s, 400 steps of 5.0 ms:
  FrontCamera    40 reads
  FrontSonar     40 reads
  IMU           200 reads
  LineSensor    200 reads
  RearSonar      40 reads

  The last image of the FrontCamera, 160 x 120 pixels: the line is
    0.05 m to the left, 0.46 m ahead
    0.05 m to the left, 0.39 m ahead
    0.05 m to the left, 0.31 m ahead
    0.05 m to the left, 0.24 m ahead

3. More sensors, and a sensor of a new type
  name           type               backend       rate [Hz]   period [ms]
  FrontSonar     UltrasonicSensor   SIMULATION         20.0          50.0
  IMU            IMUSensor          SIMULATION        100.0          10.0
  LeftSonar      UltrasonicSensor   SIMULATION         20.0          50.0
  LineSensor     InfraredSensor     SIMULATION        100.0          10.0
  RearSonar      UltrasonicSensor   SIMULATION         20.0          50.0
  RightSonar     UltrasonicSensor   SIMULATION         20.0          50.0
  Speedometer    Speedometer        CHRONO             10.0         100.0

  Driving at 0.3 m/s towards the wall 3 m ahead
   t [s]   front [m]   rear [m]   left [m]   right [m]   speed [m/s]
     0.0       2.63       0.83       0.63       0.63         0.00
     0.5       2.57       0.88       0.63       0.63         0.21
     1.0       2.42       1.04       0.63       0.63         0.36
     1.5       2.23       1.22       0.63       0.63         0.38
     2.0       2.04       1.41       0.63       0.63         0.35
     2.5       1.88       1.58       0.63       0.63         0.32
     3.0       1.73       1.73       0.63       0.63         0.29
     3.5       1.58       1.88       0.63       0.63         0.29
     4.0       1.43       2.02       0.63       0.63         0.29
     4.5       1.28       2.17       0.63       0.63         0.30
     5.0       1.13       2.32       0.63       0.63         0.30
     5.5       1.04       2.41       0.63       0.63         0.09
     6.0       1.05       2.41       0.63       0.63         0.06
@endcode

**1.** The standard robot has five sensors, each with the rate of its entry in the robot file.

**2.** The simulation steps every 5 ms. The IMU and the line sensor are read on every second step,
every 10 ms, and the camera and the sonars on every tenth step, every 50 ms. In 2 s that is 200 and 40 reads.
The first read is on the first step, at 5 ms, when every sensor is due. The last image of the camera
finds the line 5 cm to the left, in the four bands of its image, from 24 cm to 46 cm ahead.

**3.** The robot with more sensors drives along a room 4 m long and 1.6 m wide. The front sonar
closes on the wall ahead at the robot's speed, and the rear sonar opens away from the wall behind.
The side sonars read 0.63 m all the way: the robot drives straight down the middle. The speedometer
shows the motors reach their speed in about a second, overshoot it a little, and stop after the
motors are told to at 5 s. Its readings are up to 100 ms old, since it is read ten times a second.
A program that needs fresher values gives the sensor a higher rate in the robot file.

## Things to try

1. Set the `update_rate` of the IMU to 0. How often is it read now?
2. Disable the rear sonar with `"enable": false` in the robot file. Which sensors does the second
   part read?
3. Write a sensor of your own type, for example a bump sensor that reads 1 when the chassis touches
   a wall, and register it.

## The code

\include sensor_manager.cpp
