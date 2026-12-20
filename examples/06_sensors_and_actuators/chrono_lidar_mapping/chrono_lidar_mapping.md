\page bitsim_example_chrono_lidar_mapping Mapping a warehouse with a lidar

The differential drive robot of bitsim carries a 2D lidar on top. It drives a tour of the warehouse
of the planning examples, built in Chrono, and folds every scan into an occupancy grid. It builds
two maps: one placed with where the robot really is, and one with where its wheel odometry thinks
it is.

![The map filling in as the robot tours the warehouse](chrono_lidar_mapping_tour.gif)

## What you need

bitsim built with Chrono; see \ref bitsim_install.

## The lidar

\ref bitsim::sensors::LidarSensor "LidarSensor" is a 2D scanning lidar, like an RPLidar A1 or C1.
Each read is one scan of `n_beams` ranges, spread evenly over `field_of_view` degrees about `yaw`.
Beam `i` points `angle(i)` radians from the robot's x axis, counter-clockwise; `bearings()` gives
all the angles. The readings mean:

- a beam that strikes something reads its distance, from `min_range` to `max_range`;
- a beam that strikes nothing reads `max_range`;
- a beam with no valid return reads 0. Either the return was lost, or what it struck was closer
  than `min_range`. `is_valid()` tells them apart, and a mapper skips these beams.

Its backend, \ref bitsim::sensors::backends::SIM_LidarBackend "SIM_LidarBackend", casts one
ray per beam into its world, here the Chrono world. The rays pass through the body the lidar sits on, so it can be
mounted inside the chassis outline. The wheels are other bodies, though, and would block the rays,
so the lidar sits above them. Optionally it adds normal noise to each range and loses a fraction of
the returns, from a seeded generator so that runs repeat.

The robot file `robots/bitsim_diff_drive_robot_lidar.json` is bitsim's robot with a lidar entry:

@code{.json}
"lidar": {
  "type": "lidar",
  "name": "Lidar",
  "backend": "SIMULATION",
  "frame_pos": [0.1, 0.0, 0.075],
  "n_beams": 360,
  "field_of_view": 360.0,
  "min_range": 0.15,
  "max_range": 12.0,
  "update_rate": 10.0,
  "range_noise": 0.01,
  "dropout": 0.0,
  "seed": 7
}
@endcode

The robot's `get_lidar()` returns it, and its sensor manager reads it ten times a second.

## The program

The robot is driven by an application of bitsim's runtime, as in
\ref bitsim_example_sim_to_board_line_following. The application does three things:

1. **The tour.** Theta* plans paths on the known warehouse, see \ref bitsim_example_grid_planning,
   between places from which the lidar sees every shelf. The paths keep the axle 0.33 m from
   obstacles, so the robot passes the 0.8 m door.
2. **Driving.** At every step, 20 times a second, the application steers along the tour with pure
   pursuit. It uses where the robot really is, because this example is about mapping, not
   localisation.
3. **Mapping.** When the sensor manager has read the lidar, the application folds the scan's valid
   beams into two
   \ref bitsim::planning::ProbabilityGrid "ProbabilityGrid"s, with 5 cm cells, at the lidar's pose
   of that moment:
   - the **true pose** of the robot, which only a simulation knows;
   - the pose from **wheel odometry**, see \ref bitsim_example_wheel_odometry. The odometry counts
     the same encoder angles as the robot's own, but with the small calibration errors of a real
     robot: it takes the wheel radius for 1 % less and the axle for 2 % longer than they are.

The program builds the warehouse in Chrono before the first step. Chrono takes bodies into its
collision system at that first step; a body added later is not seen by the lidar until it joins
it, with `system.GetCollisionSystem()->BindItem(body)`. Before the first step no beam has a
return, so the scan read at the very start adds nothing to the maps.

## Running the example

@code{.sh}
./chrono_lidar_mapping                  # the whole tour, about 70 s of simulated time
./chrono_lidar_mapping --render         # watch it in a window, in real time
./chrono_lidar_mapping --time-limit 10  # the first 10 s
./chrono_lidar_mapping --frames frames  # also a picture of the map every second
@endcode

`--render` needs bitsim built with Irrlicht. The window shows the warehouse, the tour in red on the
floor, and a green ray to every second beam of the lidar's last scan that struck something. The
mouse moves the camera, and closing the window ends the run. The simulation is paced to real time,
or runs as fast as the computer can when that is slower; the maps come out the same either way.

![The warehouse in the window: the tour in red, the lidar's last scan in green](chrono_lidar_mapping_window.png)

## Output

@code
Lidar: 360 beams, 10 scans a second, 0.15 to 12 m, mounted 0.2 m ahead of the axle
Tour: 507 points

Drove for 71.60 s and took 717 scans, the whole tour
Odometry error at the end: 0.63 m, 7.78 deg

Map            occupied cells   of them on an obstacle   free cells   of them on an obstacle
true pose                1786              1786 (100.00 %)        13529           0
odometry                 2007              1178 (58.69 %)        14132        1463

Wrote chrono_lidar_mapping_truth.ppm and chrono_lidar_mapping_odometry.ppm, and 72 frames in frames
@endcode

The program writes the maps as pictures: black occupied, white free, grey never seen, and the path
in red.

| ![The map at the true pose](chrono_lidar_mapping_truth.png) | ![The map at the odometry's pose](chrono_lidar_mapping_odometry.png) |
|:--:|:--:|
| At the true pose: every cell the map believes occupied is on a wall or a shelf, and none it believes free is. | At the odometry's pose: by the end the odometry is 0.63 m and 8 degrees off. Each wall is drawn again wherever the robot thought it was, and the two rooms are turned against each other. |

The lidar itself is as good in both maps. What spoils the second map is where the scans were put.
Small calibration errors are enough: an axle 2 % too long turns every heading change 2 % short, and
the error grows with every turn. This is why a robot that maps must also localise against the map
it builds, which is SLAM. \ref bitsim_example_ekf_slam does it for landmarks; with a lidar, scan
matching does it for grids.

## Things to try

- Turn up the lidar's `range_noise`, or its `dropout`, in the robot file.
- Set `WHEEL_RADIUS_ERROR` and `AXLE_LENGTH_ERROR` to 1: the odometry is then exact, because
  nothing slips on Chrono's flat floor, and both maps are the same.
- Cut the lidar to a 180 degree `field_of_view` facing ahead, and see which faces the tour misses.

## The code

\include chrono_lidar_mapping.cpp
