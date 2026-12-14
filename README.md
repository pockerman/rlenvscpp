<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="doc/logo/bitsim_logo_dark.svg">
    <img src="doc/logo/bitsim_logo.svg" alt="bitsim" width="380">
  </picture>
</p>

[![Build bitsim](https://github.com/pockerman/bitsim/actions/workflows/build.yml/badge.svg)](https://github.com/pockerman/bitsim/actions/workflows/build.yml) [![Release](https://github.com/pockerman/bitsim/actions/workflows/release.yml/badge.svg)](https://github.com/pockerman/bitsim/actions/workflows/release.yml) [![pages-build-deployment](https://github.com/pockerman/bitsim/actions/workflows/pages/pages-build-deployment/badge.svg)](https://github.com/pockerman/bitsim/actions/workflows/pages/pages-build-deployment)

```bitsim``` is a C++20 library to model, simulate, estimate and control robots, from the maths of
frames and kinematics to a simulated robot that drives with real motors and a real camera. The
documentation is <a href="https://pockerman.github.io/bitsim_bitrl_docs/index.html">here</a>.
Reinforcement learning, its environments included, is in
<a href="https://github.com/pockerman/bitrl">bitrl</a>, which builds on bitsim.

<table>
  <tr>
    <td width="50%"><img src="examples/07_simulation/line_following_infrared_sonar/line_following_infrared_sonar_lap.gif" alt="A simulated robot following a line"></td>
    <td width="50%"><img src="examples/08_state_estimation/ekf_sensor_fusion/ekf_sensor_fusion_lap.gif" alt="An extended Kalman filter fusing the robot's sensors"></td>
  </tr>
  <tr>
    <td>A differential drive robot in Chrono follows a line with its infrared elements and drives around boxes it hears with its ultrasonic sensor. <a href="examples/07_simulation/line_following_infrared_sonar/line_following_infrared_sonar.md">Example</a></td>
    <td>An extended Kalman filter fuses the encoders, the IMU, the infrared elements, the camera and two sonars: odometry (magenta) drifts, the filter (cyan) stays on the true path (yellow). <a href="examples/08_state_estimation/ekf_sensor_fusion/ekf_sensor_fusion.md">Example</a></td>
  </tr>
  <tr>
    <td><img src="examples/09_hardware_in_the_loop/pi_camera_line_following/pi_camera_line_following_lap.gif" alt="Line following with a camera on a Raspberry Pi"></td>
    <td><img src="examples/10_control/quadrotor_rc_simulation/quadrotor_rc_simulation_flight.gif" alt="A simulated quadrotor flown with RC sticks"></td>
  </tr>
  <tr>
    <td>Hardware in the loop: the simulated robot follows the line with the frames of a real camera on a Raspberry Pi, streamed over HTTP. <a href="examples/09_hardware_in_the_loop/pi_camera_line_following/pi_camera_line_following.md">Example</a></td>
    <td>A quadrotor flown from the laptop's keyboard with RC stick commands, through an angle mode flight controller. <a href="examples/10_control/quadrotor_rc_simulation/quadrotor_rc_simulation.md">Example</a></td>
  </tr>
  <tr>
    <td><img src="examples/03_kinematics/inverse_kinematics/inverse_kinematics_line.gif" alt="An arm following a straight line with inverse kinematics"></td>
    <td><img src="examples/05_motion_planning/rrt/rrt_planning.gif" alt="A rapidly exploring random tree planning a path"></td>
  </tr>
  <tr>
    <td>A three joint arm in Chrono moves its tip along a straight line, with the joint angles from inverse kinematics at every step; the grey arms are the other solutions for the same point. <a href="examples/03_kinematics/inverse_kinematics/inverse_kinematics.md">Example</a></td>
    <td>A rapidly exploring random tree plans across a warehouse; its path is shortened and compared with A* on an occupancy grid. <a href="examples/05_motion_planning/rrt/rrt.md">Example</a></td>
  </tr>
  <tr>
    <td><img src="examples/05_motion_planning/grid_planning/grid_planning_theta_star.gif" alt="Theta* planning a path at any angle on an occupancy grid"></td>
    <td><img src="examples/08_state_estimation/ekf_slam/ekf_slam_map.png" alt="EKF-SLAM mapping posts while dead reckoning drifts"></td>
  </tr>
  <tr>
    <td>Grid planners side by side on one warehouse: breadth-first search, Dijkstra, A* and, here, Theta*, whose path leaves the grid and cuts across at any angle. <a href="examples/05_motion_planning/grid_planning/grid_planning.md">Example</a></td>
    <td>EKF-SLAM maps the posts of a warehouse from range and bearing sightings while working out where the robot is: dead reckoning (red) drifts through the wall, SLAM (blue) stays on the true path (green). <a href="examples/08_state_estimation/ekf_slam/ekf_slam.md">Example</a></td>
  </tr>
  <tr>
    <td><img src="examples/05_motion_planning/adaptive_mesh_planning/adaptive_mesh_planning_mesh.gif" alt="A mesh refined only along the edges of the obstacles"></td>
    <td><img src="examples/05_motion_planning/adaptive_mesh_planning/adaptive_mesh_planning_theta_star.gif" alt="Theta* planning a path on the adaptive mesh"></td>
  </tr>
  <tr>
    <td>An adaptive mesh of the warehouse: starting from 1 m elements, each obstacle refines only those its edge passes through, down to 12.5 cm, so the open floor stays coarse: 556 elements to a uniform grid's 2,560. <a href="examples/05_motion_planning/adaptive_mesh_planning/adaptive_mesh_planning.md">Example</a></td>
    <td>Theta* on the adaptive mesh: across the open floor it expands whole 50 cm elements, and finds a 10.37 m path with 160 of them, against 726 cells on the fine grid. <a href="examples/05_motion_planning/adaptive_mesh_planning/adaptive_mesh_planning.md">Example</a></td>
  </tr>
  <tr>
    <td colspan="2" align="center"><img src="examples/08_state_estimation/monte_carlo_localization/monte_carlo_localization.gif" alt="A particle filter finding a robot in the warehouse from range scans, starting from anywhere"></td>
  </tr>
  <tr>
    <td colspan="2">Monte Carlo localisation: a robot switched on somewhere in the warehouse, with odometry and 12 range beams, does not know where it is. A particle filter starts with particles all over the floor; the scans leave the few places that look alike, then only the right one. <a href="examples/08_state_estimation/monte_carlo_localization/monte_carlo_localization.md">Example</a></td>
  </tr>
  <tr>
    <td colspan="2" align="center"><img src="examples/10_control/fixed_wing_flight/fixed_wing_flight_takeoff_landing.gif" alt="A fixed wing aircraft taking off and landing under its autopilot"></td>
  </tr>
  <tr>
    <td colspan="2">A fixed wing aircraft with a 6-DOF aerodynamic model takes off, flies a circuit of waypoints under an autopilot designed from its linearised dynamics, and lands on the glide slope with a flare and braking; the takeoff and the landing are shown at twice real speed. <a href="examples/10_control/fixed_wing_flight/fixed_wing_flight.md">Example</a></td>
  </tr>
</table>

## What is in it

| Area | What bitsim has |
| ---- | -------------- |
| Frames and kinematics | rotations, frames, Denavit–Hartenberg forward and inverse kinematics of planar and spatial arms, differential drive kinematics |
| Dynamics | differential drive, bicycle and quadrotor models with their Jacobians, a 6-DOF fixed wing aircraft with its landing gear, its trim and its flight modes, a double pendulum |
| Trajectories and planning | time scaling; paths of straight segments; on occupancy grids breadth-first search, Dijkstra, A* and any-angle Theta*, and the same on an adaptive mesh refined only near the obstacles; harmonic potentials, with no local minima, from Laplace's equation on that mesh; RRT; a world of box obstacles that both kinds of planner share |
| Meshes | 2D meshes of quadrilateral elements, with their nodes, neighbours and point location, on which the occupancy grids are built; local refinement and coarsening, kept 2:1 balanced, with hanging nodes and fields carried across |
| Finite elements | bilinear elements on the meshes, refined or not, with Gauss quadrature and hanging-node constraints; the diffusion-reaction equation, steady heat conduction among others, with Dirichlet and Neumann sides |
| Mapping | occupancy grids built from range scans, each cell the probability that it is occupied; landmark maps built with EKF-SLAM, with landmark ids or by data association on the Mahalanobis distance |
| Sensors | ultrasonic, infrared reflectance, IMU, a 2D lidar, a downward camera, MJPEG camera streams and wheel encoders, each simulated or real over MQTT (the lidar simulated only, for now); a magnetometer with the hard and soft iron of the robot it is on, and a GPS receiver in latitude and longitude, with its slow drift, latency and outages, simulated |
| Actuators and boards | DC and BLDC motors, battery packs whose voltage sags and falls as they drain, and the H-bridge drivers between them and the motors; Arduino boards over USB, WiFi and MQTT, RC links |
| Simulation | robots and rigid bodies in <a href="https://projectchrono.org/">Project Chrono</a>, drawn with Irrlicht |
| Parallel and distributed | a thread pool and parallel loops; robots simulated by participants in several processes, in lockstep or keeping pace with real robots; co-simulation of coupled subsystems, loose or strong, in one process or several |
| Estimation | odometry, gyro heading, magnetometer calibration and heading, GPS fixes in the EKF, Kalman and extended Kalman filters, a filter that fuses every sensor of the robot, a particle filter for beliefs with many peaks, such as a robot that does not know where it starts |
| Control | PID controllers, with limits, anti-windup and feedforward, a line follower, a quadrotor flight controller, a fixed wing autopilot that takes off, flies waypoints and lands |
| Robot applications | one application, run by the same runner, drives the robot in the simulation and on a board with real motors and a real camera |
| ROS 2 | [bitsim_ros2](https://github.com/pockerman/bitsim_ros2), a separate package, runs a bitsim robot as a ROS 2 simulator: `cmd_vel` in; odometry, TF, sensors and `/clock` out |

A real sensor or motor and its simulated twin have the same interface, so the code that drives a
simulated robot drives a real one too.

## Examples

The examples go through the library in order, from its basic types to robots on real hardware:
frames and rotations, kinematics, trajectories, mapping and motion planning, sensors and actuators,
simulation, state estimation, hardware in the loop, control, parallel computing, distributed
simulation and co-simulation. They are listed in [examples/examples.md](examples/examples.md), and each has a page that explains it.

## Build

Ubuntu 24.04 is the reference platform. ``ci/install_deps.sh`` installs the dependencies and
``ci/build_chrono.sh <prefix>`` builds the supported Project Chrono commit.
The full instructions are in [doc/install.md](doc/install.md).

```
cmake -B build -DCMAKE_BUILD_TYPE=Release -DENABLE_TESTS=ON
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
```

``--parallel`` with no number runs as many compilers as it likes. Each file that includes Chrono or
Irrlicht takes 1 to 1.5 GB to compile, so on a machine with 16 GB give it a number, ``4`` or fewer.

| Option | Default | Description |
| ------ | ------- | ----------- |
| ``ENABLE_CHRONO`` | ``ON`` | Project Chrono simulation. Add ``-DCMAKE_PREFIX_PATH=<prefix>`` for a non-system install |
| ``ENABLE_MQTT`` | ``ON`` | Paho MQTT support |
| ``ENABLE_OPENCV`` | ``ON`` | OpenCV support |
| ``ENABLE_EXAMPLES`` | ``ON`` | Build the examples |
| ``ENABLE_TESTS`` | ``OFF`` | Build the tests |
| ``BITSIM_IRRLICHT`` | ``ON`` | Irrlicht visualization. Requires ``ENABLE_CHRONO`` |
| ``BITSIM_LOG`` | ``ON`` | Compile in the library's log messages. Their level is set at run time, see [logging](doc/install.md#logging-bitsim_install_logging) |
| ``BITSIM_WERROR`` | ``OFF`` | Treat warnings as errors in Debug builds |
| ``BITSIM_SANITIZE`` | ``OFF`` | Build with AddressSanitizer and UndefinedBehaviorSanitizer |
| ``BITSIM_PYTHON`` | ``OFF`` | Build the Python module, see below |

With ``ENABLE_TESTS=ON``, ``ctest -L examples`` runs every example that needs no hardware, server
or window.

### Python

``pip install .`` builds the core of bitsim, without Chrono, OpenCV or MQTT, into the Python
module ``bitsim``: the dynamics, control, estimation, planning, trajectory and actuator classes,
with NumPy arrays for vectors and matrices. See [python/README.md](python/README.md).

## Contributing

Commits follow [Conventional Commits](https://www.conventionalcommits.org/en/v1.0.0/) and
releases are made from them automatically. See [CONTRIBUTING.md](CONTRIBUTING.md).
