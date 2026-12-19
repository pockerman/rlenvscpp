# bitsim for Python

Python bindings of [bitsim](https://github.com/pockerman/bitsim)'s core, made with pybind11:
the same C++ models, controllers, estimators and planners, called from Python. Vectors and
matrices go in and come out as NumPy arrays.

| module | what is in it |
|---|---|
| `bitsim.dynamics` | quadrotor; fixed-wing aircraft with trim, linear model and flight modes; cart-pole; differential drive; kinematic bicycle |
| `bitsim.control` | PID; LQR and the Riccati solvers; linear MPC; the quadrotor mixer and angle-mode flight controller; the fixed-wing autopilot and its take-off-to-landing mission |
| `bitsim.estimation` | wheel odometry; heading from a gyro; magnetometer calibration and heading; the linear Kalman filter; the extended Kalman filter of a `DiffDriveKinematics`, with an observation model of Python functions; the EKF of a differential-drive robot; EKF-SLAM |
| `bitsim.mesh` | meshes of quadrilateral elements: their nodes, neighbours and point location, and local refinement and coarsening; the planning grids are built on them |
| `bitsim.fem` | finite elements on a mesh: Gauss quadrature, hanging-node constraints, and the diffusion-reaction equation, steady heat conduction among others |
| `bitsim.planning` | occupancy and probability grids, and adaptive occupancy maps on a mesh; A*, BFS and Theta* on either; harmonic potentials, with the finite elements; RRT; potential fields over a box world |
| `bitsim.worlds` | the box world: a rectangle with box obstacles, a start and a goal, that builds the grids and maps the planners search, tests points for a sampling planner and ray-casts the ranges a sensor measures |
| `bitsim.geometry` | rotation matrices: the elementary rotations, their checks, and yaw, pitch and roll; straight segments and paths in the plane; WGS84 latitude, longitude and altitude, and east, north and up from a place |
| `bitsim.trajectory` | cubic, quintic and trapezoidal time scaling; the rounded-rectangle track |
| `bitsim.sensors` | a simulated magnetometer, with the hard and soft iron of the robot it is on; a simulated GPS receiver |
| `bitsim.actuators` | a simulated DC gear motor with its speed controller, on an ideal supply or on a battery through an H-bridge driver; battery packs; a BLDC motor |
| `bitsim.random` | the C++ `std::mt19937` and its normal and uniform distributions, so that a Python program draws the numbers a C++ one draws |
| `bitsim.printing` | the labelled lines the C++ examples print, `print_title`, `print_number` and so on, in plain Python |

`help(bitsim.dynamics.FixedWingDynamics)` and the like describe each class.

## Install

From a checkout of bitsim:

```bash
pip install .
```

This builds bitsim without Chrono, OpenCV or MQTT, and links it into the module. You need what
the core of bitsim needs: a C++20 compiler, CMake 3.22 or later, Boost, Eigen and spdlog. On
Ubuntu, `sudo apt-get install build-essential cmake libboost-dev libeigen3-dev libspdlog-dev`.
On Alpine, `apk add build-base cmake boost-dev eigen-dev spdlog-dev`.

Each compile job needs about 1 GB of memory. On a small machine, limit the jobs:
`CMAKE_BUILD_PARALLEL_LEVEL=2 pip install .`

## A first look

A fixed-wing aircraft, the Aerosonde UAV, trimmed for level flight at 25 m/s, then turned onto
east, climbed 20 m and slowed down by the autopilot:

```python
import math
from bitsim.control import FixedWingAutopilot, FixedWingCommands
from bitsim.dynamics import FixedWingDynamics, FixedWingParameters, flight_modes, linearise

p = FixedWingParameters.aerosonde()
autopilot = FixedWingAutopilot(p)              # trims at 25 m/s and designs its gains
aircraft = FixedWingDynamics(p, autopilot.trim.state)

for mode in flight_modes(linearise(p, autopilot.trim)):
    print(f"{mode.name:13s} {mode.natural_frequency:6.2f} rad/s  damping {mode.damping:5.2f}")

commands = FixedWingCommands(airspeed=20.0, altitude=120.0, course=math.pi / 2)
for _ in range(4000):                          # 40 s
    aircraft.step(autopilot.update(aircraft, commands, 0.01), 0.01)
print(f"course {math.degrees(aircraft.course):.1f} deg, altitude {aircraft.altitude:.1f} m, "
      f"airspeed {aircraft.airspeed:.1f} m/s")
```

A quadrotor that hovers on its flight controller, then rolls right with half the roll stick:

```python
from bitsim.control import QuadrotorFlightController, RCCommand
from bitsim.dynamics import QuadrotorDynamics, QuadrotorDynamicsConfig

config = QuadrotorDynamicsConfig(mass=0.468, l=0.225, k_1=2.98e-6, k_2=1.14e-7,
                                 Jx=4.856e-3, Jy=4.856e-3, Jz=8.801e-3, dt=0.001, drag=0.25)
quad = QuadrotorDynamics(config)               # or a state: {"z": 1.0} or 12 numbers
controller = QuadrotorFlightController(config)
stick = RCCommand(throttle=controller.hover_throttle, roll=0.5, armed=True)
for _ in range(1000):                          # 1 s
    quad.integrate(controller.rotor_speeds(stick, quad))
print(quad.euler_angles, quad.position)
```

## Examples

Thirteen of bitsim's examples have a Python version next to the C++ one, `examples/<section>/<name>/<name>.py`:
rotation_matrices, diff_drive_kinematics, grid_planning, occupancy_mapping, potential_field, rrt, ekf_slam,
ekf_slam_data_association, kalman_filter, extended_kalman_filter, quadrotor_dynamics,
cart_pole_lqr_mpc and fixed_wing_lqr_mpc. Each prints what its C++ version prints; those with
noise draw it with `bitsim.random`, as the C++ ones draw it. `ci/run_python_examples.sh` runs
them all.

## What is not here

What needs Chrono, OpenCV or MQTT: the Chrono robots and their sensors, the cameras, the
distributed simulation and co-simulation, the arm kinematics and the rotation helpers, which are
written with Chrono's types. Also the generic `KalmanFilter` and `ExtendedKalmanFilter`
templates, which take C++ model types; their uses in bitsim, `DiffDriveEKF` and `EKFSlam`, are
here.

## Develop

```bash
cmake -B build-py -DBITSIM_PYTHON=ON -DENABLE_CHRONO=OFF -DENABLE_OPENCV=OFF -DENABLE_MQTT=OFF \
      -DENABLE_EXAMPLES=OFF -Dpybind11_DIR=$(python -m pybind11 --cmakedir)
cmake --build build-py -j2               # puts _bitsim*.so into python/bitsim/
PYTHONPATH=python python -m pytest python/tests
```

The bindings are in `python/src`, one file per module of bitsim; `python/bitsim` is the package.
