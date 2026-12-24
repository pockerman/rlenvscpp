\page bitsim_examples bitsim examples

# bitsim examples

The examples go through the library in order, from its basic types to robots that run on real
hardware, and each section uses what the sections before it showed. They live in
`examples/<section>/<example>/` and are built with the library when `ENABLE_EXAMPLES` is `ON`; the
executable has the name of the example. Some need optional dependencies, and the page of each
example says which. See \ref bitsim_install for how to build bitsim.

With `ENABLE_TESTS=ON`, `ctest -L examples` runs every example that needs no hardware, no server and
no window, and checks that it finishes without an error.

## 1. Basics {#bitsim_examples_basics}

- \ref bitsim_example_basic_types

## 2. Frames and rotations {#bitsim_examples_frames}

Where things are, and which way they face.

- \ref bitsim_example_frames
- \ref bitsim_example_rotation_matrices
- \ref bitsim_example_visualising_rotations

## 3. Kinematics {#bitsim_examples_kinematics}

How the joints of an arm, or the wheels of a robot, move what they carry.

- \ref bitsim_example_forward_kinematics
- \ref bitsim_example_inverse_kinematics
- \ref bitsim_example_diff_drive_kinematics

## 4. Trajectories {#bitsim_examples_trajectories}

When to be where along a path.

- \ref bitsim_example_point_to_point

## 5. Mapping and motion planning {#bitsim_examples_planning}

Building a map of the obstacles from range scans, then finding a path that avoids them.

- \ref bitsim_example_occupancy_mapping
- \ref bitsim_example_grid_planning
- \ref bitsim_example_adaptive_mesh_planning
- \ref bitsim_example_rrt
- \ref bitsim_example_potential_field
- \ref bitsim_example_harmonic_potential

## 6. Sensors and actuators {#bitsim_examples_sensors_actuators}

What a robot measures with, and what it moves with.

- \ref bitsim_example_chrono_ultrasonic_sensor
- \ref bitsim_example_sensor_manager
- \ref bitsim_example_pinhole_camera
- \ref bitsim_example_chrono_lidar_mapping
- \ref bitsim_example_bldc_motor
- \ref bitsim_example_battery_powered_motors
- \ref bitsim_example_servo_steering

## 7. Simulation {#bitsim_examples_simulation}

Simulating bodies and robots with Chrono. These need bitsim built with `ENABLE_CHRONO=ON`.

- \ref bitsim_example_chrono_rigid_body
- \ref bitsim_example_chrono_rigid_body_simulation
- \ref bitsim_example_chrono_diff_drive
- \ref bitsim_example_line_following_infrared_sonar

## 8. State estimation {#bitsim_examples_estimation}

What a robot can work out about itself from its sensors.

- \ref bitsim_example_imu_heading
- \ref bitsim_example_magnetometer_heading
- \ref bitsim_example_gps_odometry_fusion
- \ref bitsim_example_wheel_odometry
- \ref bitsim_example_kalman_filter
- \ref bitsim_example_extended_kalman_filter
- \ref bitsim_example_ekf_sensor_fusion
- \ref bitsim_example_ekf_sensor_fusion_mqtt
- \ref bitsim_example_ekf_slam
- \ref bitsim_example_ekf_slam_data_association
- \ref bitsim_example_monte_carlo_localization

## 9. Hardware in the loop {#bitsim_examples_hil}

Real boards and sensors, and the simulated robot with real parts: motors on a board, a camera on
a Raspberry Pi. Then the controller leaves the simulation: the same application runs the simulated
robot and, on a Raspberry Pi, the real one.

- \ref bitsim_example_arduino_usb
- \ref bitsim_example_arduino_wifi
- \ref bitsim_example_mqtt_ultrasonic_sensor
- \ref bitsim_example_mqtt_camera
- \ref bitsim_example_real_dc_motors
- \ref bitsim_example_pi_camera_line_following
- \ref bitsim_example_sim_to_board_line_following

## 10. Control {#bitsim_examples_control}

- \ref bitsim_example_quadrotor_dynamics
- \ref bitsim_example_quadrotor_rc_simulation
- \ref bitsim_example_fixed_wing_flight
- \ref bitsim_example_cart_pole_lqr_mpc
- \ref bitsim_example_quadrotor_lqr
- \ref bitsim_example_planar_quadrotor
- \ref bitsim_example_diff_drive_mpc
- \ref bitsim_example_fixed_wing_lqr_mpc

## 11. Parallel computing {#bitsim_examples_parallel}

Running independent work on all the cores, and passing data between threads.

- \ref bitsim_example_thread_pool_basics
- \ref bitsim_example_producer_consumer
- \ref bitsim_example_parallel_monte_carlo

## 12. Distributed simulation {#bitsim_examples_distributed}

Robots simulated by separate participants, threads or processes on several machines, that tell
each other where their robots are; in lockstep, or keeping pace with the wall clock and with real
robots.

- \ref bitsim_example_distributed_robots
- \ref bitsim_example_distributed_chrono_robots
- \ref bitsim_example_hardware_in_the_loop_sync

## 13. Co-simulation {#bitsim_examples_cosim}

Coupled subsystems, each with its own solver, that meet every macro step to exchange forces and
motions: loosely, or tightly, repeating a step until they agree. The subsystems can be threads, or
processes on several machines.

- \ref bitsim_example_two_mass_oscillator
- \ref bitsim_example_distributed_towing

## 14. Finite elements {#bitsim_examples_fem}

Solving partial differential equations on a mesh, refined where the solution needs it.

- \ref bitsim_example_heat_conduction

## 15. The robot's software stack {#bitsim_examples_software_stack}

The robot's software apart from where it runs: an application that sees the robot only through its
interface, its sensors and a clock, run first on an ideal computer and then on a simulated one,
with tasks that take time, processes, cores and clocks of their own.

The examples build on each other; read them in order:

1. \ref bitsim_example_first_robot_app. A robot application on the Chrono robot, on an ideal
   computer, where nothing takes time.
2. \ref bitsim_example_task_scheduling. The computer takes time: three tasks share one core, and
   their priorities decide when each answers.
3. \ref bitsim_example_processes_and_policies. The same tasks placed as on a robot, in processes
   with executors and scheduling policies, on one core and then two.
4. \ref bitsim_example_messages_and_clocks. Data passes between the tasks: messages on topics,
   which take time and carry stamps, tasks woken by messages, and a clock for each process.
5. \ref bitsim_example_multi_rate_sensors. The robot at both ends of the chain: sensor tasks at
   200, 50 and 10 Hz read the Chrono robot, an estimator and a controller drive it, and a motor
   driver applies each command.
6. \ref bitsim_example_processes_and_messages. The same stack in processes, on one core and then
   two: what each crossing costs, and what it changes in what the tasks read.
7. \ref bitsim_example_cpu_overload. A mapper shares the core: which deadlines are missed first,
   how priorities and the scheduling policy decide it, and what the robot feels.
8. \ref bitsim_example_end_to_end_latency. A stack from stack files, and a chain of topics from
   the IMU to the motors: how long a reading takes to reach them, and how old the data they act on
   is, with the controller sampling, phased and woken by every pose.
9. \ref bitsim_example_clock_sync. A camera on a computer of its own, whose clock is behind the
   robot's and drifts: what it does to data paired by stamp, and NTP over topics to put it right.
10. \ref bitsim_example_navigation_stack. A navigation application, written for a Runner, on the
    stack as tasks: a mission across the warehouse on the ideal computer, on one core, with a slow
    scan, and in threads, the four runs at once.

## The robotics course {#bitsim_examples_course}

The lessons of the robotics course are examples of the sections above. In the order of the course:

1. \ref bitsim_example_frames
2. \ref bitsim_example_rotation_matrices
3. \ref bitsim_example_forward_kinematics
4. \ref bitsim_example_inverse_kinematics
5. \ref bitsim_example_bldc_motor
6. \ref bitsim_example_real_dc_motors
7. \ref bitsim_example_pi_camera_line_following
8. \ref bitsim_example_line_following_infrared_sonar
9. \ref bitsim_example_imu_heading
10. \ref bitsim_example_wheel_odometry
