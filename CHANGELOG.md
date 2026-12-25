# Changelog

## [22.1.0](https://github.com/pockerman/bitsim/compare/v22.0.0...v22.1.0) (2026-12-25)


### Features

* **runtime:** a DiffDriveApp on the stack as tasks, and the navigation_stack example ([#431](https://github.com/pockerman/bitsim/issues/431)) ([5efea23](https://github.com/pockerman/bitsim/commit/5efea23c5b37da38ea5b08440d38b9c8967a760e))

## [22.0.0](https://github.com/pockerman/bitsim/compare/v21.2.0...v22.0.0) (2026-12-24)


### ⚠ BREAKING CHANGES

* **runtime:** clock correction, and NTP style synchronisation over topics ([#429](https://github.com/pockerman/bitsim/issues/429))

### Features

* **runtime:** clock correction, and NTP style synchronisation over topics ([#429](https://github.com/pockerman/bitsim/issues/429)) ([eb36221](https://github.com/pockerman/bitsim/commit/eb36221892b9deb9df61d2c639b2809e8dc17c85))

## [21.2.0](https://github.com/pockerman/bitsim/compare/v21.1.0...v21.2.0) (2026-12-23)


### Features

* **runtime:** chains with end-to-end latency and data age; a Gantt chart of the trace ([#427](https://github.com/pockerman/bitsim/issues/427)) ([0091f58](https://github.com/pockerman/bitsim/commit/0091f58caf70247d6e22bde3941f2cf7c82f4aa7))

## [21.1.0](https://github.com/pockerman/bitsim/compare/v21.0.0...v21.1.0) (2026-12-23)


### Features

* **runtime:** stack files, a task registry and the ideal switch ([#425](https://github.com/pockerman/bitsim/issues/425)) ([c025192](https://github.com/pockerman/bitsim/commit/c02519289847ecdd7c852305a6a16e931d7e4bcd))

## [21.0.0](https://github.com/pockerman/bitsim/compare/v20.2.0...v21.0.0) (2026-12-22)


### ⚠ BREAKING CHANGES

* **examples:** cpu_overload, and the commands in bitsim::control::cmds ([#421](https://github.com/pockerman/bitsim/issues/421))

### Features

* **examples:** cpu_overload, and the commands in bitsim::control::cmds ([#421](https://github.com/pockerman/bitsim/issues/421)) ([b18a3e5](https://github.com/pockerman/bitsim/commit/b18a3e52303b46e1c71a3fbb80fbcc16677040a3))

## [20.2.0](https://github.com/pockerman/bitsim/compare/v20.1.1...v20.2.0) (2026-12-22)


### Features

* **examples:** processes_and_messages, the robot's stack in processes on one core and two ([#417](https://github.com/pockerman/bitsim/issues/417)) ([46b5f2a](https://github.com/pockerman/bitsim/commit/46b5f2ac22732dee0cb898d043e787ae69f97202))

## [20.1.1](https://github.com/pockerman/bitsim/compare/v20.1.0...v20.1.1) (2026-12-21)


### Refactoring

* **worlds:** the Chrono system and the ground in one place ([#415](https://github.com/pockerman/bitsim/issues/415)) ([41574d7](https://github.com/pockerman/bitsim/commit/41574d77c2e5e1710d397161cad7a849e3990ac7))

## [20.1.0](https://github.com/pockerman/bitsim/compare/v20.0.0...v20.1.0) (2026-12-21)


### Features

* **runtime:** the robot in the stack simulation: a plant, sensor tasks and the motor driver ([#412](https://github.com/pockerman/bitsim/issues/412)) ([9e6fbb5](https://github.com/pockerman/bitsim/commit/9e6fbb5fa38f4567ac0050b2f379a70cde7f857b))

## [20.0.0](https://github.com/pockerman/bitsim/compare/v19.0.0...v20.0.0) (2026-12-21)


### ⚠ BREAKING CHANGES

* **runtime:** topics, messages, triggered tasks and a clock per process in StackSimulation ([#410](https://github.com/pockerman/bitsim/issues/410))

### Features

* **runtime:** topics, messages, triggered tasks and a clock per process in StackSimulation ([#410](https://github.com/pockerman/bitsim/issues/410)) ([17de8a6](https://github.com/pockerman/bitsim/commit/17de8a6feace8543290c7eb1f4918b01c6c46c4c))

## [19.0.0](https://github.com/pockerman/bitsim/compare/v18.2.0...v19.0.0) (2026-12-20)


### ⚠ BREAKING CHANGES

* **runtime:** processes, executors, the NORMAL policy and several cores in StackSimulation ([#408](https://github.com/pockerman/bitsim/issues/408))

### Features

* **runtime:** processes, executors, the NORMAL policy and several cores in StackSimulation ([#408](https://github.com/pockerman/bitsim/issues/408)) ([0075c44](https://github.com/pockerman/bitsim/commit/0075c44cde31fd515560a85d4f166457680d3e18))

## [18.2.0](https://github.com/pockerman/bitsim/compare/v18.1.0...v18.2.0) (2026-12-20)


### Features

* **runtime:** StackSimulation, periodic tasks on a core scheduled FIFO or round-robin ([#405](https://github.com/pockerman/bitsim/issues/405)) ([7f620e1](https://github.com/pockerman/bitsim/commit/7f620e15b0e529934dd16d085c388e371faf6275))

## [18.1.0](https://github.com/pockerman/bitsim/compare/v18.0.0...v18.1.0) (2026-12-20)


### Features

* **examples:** first_robot_app shows the run in a window, with its ticks, clocks, sensor reads and decisions ([#403](https://github.com/pockerman/bitsim/issues/403)) ([2f74bff](https://github.com/pockerman/bitsim/commit/2f74bff8436a44ec12a9a67b94eb6bc27d613ca0))

## [18.0.0](https://github.com/pockerman/bitsim/compare/v17.0.0...v18.0.0) (2026-12-20)


### ⚠ BREAKING CHANGES

* **sensors:** simulated sensors measure a world; the Chrono robot's world is its Chrono system ([#397](https://github.com/pockerman/bitsim/issues/397))
* **runtime:** RobotInterfaceBase and DiffDriveInterfaceBase, not RobotIO and DiffDriveIO ([#399](https://github.com/pockerman/bitsim/issues/399))

### Features

* **sensors:** simulated sensors measure a world; the Chrono robot's world is its Chrono system ([#397](https://github.com/pockerman/bitsim/issues/397)) ([12faaf6](https://github.com/pockerman/bitsim/commit/12faaf6ad13790e120c9bf19a4d79f35decee609))


### Refactoring

* **runtime:** RobotInterfaceBase and DiffDriveInterfaceBase, not RobotIO and DiffDriveIO ([#399](https://github.com/pockerman/bitsim/issues/399)) ([bd73531](https://github.com/pockerman/bitsim/commit/bd735313c0069dfab190fd943b45a79871b705f2))

## [17.0.0](https://github.com/pockerman/bitsim/compare/v16.2.0...v17.0.0) (2026-12-19)


### ⚠ BREAKING CHANGES

* **worlds:** the worlds in a directory of their own, bitsim::worlds ([#398](https://github.com/pockerman/bitsim/issues/398))

### Refactoring

* **worlds:** the worlds in a directory of their own, bitsim::worlds ([#398](https://github.com/pockerman/bitsim/issues/398)) ([cf9a1fd](https://github.com/pockerman/bitsim/commit/cf9a1fd98e22db6749b926ab12b74b471af49ac0))

## [16.2.0](https://github.com/pockerman/bitsim/compare/v16.1.0...v16.2.0) (2026-12-18)


### Features

* **sensors:** PinholeCamera for any body, with an OpenCV-free camera model and Pose ([#395](https://github.com/pockerman/bitsim/issues/395)) ([a8b31b8](https://github.com/pockerman/bitsim/commit/a8b31b86e1db6cf8255001f2c8b9abd70fa21978))

## [16.1.0](https://github.com/pockerman/bitsim/compare/v16.0.0...v16.1.0) (2026-12-18)


### Features

* **dynamics:** to_wheel_speeds, and the diff drive kinematics example about the wheels ([#393](https://github.com/pockerman/bitsim/issues/393)) ([ae17b8e](https://github.com/pockerman/bitsim/commit/ae17b8ecfa05850a1ad44e2638e952dd7efb7465))

## [16.0.0](https://github.com/pockerman/bitsim/compare/v15.0.0...v16.0.0) (2026-12-18)


### ⚠ BREAKING CHANGES

* **dynamics:** DiffDriveKinematics and BicycleKinematics ([#391](https://github.com/pockerman/bitsim/issues/391))

### Refactoring

* **dynamics:** DiffDriveKinematics and BicycleKinematics ([#391](https://github.com/pockerman/bitsim/issues/391)) ([8c4612d](https://github.com/pockerman/bitsim/commit/8c4612d3910fae5dda974773fa0f31dfe5c6c398))

## [15.0.0](https://github.com/pockerman/bitsim/compare/v14.0.0...v15.0.0) (2026-12-18)


### ⚠ BREAKING CHANGES

* **dynamics:** remove MotionModelDynamicsBase; motion models are concepts ([#389](https://github.com/pockerman/bitsim/issues/389))

### Refactoring

* **dynamics:** remove MotionModelDynamicsBase; motion models are concepts ([#389](https://github.com/pockerman/bitsim/issues/389)) ([18f3527](https://github.com/pockerman/bitsim/commit/18f352796a74f949b3a366d0f4a480d3b6f78e40))

## [14.0.0](https://github.com/pockerman/bitsim/compare/v13.0.0...v14.0.0) (2026-12-18)


### ⚠ BREAKING CHANGES

* remove the systems directory and DoublePendulumSystem ([#387](https://github.com/pockerman/bitsim/issues/387))

### Refactoring

* remove the systems directory and DoublePendulumSystem ([#387](https://github.com/pockerman/bitsim/issues/387)) ([d1bd06a](https://github.com/pockerman/bitsim/commit/d1bd06ad89da464847777865c438e68cdb2c9f53))

## [13.0.0](https://github.com/pockerman/bitsim/compare/v12.1.0...v13.0.0) (2026-12-18)


### ⚠ BREAKING CHANGES

* **trajectory:** duration tolerance, column vectors in PointToPoint, lowercase members ([#385](https://github.com/pockerman/bitsim/issues/385))

### Refactoring

* **trajectory:** duration tolerance, column vectors in PointToPoint, lowercase members ([#385](https://github.com/pockerman/bitsim/issues/385)) ([d4e02ab](https://github.com/pockerman/bitsim/commit/d4e02abaad8376c1b08cafa82c5d1de698e272be))

## [12.1.0](https://github.com/pockerman/bitsim/compare/v12.0.3...v12.1.0) (2026-12-14)


### Features

* **estimation:** a particle filter, and Monte Carlo localisation in the warehouse ([#383](https://github.com/pockerman/bitsim/issues/383)) ([9b76b18](https://github.com/pockerman/bitsim/commit/9b76b181a9fa5af355da374c60acabd277cd2d7c))

## [12.0.3](https://github.com/pockerman/bitsim/compare/v12.0.2...v12.0.3) (2026-12-13)


### Documentation

* describe sensors only in robot files ([#380](https://github.com/pockerman/bitsim/issues/380)) ([377c33c](https://github.com/pockerman/bitsim/commit/377c33c01757e097cdcc0b5d03f5cff4f4ff6418))

## [12.0.2](https://github.com/pockerman/bitsim/compare/v12.0.1...v12.0.2) (2026-12-12)


### Refactoring

* **planning:** each search written once, for any graph ([#374](https://github.com/pockerman/bitsim/issues/374)) ([0daef41](https://github.com/pockerman/bitsim/commit/0daef417be9922534a99f98c63d25f0d0c007943))

## [12.0.1](https://github.com/pockerman/bitsim/compare/v12.0.0...v12.0.1) (2026-12-12)


### Refactoring

* a file includes Eigen only if it uses Eigen ([#372](https://github.com/pockerman/bitsim/issues/372)) ([88b2562](https://github.com/pockerman/bitsim/commit/88b25621721b6da83d442eb86c02b9f1f8da95cb))

## [12.0.0](https://github.com/pockerman/bitsim/compare/v11.2.0...v12.0.0) (2026-12-12)


### ⚠ BREAKING CHANGES

* **geometry:** the planning, mesh and path classes use GeomPoint ([#370](https://github.com/pockerman/bitsim/issues/370))

### Refactoring

* **geometry:** the planning, mesh and path classes use GeomPoint ([#370](https://github.com/pockerman/bitsim/issues/370)) ([841fc62](https://github.com/pockerman/bitsim/commit/841fc6245ab5b291a0f861bbc5d461f99d0a5ce3))

## [11.2.0](https://github.com/pockerman/bitsim/compare/v11.1.0...v11.2.0) (2026-12-10)


### Features

* a battery monitor sensor, and MQTT backends for it and the servo ([#360](https://github.com/pockerman/bitsim/issues/360)) ([596bf30](https://github.com/pockerman/bitsim/commit/596bf30bf875e5486f72a4dcbab566fa268ace27))

## [11.1.0](https://github.com/pockerman/bitsim/compare/v11.0.0...v11.1.0) (2026-12-10)


### Features

* **sensors:** MQTT backends for the magnetometer and the GPS receiver ([#358](https://github.com/pockerman/bitsim/issues/358)) ([36caedc](https://github.com/pockerman/bitsim/commit/36caedca679a1c1d730c3fdec6bf35414e2d7330))


### Documentation

* keep the text of a link on one line ([#357](https://github.com/pockerman/bitsim/issues/357)) ([10dc64d](https://github.com/pockerman/bitsim/commit/10dc64d8d93c6b2f88f0218966ea6f5664db74b6))

## [11.0.0](https://github.com/pockerman/bitsim/compare/v10.0.1...v11.0.0) (2026-12-10)


### ⚠ BREAKING CHANGES

* **boards:** the DC motor board speaks the MQTT convention ([#355](https://github.com/pockerman/bitsim/issues/355))

### Features

* **boards:** the DC motor board speaks the MQTT convention ([#355](https://github.com/pockerman/bitsim/issues/355)) ([457dcfa](https://github.com/pockerman/bitsim/commit/457dcfa80e355620c86b0af300767a34d2052b6e))

## [10.0.1](https://github.com/pockerman/bitsim/compare/v10.0.0...v10.0.1) (2026-12-10)


### Documentation

* no quoted code spans where Doxygen 1.9.8 loses them ([#353](https://github.com/pockerman/bitsim/issues/353)) ([d538a2c](https://github.com/pockerman/bitsim/commit/d538a2c69eeffe7ba565fc111fe747695699f261))

## [10.0.0](https://github.com/pockerman/bitsim/compare/v9.12.0...v10.0.0) (2026-12-10)


### ⚠ BREAKING CHANGES

* **sensors:** the MQTT sensor backends speak the MQTT convention ([#351](https://github.com/pockerman/bitsim/issues/351))

### Features

* **sensors:** the MQTT sensor backends speak the MQTT convention ([#351](https://github.com/pockerman/bitsim/issues/351)) ([dd64bf6](https://github.com/pockerman/bitsim/commit/dd64bf6b645541c1b5b5a0e8fb1d5a9535f09518))

## [9.12.0](https://github.com/pockerman/bitsim/compare/v9.11.1...v9.12.0) (2026-12-09)


### Features

* **network:** the header, topics and status of the MQTT convention ([#349](https://github.com/pockerman/bitsim/issues/349)) ([59f796f](https://github.com/pockerman/bitsim/commit/59f796f054e22f2cd84e2072429efddfc2951f41))

## [9.11.1](https://github.com/pockerman/bitsim/compare/v9.11.0...v9.11.1) (2026-12-09)


### Documentation

* one MQTT convention for every sensor and actuator ([#346](https://github.com/pockerman/bitsim/issues/346)) ([9fb4673](https://github.com/pockerman/bitsim/commit/9fb46733ce7b7598f76ae4fd32b71feb70e1657f))

## [9.11.0](https://github.com/pockerman/bitsim/compare/v9.10.0...v9.11.0) (2026-12-09)


### Features

* **sensors:** a simulated GPS receiver, and its fixes in the EKF ([#344](https://github.com/pockerman/bitsim/issues/344)) ([f2c1856](https://github.com/pockerman/bitsim/commit/f2c1856b8c3368868a243143a6b41061e3a2d8c8))

## [9.10.0](https://github.com/pockerman/bitsim/compare/v9.9.0...v9.10.0) (2026-12-09)


### Features

* **sensors:** a simulated magnetometer, its calibration, and the heading from it ([#342](https://github.com/pockerman/bitsim/issues/342)) ([ae92f67](https://github.com/pockerman/bitsim/commit/ae92f67f310709a5a96bf6f719cf62687f69b49f))

## [9.9.0](https://github.com/pockerman/bitsim/compare/v9.8.0...v9.9.0) (2026-12-09)


### Features

* **actuators:** a hobby servo, with a model of its speed, torque and current ([#340](https://github.com/pockerman/bitsim/issues/340)) ([2649cb1](https://github.com/pockerman/bitsim/commit/2649cb1f412b90daf350186258acb2768c3b7244))

## [9.8.0](https://github.com/pockerman/bitsim/compare/v9.7.3...v9.8.0) (2026-12-09)


### Features

* **actuators:** a battery pack and an H-bridge driver for the DC motors ([#338](https://github.com/pockerman/bitsim/issues/338)) ([567ef69](https://github.com/pockerman/bitsim/commit/567ef69d3443e399d1248675738d13753d39b6bf))

## [9.7.3](https://github.com/pockerman/bitsim/compare/v9.7.2...v9.7.3) (2026-12-09)


### Documentation

* animate the harmonic potential getting out of the cup ([#336](https://github.com/pockerman/bitsim/issues/336)) ([0551cab](https://github.com/pockerman/bitsim/commit/0551cabd7d79fe12850b629ba61511429669cce0))

## [9.7.2](https://github.com/pockerman/bitsim/compare/v9.7.1...v9.7.2) (2026-12-09)


### Documentation

* add the bitsim logo ([#334](https://github.com/pockerman/bitsim/issues/334)) ([ae76cb2](https://github.com/pockerman/bitsim/commit/ae76cb247e82949d0c8ca788f722c99dc25ee63f))

## [9.7.1](https://github.com/pockerman/bitsim/compare/v9.7.0...v9.7.1) (2026-12-09)


### Documentation

* show the adaptive mesh in the README ([#332](https://github.com/pockerman/bitsim/issues/332)) ([d4b7654](https://github.com/pockerman/bitsim/commit/d4b7654aa4ffcded07aa437c4e20969628b66be8))

## [9.7.0](https://github.com/pockerman/bitsim/compare/v9.6.1...v9.7.0) (2026-12-09)


### Features

* **planning:** plan with a harmonic potential, which has no local minima ([#329](https://github.com/pockerman/bitsim/issues/329)) ([ed31811](https://github.com/pockerman/bitsim/commit/ed31811ec189b5af98afcd17d4768e80bcb3b591))

## [9.6.1](https://github.com/pockerman/bitsim/compare/v9.6.0...v9.6.1) (2026-12-09)


### Documentation

* animate the adaptive mesh and its searches ([#328](https://github.com/pockerman/bitsim/issues/328)) ([03fa98a](https://github.com/pockerman/bitsim/commit/03fa98aaeee6981ed9e3e602580a2c85b6f9dda4))

## [9.6.0](https://github.com/pockerman/bitsim/compare/v9.5.0...v9.6.0) (2026-12-09)


### Features

* **fem:** build the finite elements only with ENABLE_FEM ([#326](https://github.com/pockerman/bitsim/issues/326)) ([e7ef912](https://github.com/pockerman/bitsim/commit/e7ef91254a724e3c58d1768f1065c70dc2460e9d))


### Documentation

* match the mesh search definitions to their declarations ([#325](https://github.com/pockerman/bitsim/issues/325)) ([e25efb7](https://github.com/pockerman/bitsim/commit/e25efb7ec5f581a8e60d270aa672d85257dcb40d))

## [9.5.0](https://github.com/pockerman/bitsim/compare/v9.4.0...v9.5.0) (2026-12-09)


### Features

* **fem:** bilinear finite elements and the diffusion-reaction equation ([#323](https://github.com/pockerman/bitsim/issues/323)) ([0cc7afb](https://github.com/pockerman/bitsim/commit/0cc7afb67cea0c06e84a90cba7f6153753d9b88c))


### Documentation

* resolve the references to the planning search functions ([#322](https://github.com/pockerman/bitsim/issues/322)) ([41cf9b6](https://github.com/pockerman/bitsim/commit/41cf9b625bbe622266d400791b2f13115f2a2af1))

## [9.4.0](https://github.com/pockerman/bitsim/compare/v9.3.0...v9.4.0) (2026-12-09)


### Features

* **planning:** plan on an adaptive mesh refined only near the obstacles ([#320](https://github.com/pockerman/bitsim/issues/320)) ([4b26ac1](https://github.com/pockerman/bitsim/commit/4b26ac17205f221a4ced1c165fe652dd98f4e664))

## [9.3.0](https://github.com/pockerman/bitsim/compare/v9.2.1...v9.3.0) (2026-12-09)


### Features

* **mesh:** refine and coarsen a QuadMesh locally, kept 2:1 balanced ([#318](https://github.com/pockerman/bitsim/issues/318)) ([f550cfb](https://github.com/pockerman/bitsim/commit/f550cfb6ef6237e787e7e52f0810497fe168bf2b))

## [9.2.1](https://github.com/pockerman/bitsim/compare/v9.2.0...v9.2.1) (2026-12-09)


### Refactoring

* **planning:** build the occupancy grids on a new 2D quad mesh ([#316](https://github.com/pockerman/bitsim/issues/316)) ([70b5de4](https://github.com/pockerman/bitsim/commit/70b5de4e739c6e6230f9c0c8ca5bcbb78799afff))

## [9.2.0](https://github.com/pockerman/bitsim/compare/v9.1.0...v9.2.0) (2026-12-09)


### Features

* **dynamics:** a planar quadrotor, and the quadrotor's hover model in closed form ([#314](https://github.com/pockerman/bitsim/issues/314)) ([746e37f](https://github.com/pockerman/bitsim/commit/746e37f77763fdfee1eafdd6053844c982b18a1e))

## [9.1.0](https://github.com/pockerman/bitsim/compare/v9.0.0...v9.1.0) (2026-12-08)


### Features

* **geometry:** paths in JSON files ([#311](https://github.com/pockerman/bitsim/issues/311)) ([6aca4b0](https://github.com/pockerman/bitsim/commit/6aca4b098079eede9bdc946e4c33c626e4696b31))

## [9.0.0](https://github.com/pockerman/bitsim/compare/v8.0.0...v9.0.0) (2026-12-08)


### ⚠ BREAKING CHANGES

* **geometry:** Segment and Path in the plane, instead of WaypointTrajectory ([#309](https://github.com/pockerman/bitsim/issues/309))

### Refactoring

* **geometry:** Segment and Path in the plane, instead of WaypointTrajectory ([#309](https://github.com/pockerman/bitsim/issues/309)) ([56e92ba](https://github.com/pockerman/bitsim/commit/56e92baa371eea05f72a38978a104fcbee70115e))

## [8.0.0](https://github.com/pockerman/bitsim/compare/v7.2.0...v8.0.0) (2026-12-07)


### ⚠ BREAKING CHANGES

* **io:** one print_vector and one print_matrix, and write_vector for streams ([#307](https://github.com/pockerman/bitsim/issues/307))

### Refactoring

* **io:** one print_vector and one print_matrix, and write_vector for streams ([#307](https://github.com/pockerman/bitsim/issues/307)) ([8b778f8](https://github.com/pockerman/bitsim/commit/8b778f87900501469112e6192041a221d0d07560))

## [7.2.0](https://github.com/pockerman/bitsim/compare/v7.1.1...v7.2.0) (2026-12-07)


### Features

* **geometry:** rotations without Chrono, bitsim.geometry, and rotation_matrices split in two ([#305](https://github.com/pockerman/bitsim/issues/305)) ([3b69a30](https://github.com/pockerman/bitsim/commit/3b69a302c7b400f2b63cc1921a878a6e81292055))

## [7.1.1](https://github.com/pockerman/bitsim/compare/v7.1.0...v7.1.1) (2026-12-07)


### Bug Fixes

* the Kalman filter example's noise, and the Python examples in CI ([#303](https://github.com/pockerman/bitsim/issues/303)) ([99a6975](https://github.com/pockerman/bitsim/commit/99a6975026bd51deb14e730b75975b0c8e5b2f33))

## [7.1.0](https://github.com/pockerman/bitsim/compare/v7.0.1...v7.1.0) (2026-12-07)


### Features

* **python:** Python versions of twelve examples, shown next to the C++ on their pages ([#301](https://github.com/pockerman/bitsim/issues/301)) ([cf04cfe](https://github.com/pockerman/bitsim/commit/cf04cfe8816c055271c12b2aed647f9245156bfe))

## [7.0.1](https://github.com/pockerman/bitsim/compare/v7.0.0...v7.0.1) (2026-12-07)


### Refactoring

* **maths:** sign returns the type it is given, for signed numbers only ([#299](https://github.com/pockerman/bitsim/issues/299)) ([c262400](https://github.com/pockerman/bitsim/commit/c2624004cee06182e7085100decc18b5afdcae47))

## [7.0.0](https://github.com/pockerman/bitsim/compare/v6.0.0...v7.0.0) (2026-12-07)


### ⚠ BREAKING CHANGES

* **io:** one printing module, print_utils.h ([#296](https://github.com/pockerman/bitsim/issues/296))

### Refactoring

* **io:** one printing module, print_utils.h ([#296](https://github.com/pockerman/bitsim/issues/296)) ([25c194a](https://github.com/pockerman/bitsim/commit/25c194aff395f9ec9f0b5ee2cae52a10dc972da4))

## [6.0.0](https://github.com/pockerman/bitsim/compare/v5.9.1...v6.0.0) (2026-12-07)


### ⚠ BREAKING CHANGES

* move the RL types to bitrl and drop unused aliases ([#294](https://github.com/pockerman/bitsim/issues/294))

### Refactoring

* **maths:** one RK4 step, maths::rk4_step, for the cart-pole, fixed wing and co-simulation ([#293](https://github.com/pockerman/bitsim/issues/293)) ([ad0dfeb](https://github.com/pockerman/bitsim/commit/ad0dfeb018556eef414ad54d99f4515a278049e1))
* move the RL types to bitrl and drop unused aliases ([#294](https://github.com/pockerman/bitsim/issues/294)) ([189ce98](https://github.com/pockerman/bitsim/commit/189ce98f97ed50ba7242d926a40c24fa0c67757f))

## [5.9.1](https://github.com/pockerman/bitsim/compare/v5.9.0...v5.9.1) (2026-12-07)


### Bug Fixes

* **distributed:** in lockstep, leave() waits until the peers have the last step ([#291](https://github.com/pockerman/bitsim/issues/291)) ([0aacec2](https://github.com/pockerman/bitsim/commit/0aacec286a559badc266af50c740f7b279752e7a))

## [5.9.0](https://github.com/pockerman/bitsim/compare/v5.8.0...v5.9.0) (2026-12-06)


### Features

* **dynamics:** X layout for the quadrotor, with PX4's rotor numbering ([#288](https://github.com/pockerman/bitsim/issues/288)) ([35c6c4f](https://github.com/pockerman/bitsim/commit/35c6c4f66d9fc16411c0b4214a37462aa51356d9))
* **python:** Python bindings of bitsim's core with pybind11 ([#287](https://github.com/pockerman/bitsim/issues/287)) ([5663932](https://github.com/pockerman/bitsim/commit/5663932328edd164887a0339a387ebfa40e9881d))

## [5.8.0](https://github.com/pockerman/bitsim/compare/v5.7.0...v5.8.0) (2026-12-06)


### Features

* **examples:** watch the lidar mapping example in a window with --render ([#284](https://github.com/pockerman/bitsim/issues/284)) ([7dd4ffe](https://github.com/pockerman/bitsim/commit/7dd4ffe8c86f88ce84339b6575697dafeedaf2ba))

## [5.7.0](https://github.com/pockerman/bitsim/compare/v5.6.1...v5.7.0) (2026-12-06)


### Features

* **sensors:** a 2D lidar, simulated in Chrono, and a mapping example ([#282](https://github.com/pockerman/bitsim/issues/282)) ([e80394a](https://github.com/pockerman/bitsim/commit/e80394a529095db0109187555066c68301373c41))

## [5.6.1](https://github.com/pockerman/bitsim/compare/v5.6.0...v5.6.1) (2026-12-05)


### Documentation

* robot applications and the ROS 2 bridge in the README ([#280](https://github.com/pockerman/bitsim/issues/280)) ([197dba6](https://github.com/pockerman/bitsim/commit/197dba6e295cb5ab314f591ff780cc9dd59055c7))

## [5.6.0](https://github.com/pockerman/bitsim/compare/v5.5.0...v5.6.0) (2026-12-05)


### Features

* **runtime:** run the same robot application in the simulation and on the board ([#279](https://github.com/pockerman/bitsim/issues/279)) ([1179c80](https://github.com/pockerman/bitsim/commit/1179c80169fd9a1c8101042f6d28acc0a568b3d3))
* sensor manager ([#277](https://github.com/pockerman/bitsim/issues/277)) ([0246582](https://github.com/pockerman/bitsim/commit/0246582d447a40c70146d9f2dac1463e8e932eca))

## [5.5.0](https://github.com/pockerman/bitsim/compare/v5.4.1...v5.5.0) (2026-12-04)


### Features

* sensor manager ([#276](https://github.com/pockerman/bitsim/issues/276)) ([4c63c63](https://github.com/pockerman/bitsim/commit/4c63c63a9bf0987d9c187c12239159c721f675bc))
* **sensors:** read each sensor at its own rate, and build sensors by… ([#274](https://github.com/pockerman/bitsim/issues/274)) ([fb4fd2c](https://github.com/pockerman/bitsim/commit/fb4fd2c7381d03ef319c2c787127a03666e97732))

## [5.4.1](https://github.com/pockerman/bitsim/compare/v5.4.0...v5.4.1) (2026-12-04)


### Refactoring

* **control:** remove PIController in favour of PIDController ([#271](https://github.com/pockerman/bitsim/issues/271)) ([da9ac3c](https://github.com/pockerman/bitsim/commit/da9ac3c23d192332b3e0acf9f6dc6b58a704a78c))


### Documentation

* describe mapping and EKF-SLAM in the README ([#272](https://github.com/pockerman/bitsim/issues/272)) ([e4fc222](https://github.com/pockerman/bitsim/commit/e4fc222f80b7e4457023a6b4d99ec70b050b964d))

## [5.4.0](https://github.com/pockerman/bitsim/compare/v5.3.0...v5.4.0) (2026-12-04)


### Features

* **planning:** potential field planner, and an example ([#269](https://github.com/pockerman/bitsim/issues/269)) ([38698cd](https://github.com/pockerman/bitsim/commit/38698cde82da1bcb34beeb4e9899550b9f80578d))

## [5.3.0](https://github.com/pockerman/bitsim/compare/v5.2.0...v5.3.0) (2026-12-04)


### Features

* **planning:** potential field planner, and an example ([#267](https://github.com/pockerman/bitsim/issues/267)) ([33937b7](https://github.com/pockerman/bitsim/commit/33937b7c0e83b86af2db77a1b385d0e5a854c36e))

## [5.2.0](https://github.com/pockerman/bitsim/compare/v5.1.0...v5.2.0) (2026-11-30)


### Features

* **estimation:** data association for EKF-SLAM, and an example ([#264](https://github.com/pockerman/bitsim/issues/264)) ([0e7ee39](https://github.com/pockerman/bitsim/commit/0e7ee396f17ddcfd140418b2a4bc0faf01b1094c))


### Documentation

* describe mapping and EKF-SLAM in the README ([#266](https://github.com/pockerman/bitsim/issues/266)) ([bf70af0](https://github.com/pockerman/bitsim/commit/bf70af0024d4d38319057b9b8be552ecdff76021))

## [5.1.0](https://github.com/pockerman/bitsim/compare/v5.0.0...v5.1.0) (2026-11-30)


### Features

* **estimation:** EKF-SLAM with a landmark map, and an example ([#262](https://github.com/pockerman/bitsim/issues/262)) ([7699645](https://github.com/pockerman/bitsim/commit/76996450dac896f04db84f842edb33b7a242b768))
* map representation ([131924a](https://github.com/pockerman/bitsim/commit/131924a69d1c9035dbb7efcfe7740f79ed9c48c6))
* map representation ([ad10ccc](https://github.com/pockerman/bitsim/commit/ad10ccc5a379096cec077732e45c071588787a7d))
* map representation ([16a2d90](https://github.com/pockerman/bitsim/commit/16a2d9025f64c9ce84f57db48848be8b607cfe28))


### Documentation

* update grid planning example ([13f508c](https://github.com/pockerman/bitsim/commit/13f508c174ec84477472971674ca41516ec3a096))
* update grid planning example ([e4f90c8](https://github.com/pockerman/bitsim/commit/e4f90c880bb3a0eff36084ddb05bac89a056fc0d))

## [5.0.0](https://github.com/pockerman/bitsim/compare/v4.0.0...v5.0.0) (2026-11-27)


### ⚠ BREAKING CHANGES

* remove the unused RBRotation and RBTranslation ([#256](https://github.com/pockerman/bitsim/issues/256))
* use Eigen only through aliases and remove unused includes ([#254](https://github.com/pockerman/bitsim/issues/254))
* log with spdlog instead of Boost.Log ([#232](https://github.com/pockerman/bitsim/issues/232))

### Features

* **cosim:** co-simulation of coupled subsystems, loose or strong, in… ([#253](https://github.com/pockerman/bitsim/issues/253)) ([ae5a2b4](https://github.com/pockerman/bitsim/commit/ae5a2b473bef310cca4279e6a59a538dffcf8149))
* distributed sim ([#248](https://github.com/pockerman/bitsim/issues/248)) ([0a7089c](https://github.com/pockerman/bitsim/commit/0a7089cab2d845ac2c801a418dcfe05af4bbe5ed))
* distributed sim ([#250](https://github.com/pockerman/bitsim/issues/250)) ([e7ca035](https://github.com/pockerman/bitsim/commit/e7ca03587f6d7f423c3c5bf647ca715878608e0d))
* distributed sim ([#251](https://github.com/pockerman/bitsim/issues/251)) ([865df45](https://github.com/pockerman/bitsim/commit/865df453db7a75ca48e8bad3071fcf4ed283a009))
* distributed sim ([#252](https://github.com/pockerman/bitsim/issues/252)) ([586eac0](https://github.com/pockerman/bitsim/commit/586eac0d1d621b6ff7e92058e6793735330de388))
* log with spdlog instead of Boost.Log ([#232](https://github.com/pockerman/bitsim/issues/232)) ([eb1e48f](https://github.com/pockerman/bitsim/commit/eb1e48fa7ca6cf89d3d189908a61287bb5c8335b))
* lqr mpc ([#244](https://github.com/pockerman/bitsim/issues/244)) ([41288c1](https://github.com/pockerman/bitsim/commit/41288c1bc58254455f79c3ccfcf9e3884d9c899e))
* **utils:** thread pool, parallel_for and parallel_map ([#247](https://github.com/pockerman/bitsim/issues/247)) ([b4454ab](https://github.com/pockerman/bitsim/commit/b4454ab41793ae3b9d37e386c82172140f516af8))


### Bug Fixes

* **docs:** give the Logging heading an id that Doxygen 1.9.8 links to ([#257](https://github.com/pockerman/bitsim/issues/257)) ([2d6226c](https://github.com/pockerman/bitsim/commit/2d6226cece81ffc47a416561a8761c6b35fc8070))


### Refactoring

* remove the unused RBRotation and RBTranslation ([#256](https://github.com/pockerman/bitsim/issues/256)) ([a5917a0](https://github.com/pockerman/bitsim/commit/a5917a0ec43e4534ec2b48e78f51caef3d0419fe))
* use Eigen only through aliases and remove unused includes ([#254](https://github.com/pockerman/bitsim/issues/254)) ([eff5324](https://github.com/pockerman/bitsim/commit/eff532421123d5d4d98a1fbaf1b13e0a258a62d6))


### Documentation

* give the example sections ids, and link the renamed docs site ([#233](https://github.com/pockerman/bitsim/issues/233)) ([4978543](https://github.com/pockerman/bitsim/commit/49785436a8acdcd12914070fa07f0741387d261f))

## [4.0.0](https://github.com/pockerman/bitsim/compare/v3.0.0...v4.0.0) (2026-11-20)


### ⚠ BREAKING CHANGES

* rename the library from bitrl to bitsim ([#230](https://github.com/pockerman/bitsim/issues/230))

### Refactoring

* rename the library from bitrl to bitsim ([#230](https://github.com/pockerman/bitsim/issues/230)) ([a58ac27](https://github.com/pockerman/bitsim/commit/a58ac274692752420c38baf2f2204ffa9f35f279))


### Documentation

* limit the build to 4 jobs in the build instructions ([#228](https://github.com/pockerman/bitsim/issues/228)) ([0f4e99d](https://github.com/pockerman/bitsim/commit/0f4e99d5ca2ee08706efe1bf4bd9798c70dc0935))

## [3.0.0](https://github.com/pockerman/bitsim/compare/v2.9.0...v3.0.0) (2026-11-20)


### ⚠ BREAKING CHANGES

* move the reinforcement learning code to bitrl ([#226](https://github.com/pockerman/bitsim/issues/226))

### Refactoring

* move the reinforcement learning code to bitrl ([#226](https://github.com/pockerman/bitsim/issues/226)) ([f7bb58a](https://github.com/pockerman/bitsim/commit/f7bb58a8c898497bfa60e1a9c3a229b35f02f846))

## [2.9.0](https://github.com/pockerman/bitrl/compare/v2.8.0...v2.9.0) (2026-11-20)


### Features

* **dynamics:** fixed wing aircraft with trim, autopilot and a takeof… ([#224](https://github.com/pockerman/bitrl/issues/224)) ([0abdb5d](https://github.com/pockerman/bitrl/commit/0abdb5d88c0dec4d1f5af2d8d8d4a7e247b33b25))


### Refactoring

* remove dead code, rewrite old examples and test what was un… ([#223](https://github.com/pockerman/bitrl/issues/223)) ([96f1b0b](https://github.com/pockerman/bitrl/commit/96f1b0bd5d58cc47f482644e482b203627c07364))


### Documentation

* describe what bitrl does now and show it with gifs ([#220](https://github.com/pockerman/bitrl/issues/220)) ([3f70529](https://github.com/pockerman/bitrl/commit/3f70529583021a3aa024e9d7c45d63c03eed9694))
* fixed wing takeoff and landing gif in the README ([#225](https://github.com/pockerman/bitrl/issues/225)) ([3c19909](https://github.com/pockerman/bitrl/commit/3c19909ceb1f42e21d41defcba62b72e2ea43287))
* inverse kinematics gif ([#222](https://github.com/pockerman/bitrl/issues/222)) ([d6667a5](https://github.com/pockerman/bitrl/commit/d6667a5117ceed630615fa0b9c74547878de9254))

## [2.8.0](https://github.com/pockerman/bitrl/compare/v2.7.0...v2.8.0) (2026-11-19)


### Features

* **estimation:** fuse every sensor of the diff drive robot with an EKF ([#219](https://github.com/pockerman/bitrl/issues/219)) ([098a22b](https://github.com/pockerman/bitrl/commit/098a22b7ea4ff8982986e032e760064fc1bc42a1))
* fly a simulated quadrotor from the laptop with RC commands ([#218](https://github.com/pockerman/bitrl/issues/218)) ([f04f52e](https://github.com/pockerman/bitrl/commit/f04f52ecaaa780ab4adedf5835e959b5e951e8a6))


### Bug Fixes

* **dynamics:** integrate the quadrotor's velocities and attitude corr… ([#216](https://github.com/pockerman/bitrl/issues/216)) ([91442bd](https://github.com/pockerman/bitrl/commit/91442bdcc4d7072a0bc6b7fdfd5a313416dd5c09))

## [2.7.0](https://github.com/pockerman/bitrl/compare/v2.6.0...v2.7.0) (2026-11-19)


### Features

* example 32 ir ultrasound ([#212](https://github.com/pockerman/bitrl/issues/212)) ([4a361ec](https://github.com/pockerman/bitrl/commit/4a361ec360ac1873627eceb8605946612efead39))
* example 34 odometry ([#213](https://github.com/pockerman/bitrl/issues/213)) ([47e5e23](https://github.com/pockerman/bitrl/commit/47e5e237d8a4cd93e9c07823632a8742c3e508e0))
* **examples:** follow a line with infrared sensors and avoid obstacl… ([#210](https://github.com/pockerman/bitrl/issues/210)) ([20c8f92](https://github.com/pockerman/bitrl/commit/20c8f92a8abe754da2f04b008fd8b32dd71a033f))
* **examples:** record example 31 to a video and show a lap on its page ([#209](https://github.com/pockerman/bitrl/issues/209)) ([db009e1](https://github.com/pockerman/bitrl/commit/db009e1db14dbdb6600370ce341947cca31e0973))


### Bug Fixes

* connect2 and diff drive ([#215](https://github.com/pockerman/bitrl/issues/215)) ([b8ae635](https://github.com/pockerman/bitrl/commit/b8ae635b0240e4f70570c52635fec83fe9e74ef0))
* **examples:** say when OpenCV cannot read the stream in example 31 ([#206](https://github.com/pockerman/bitrl/issues/206)) ([7d14315](https://github.com/pockerman/bitrl/commit/7d143156037c0654c9d13a26fcc44f0285fb0c7b))


### Refactoring

* examples progression ([#214](https://github.com/pockerman/bitrl/issues/214)) ([192ae25](https://github.com/pockerman/bitrl/commit/192ae253d041ef9220b213f8ebca151254e33ef2))

## [2.6.0](https://github.com/pockerman/bitrl/compare/v2.5.0...v2.6.0) (2026-11-15)


### Features

* **examples:** drive the square path of the Pi's server in example 31 ([#205](https://github.com/pockerman/bitrl/issues/205)) ([efda063](https://github.com/pockerman/bitrl/commit/efda063bbcce60afc0e2136ca450fed16a73eef3))
* give the diff drive robot a camera and follow a line seen by a … ([#204](https://github.com/pockerman/bitrl/issues/204)) ([5af451b](https://github.com/pockerman/bitrl/commit/5af451b3595909b83843e95cd253ebaa43582ddf))


### Bug Fixes

* **ci:** make the Chrono job pass again ([#201](https://github.com/pockerman/bitrl/issues/201)) ([2915ce4](https://github.com/pockerman/bitrl/commit/2915ce4f46342e31f66c4aa1a62fc4badc5065e1))


### Documentation

* fix the Doxygen warnings in the API documentation ([#203](https://github.com/pockerman/bitrl/issues/203)) ([19e75ab](https://github.com/pockerman/bitrl/commit/19e75ab1e9ed062bdf875bcca6a931642880ad3f))
* keep the examples index and install page in bitrl and check them ([#197](https://github.com/pockerman/bitrl/issues/197)) ([e7df0cc](https://github.com/pockerman/bitrl/commit/e7df0cc60a9d03e516346b1d2381f65a82109838))

## [2.5.0](https://github.com/pockerman/bitrl/compare/v2.4.0...v2.5.0) (2026-11-15)


### Features

* add chrono_world ([d480b8e](https://github.com/pockerman/bitrl/commit/d480b8ea0fe85f4946f06b3be47dc6b23305f993))
* add dc motor class ([0d0a787](https://github.com/pockerman/bitrl/commit/0d0a787cb97b5e02ae6f500f17bab15717a9f505))


### Bug Fixes

* fix bug with quadrotor dynamics matrix ([0ac8231](https://github.com/pockerman/bitrl/commit/0ac8231f9eba60e0d5feb4ee7329b741d9fa54a8))
