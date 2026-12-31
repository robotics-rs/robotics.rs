# Rust is for Robotics

List of (awesome) Rust libraries for Robotics. If you know something awesome (or your project), please let me know from [here](https://github.com/robotics-rs/robotics.rs/pulls).

## ROS

*[ROS](http://www.ros.org/) related libraries.*

* [rosrust](https://github.com/adnanademovic/rosrust) - Pure Rust implementation of a ROS client library.
* [ros2_rust](https://github.com/ros2-rust/ros2_rust) -  Rust bindings for ROS2
* [roslibrust](https://github.com/Carter12s/roslibrust) - Pure Rust implementation of a [rosbridge](https://github.com/RobotWebTools/rosbridge_suite) client.
* [r2r](https://github.com/sequenceplanner/r2r) - Minimal ROS2 Rust bindings
* [rclrust](https://github.com/rclrust/rclrust) - Yet another ROS2 Rust client
* [ros2-client](https://github.com/Atostek/ros2-client) - Rust native client library for ROS2
* [RustDDS](https://github.com/jhelovuo/RustDDS) - Rust implementation of Data Distribution Service
* [rosbag](https://github.com/SkoltechRobotics/rosbag-rs) - Reading rosbag files in pure Rust
* [rustros_tf](https://github.com/arjo129/rustros_tf) - A rust implementation of the Tf library.
* [ros_pointcloud2](https://github.com/stelzo/ros_pointcloud2) - The safe way of using PointCloud2 messages in ROS1 and ROS2.
* [rmw_iceoryx2](https://github.com/ekxide/rmw_iceoryx2) - A ROS 2 RMW implementation based on iceoryx2
* [optimization-engine](https://alphaville.github.io/optimization-engine/) - Fast & Accurate Embedded Optimization for next-generation Robotics and Autonomous Systems
* [safe_drive](https://github.com/tier4/safe_drive) - safe_drive: Formally Specified Rust Bindings for ROS2
* [transforms](https://github.com/deniz-hofmeister/transforms) - A minimal and stand-alone crate inspired by the ROS2 tf library, but not dependent on ROS or middleware
* [batchplan-ros](https://github.com/natsuku-lab/batchplan-ros) - ROS 2 Jazzy integration for batchplan, with MoveIt-compatible actions and services and an optional MoveIt planner plugin.

## AI

* [bonsai-bt](https://github.com/Sollimann/bonsai) - A Behavior Tree implementation in Rust
* [crossflow](https://github.com/open-rmf/crossflow) - A petri-net like library for bevy.
* [haud](https://github.com/darg-labs/haud) - Safety shield for robot policies: rules written as answer-set denials (or plain English) are checked before every action, and unsafe actions are blocked or replaced. Python bindings and a Gymnasium wrapper.

## Framework
* [Cerulion](https://github.com/cerulion-inc/cerulion) - Rust robot runtime with zero-copy shared memory and a graph-aware scheduler. A 1 MiB round trip takes 4.08 µs for native nodes and 11.12 µs for ROS 2 Jazzy over rmw_cerulion, against 10,952 µs for stock ROS 2 Jazzy (medians, one Linux x86-64 desktop, 100 Hz, Sep 2026). Re-executes supported native recordings against new code, with an exit code for CI.
* [RRTK](http://rrtk.org) - Rust Robotics ToolKit: A data flow-based robotics framework designed for embedded systems.
* [HORUS](https://github.com/softmata/horus) - Hybrid Optimized Robotics Unified System, a real-time Rust robotics framework for next-generation robot control.
* [copper](https://github.com/copper-project/copper-rs) - Copper is a user-friendly robotics framework designed for creating fast and reliable robots. Copper is to robots what a game engine is to games.
* [dora-rs](https://github.com/dora-rs/dora) - A fast and simple robotics frameworks for AI.
* [iceoryx2](https://github.com/eclipse-iceoryx/iceoryx2) - A true zero-copy inter-process communication middleware with a sub microsecond latency for safety-critical applications
* [OpenRR](https://github.com/openrr/openrr) - Open Rust Robotics
* [Zenoh](https://zenoh.io) - A high performance and extremely low overhead Pub/Sub/Query protocol. Quickly becoming the protocol of choice for Robot-to-Anything communication. 
* [Peng](https://github.com/makeecat/Peng) - A minimal quadrotor autonomy framework
* [erdos](https://github.com/erdos-project/erdos) - A dataflow platform for self-driving cars and robotics

## gRPC

*[gRPC](https://grpc.io/) A high performance, open source universal RPC framework.*

* [CleanIt](https://github.com/Sollimann/CleanIt) - Open-source Autonomy Software in Rust-lang with gRPC for the Roomba series robot vacuum cleaners.

## Math and Geometry

*Math related libraries for Robotics.*

* [nalgebra](https://github.com/sebcrozet/nalgebra) - Linear algebra library for Rust.
* [ncollide](https://github.com/sebcrozet/ncollide) - 2 and 3-dimensional collision detection library in Rust.
* [kdtree](https://github.com/mrhooray/kdtree-rs) - K-dimensional tree in Rust for fast geospatial indexing.
* [k](https://github.com/OTL/k) -  k: Kinematics Library for rust-lang.
* [static-math](https://github.com/elsuizo/static-math) - Safe and fast mathematical operations with static arrays in Rust programming language thinked for robotics
* [ndarray](https://github.com/rust-ndarray/ndarray) - N-dimensional tensor arithmetic library, inspired by python's NumPy.
* [faer-rs](https://github.com/sarah-quinones/faer-rs) - Linear algebra foundation for the Rust programming language
* [sophus-rs](https://github.com/sophus-vision/sophus-rs) - Geometry library for robotics with Lie groups (SO3, SE3), splines, and automatic differentiation
* [factrs](https://github.com/rpl-cmu/factrs) - Factor graph optimization library for robotics

## State Estimation

* [GekkZero](https://github.com/GekkGo/gekkzero) - GNSS and inertial sensor fusion for vehicle positioning, with a `no_std` core and deterministic MCAP replay.

## Path Planning

*Path planning libraries.*

* [mapf](https://github.com/open-rmf/mapf) - Multi-Agent Pathfinding Library
* [pathfinding](https://github.com/samueltardieu/pathfinding) - Pathfinding library for rust
* [rrt](https://github.com/openrr/rrt) - RRT (Rapidly-exploring Random Tree) library in Rust
* [openrr-planner](https://github.com/openrr/openrr) - Collision Avoidance Path Planning in Rust-lang
* [rs-opw-kinematics](https://github.com/bourumir-wyngs/rs-opw-kinematics) - Analytical inverse and forward kinematics
  for the 6DOF robots with spherical wrist.
* [batchplan](https://github.com/natsuku-lab/batchplan) - Batched collision-aware motion planning in Rust, with CPU execution and optional wgpu acceleration for IK and trajectory optimization.

## Simulation

*Physics simulation for robots*

* [rapier](https://github.com/dimforge/rapier) - 2 and 3-dimensional rigid body physics engine for Rust.
* [Rust zmqRemoteApi](https://github.com/samuel-cavalcanti/rust_zmqRemoteApi) - A Rust ZeroMQ remote API client for [coppeliasim robotics simulator](https://www.coppeliarobotics.com/)
* [wgpu_rt_lidar](https://github.com/arjo129/wgpu_rt_lidar) - A rust implementation of raytracing based lidars.
* [MuJoCo-rs](https://github.com/davidhozic/mujoco-rs) - High-level safe Rust wrappers around [MuJoCo](https://github.com/google-deepmind/mujoco), a general purpose physics simulator/engine.
* [botsim](https://github.com/radevgit/botsim) - Warehouse robot fleet simulator.
* [WareMax](https://github.com/darg-labs/waremax) - Deterministic discrete-event simulator of robotic mobile fulfilment warehouses, with Gymnasium environments for the robot-dispatching decision.

## Visualization

*Graphic and visualization for Robotics.*

* [kiss3d](https://github.com/sebcrozet/kiss3d) - Keep it simple, stupid 3d graphics engine for Rust.
* [urdf-viz](https://github.com/openrr/urdf-viz) - URDF visualizer
* [rerun](https://github.com/rerun-io/rerun) — A logging SDK and visualizer for computer vision and robotics
* [rmf_site](https://github.com/open-rmf/rmf_site) - Robot Traffic Layout Tool

## Computer Vision

*Libraries useful for Computer Vision*

* [image](https://github.com/image-rs/image) - An image processing library
* [cv](https://github.com/rust-cv/cv) - Implementation of computer vision algorithms, abstractions, and systems in Rust
* [kornia-rs](https://github.com/kornia/kornia-rs) - Low-level 3D Computer Vision library in Rust
* [kornia-slam](https://github.com/kornia/kornia-slam) - Real-time visual-inertial SLAM in Rust, built on kornia-rs
* [opencv-rust](https://github.com/twistedfall/opencv-rust) - Rust bindgens for [OpenCV](https://opencv.org)

## File Loading

*Import/Export various files related with Robotics*

* [assimp-rs (open-asset-importer)](https://github.com/Vurich/assimp-rs) - Rust bindings for the [Assimp](http://www.assimp.org/) library.
* [mcap](https://github.com/foxglove/mcap/tree/main/rust) - Rust library for reading and writing [MCAP](https://mcap.dev/) log files
* [urdf-rs](https://github.com/OTL/urdf-rs) - URDF Loader for Rust
* [pcd-ros](https://github.com/jerry73204/pcd-rs) - Read point cloud data from PCD file format
* [sdformat](https://github.com/open-rmf/sdformat_rust) - SDFormat parser

## Device Driver

*Robotics releated sensor/motor drivers*

* [libsweep](https://github.com/andygrove/libsweep-rs) - Rust wrapper for Scanse Sweep LIDAR libsweep
* [freenect-rs](https://github.com/Entscheider/freenect-rs) - Freenect wrapper for rust
* [rplidar-rs](https://github.com/cnwzhjs/rplidar.rs) - Slamtec RPLIDAR public SDK for Rust
* [hls_lfcd_lds_rs](https://github.com/gabrik/hls_lfcd_lds_rs) -  ROBOTIS HLDS HLS-LFCD-LDS SDK for RUST
* [dynpick-force-torque-sensor](https://github.com/Amelia10007/dynpick-force-torque-sensor-rs) - Wacoh-tech 6-axis force sensor (Dynpick) driver
* [leptrino-force-torque-sensor](https://github.com/Amelia10007/leptrino-force-torque-sensor-rs) - Leptrino 6-axis force sensor driver
* [realsense-rust](https://github.com/Tangram-Vision/realsense-rust) - RealSense Bindings for Rust
* [ethercrab](https://github.com/ethercrab-rs/ethercrab) - Pure Rust EtherCAT MainDevice supporting `std` and `no_std` environments
* [odrive-rust](https://github.com/umi-eng/odrive-rust/) - ODrive CAN bus motor driver for Rust

## Vision

*Computer Vision and Image processing libraries*

* [kornia-rs](https://github.com/kornia/kornia-rs) - Low-level 3D Computer Vision library in Rust
