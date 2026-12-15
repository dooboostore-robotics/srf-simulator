# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Fixed

- Builds with CMake 4 and current GCC when MuJoCo is fetched: `CMAKE_POLICY_VERSION_MINIMUM 3.5` for its qhull, and `-Wno-error` on the `mujoco` target (MuJoCo 3.3.0 sets `-Werror`; GCC 15 / C23 headers warn in `engine_print.c`).

### Changed

- The demo's nodes end in `Node`: `RobotBridge` → `RobotBridgeNode`, `MapPublisher` → `MapPublisherNode` (`examples/demo/robot_bridge_node.hpp`, `map_publisher_node.hpp`).
- Headers, namespace and CMake targets renamed to `srf_simulator`: `srf_simulator/...`, `srf_simulator::`, targets `srf_simulator::srf_simulator`, `srf_simulator::assets` and `srf_simulator::qt` (were `srf/simulator/`, `srf::simulator`, `srf::simulator_assets`, `srf::simulator_qt`). Engine types are `srf_engine::` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.
- One-step build: srf-engine is fetched from GitHub when it is not next to the repo (`SRF_ENGINE_GIT_TAG`, default `main`); README quick start in one command line.

### Added

- Simulator split out of the srf repository as its own repository (`include/`, `src/`, `examples/`, `tests/`, `data/`); it builds against srf-engine found next to it or through `-DSRF_ENGINE_DIR`.
- Simulator core (`srf::simulator`): `World`, `SimulationRunner` at a fixed rate, immutable snapshots for display, simulation speed control and simulated time.
- 3D rigid-body physics with MuJoCo 3.3 (contacts, friction, joints, motors); downloaded and built when it is not installed.
- Assets (`srf::simulator_assets`): maze and room worlds, pucks and obstacles, a TurtleBot3 robot with lidar, IMU and wheel encoders (optional noise).
- Qt simulator window (`srf::simulator_qt`) and the `srf_simulator` demo app (with srf-viz).
- Tests (`srf_simulator_tests`).
