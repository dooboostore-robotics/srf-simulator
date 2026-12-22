# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Fixed

- `Door`: a door resting open had its physics body (collisions, lidar rays) in the closed position while it was drawn open; the body now stands where it is drawn.
- Builds with CMake 4 and current GCC when MuJoCo is fetched: `CMAKE_POLICY_VERSION_MINIMUM 3.5` for its qhull, and `-Wno-error` on the `mujoco` target (MuJoCo 3.3.0 sets `-Werror`; GCC 15 / C23 headers warn in `engine_print.c`).

### Changed

- The demo's nodes end in `Node`: `RobotBridge` → `RobotBridgeNode`, `MapPublisher` → `MapPublisherNode` (`examples/demo/robot_bridge_node.hpp`, `map_publisher_node.hpp`).
- Headers, namespace and CMake targets renamed to `srf_simulator`: `srf_simulator/...`, `srf_simulator::`, targets `srf_simulator::srf_simulator`, `srf_simulator::assets` and `srf_simulator::qt` (were `srf/simulator/`, `srf::simulator`, `srf::simulator_assets`, `srf::simulator_qt`). Engine types are `srf_engine::` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.
- One-step build: srf-engine is fetched from GitHub when it is not next to the repo (`SRF_ENGINE_GIT_TAG`, default `main`); README quick start in one command line.

### Added

- `ClassroomWorld(seed, wall_waviness)`: an 11 × 17 m cluttered classroom with one long bare wall, modelled on real hand-held camera recordings.
- `CameraMount::base_tilt()`: roll and pitch of a hand-held body (level by default), next to `base_pose()` and `base_height()`.
- `sensors/phone_imu.hpp` (`PhoneImu`): the IMU of a phone fixed to any robot with a `CameraMount` — turn rate, acceleration and orientation from its true motion, MEMS noise, the phone's own clock and the delay to the computer. Used by the simulated phones of iphone-srf and android-srf.
- Wall waviness (`WallWaviness`, `WallSegment(…, seed, waviness)`, `OfficeWorld` · `CoworkingWorld` · `MazeWorld` `wall_waviness`): seeded bends and bumps in the wall faces, seen by cameras and 3D lidar rays. `OfficeWorld` takes a seed: walls slightly out of square, hinged doors standing open. `Door` constructor with an explicit style and open angle.
- Simulator split out of the srf repository as its own repository (`include/`, `src/`, `examples/`, `tests/`, `data/`); it builds against srf-engine found next to it or through `-DSRF_ENGINE_DIR`.
- Simulator core (`srf::simulator`): `World`, `SimulationRunner` at a fixed rate, immutable snapshots for display, simulation speed control and simulated time.
- 3D rigid-body physics with MuJoCo 3.3 (contacts, friction, joints, motors); downloaded and built when it is not installed.
- Assets (`srf::simulator_assets`): maze and room worlds, pucks and obstacles, a TurtleBot3 robot with lidar, IMU and wheel encoders (optional noise).
- Qt simulator window (`srf::simulator_qt`) and the `srf_simulator` demo app (with srf-viz).
- Tests (`srf_simulator_tests`).
