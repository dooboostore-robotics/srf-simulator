# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Fixed

- Two cameras on one robot: the second took the first one's callback and the first stayed dark. `CameraMount::set_camera_callback(camera, callback)` and `CameraClock::set(camera, callback)` now take the camera that asks, each has its own callback, and an empty one detaches only that camera. Robots with their own mount pass the new argument on.
- Desks with a built-in drawer unit tipped by 4 cm: the unit floated 8 cm above the floor; it now stands on a plinth. `ArcDesk` closed by end panels fell forward; it has a middle panel too.
- `CoworkingWorld`: loose pedestals were placed inside a desk's drawer unit or a curved desk's leg and shot out by up to 1 m; they are now placed clear of both (`Desk::drawer_side`, `ArcDesk::leg_angles`).
- `Cabinet`: drawer handles floated in front of the drawer and knobs stuck out past the width given. `OfficeChair`: the most reclined backs reached past the footprint.
- `OfficeChair` and `CarpetFloor` repeated the same shape for neighbouring seeds; the seed now cycles through their variants. The same seed gives another chair or carpet than before.
- `FloorTape` with warning stripes looked for a missing image (drawn pink).
- Spheres, capsule ends, dented cans and robot STL meshes were shaded flat, one normal per triangle, in camera images.
- CI on Linux built no tests at all: they need Qt, which was not installed. It is now, and CTest fails when there is no test.
- Normal maps in the truth views were lit upside down (green, up in the image, was taken as down): bumps now look raised on every side.
- `Door`: a door resting open had its physics body (collisions, lidar rays) in the closed position while it was drawn open; the body now stands where it is drawn.
- Builds with CMake 4 and current GCC when MuJoCo is fetched: `CMAKE_POLICY_VERSION_MINIMUM 3.5` for its qhull, and `-Wno-error` on the `mujoco` target (MuJoCo 3.3.0 sets `-Werror`; GCC 15 / C23 headers warn in `engine_print.c`).

### Changed

- `srf_simulator` opens its port with `--port PORT` (was `--server PORT`).
- Colour images of provided objects with bare metal parts change (door handles and metal doors, window and partition frames, silver laptops, monitor stands, chair columns, can lids, …): they are drawn as metal and look darker than before from most angles. Depth, object ids and lidar do not change.
- Colour images of provided objects change: brick, roof and floor tiles, grass, rug, town ground, building facade, keyboard, cardboard and `carpet_floor` have normal and roughness maps, and surfaces without a map have a roughness by material (`roughness.hpp`), robots included. `SimulatorWindow` uses these values as well.
- Robot camera images draw the normal and roughness maps of a surface, as the truth views do. Colour images of worlds whose textures have maps (office, coworking, classroom, …) change; images of materials without maps, depth, object ids and lidar do not. `RenderOptions::surface_maps = false` gives the earlier images.
- The demo's nodes end in `Node`: `RobotBridge` → `RobotBridgeNode`, `MapPublisher` → `MapPublisherNode` (`examples/demo/robot_bridge_node.hpp`, `map_publisher_node.hpp`).
- Headers, namespace and CMake targets renamed to `srf_simulator`: `srf_simulator/...`, `srf_simulator::`, targets `srf_simulator::srf_simulator`, `srf_simulator::assets` and `srf_simulator::qt` (were `srf/simulator/`, `srf::simulator`, `srf::simulator_assets`, `srf::simulator_qt`). Engine types are `srf_engine::` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.
- One-step build: srf-engine is fetched from GitHub when it is not next to the repo (`SRF_ENGINE_GIT_TAG`, default `main`); README quick start in one command line.

### Added

- `metallic` (0 – 1, default 0) on `render::Material`, `RobotVisual` and `Surface`, and `SolidPart::metal()`: no diffuse light, reflection in the colour of the metal, of the lamps and of the sky and ground light. Drawn by camera images (GPU and CPU), the truth views and `SimulatorWindow`.
- `smooth_normals(Mesh&, crease)`: vertex normals joined across seams and separate triangles, kept apart at edges sharper than the crease angle. `SolidPart::rough(value)`.
- `make_generated.py --maps` draws the normal and roughness maps of the generated images and of our cardboard and carpet photos.
- `roughness` (0 smooth – 1 rough) on `render::Material`, `RobotVisual` and `Surface`: one value for a whole surface where there is no roughness map.
- Motor torque can be switched off: `ArmMount::set_arm_torque` and `DriveMount::set_wheel_torque` (ignored by default), done by `TurtleBot3WafflePi` and `TurtleBot3Manipulation` with `Physics::enable_actuator`. The limp arm sags and can be moved by hand; switched on again it holds the pose it is in.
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
