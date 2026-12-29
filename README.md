English · [한국어](README_KO.md)

# srf-simulator

**Test the robot before you build the robot.** A light simulator that runs the same program as the real machine. [See it on the site](https://dooboostore-robotics.github.io/simulator).

![TurtleBot3 robots with arms drive between the desks of an office while the camera rises](docs/images/front/hero.gif)

*An office world with robots driving preset speeds. Simulation.*

| Rooms ready to use | Robots ready to use | The same program |
|---|---|---|
| <img src="docs/images/front/room.jpg" width="250" alt="A brick room with two robots"> | <img src="docs/images/front/arms.jpg" width="250" alt="A robot with three arms"> | <img src="docs/images/front/camera.jpg" width="250" alt="Color and depth image of the simulated camera"> |
| Offices, a classroom, a town, a maze. A seed changes the look of the furniture and the things in them, so each test can run in a slightly different room. | TurtleBot3 with or without its arm, UR arms, a drone, or your own from a URDF or a few lines of C++. Physics by MuJoCo. | Simulated lidar, IMU, cameras and wheels take the place of the drivers. Your navigation and mapping code does not change. |

## Try it: a robot in an office

Put a TurtleBot3 in a furnished office, drive it for two seconds and read its lidar. It prints one line for each turn of the lidar; the noise differs in every run:

```text
0.1 s: x = 26.01 m, 3.02 m free ahead
0.2 s: x = 26.03 m, 2.99 m free ahead
0.3 s: x = 26.05 m, 2.96 m free ahead
```

```cpp
#include <cstdio>
#include "srf_simulator/robots/wheeled_robot.hpp"
#include "srf_simulator/world.hpp"

using namespace srf_simulator;

int main() {
  const auto paths = with_simulator_package({});
  World office(WorldConfig::load("package://srf_simulator/worlds/office.yaml", paths));  // 30 x 18 m, desks, chairs, doors, physics
  auto body = std::make_unique<robots::WheeledRobot>(RobotConfig::load("package://srf_simulator/robots/turtlebot3_waffle_pi.yaml", paths), /*noisy*/ true);
  auto& robot = *body;
  office.add(std::move(body), srf_engine::msgs::Pose2D{26.0, 8.0, 0.0});
  robot.set_scan_callback([&](const srf_engine::msgs::LaserScan& scan) {
    std::printf("%.1f s: x = %.2f m, %.2f m free ahead\n", office.time(), robot.pose.x, scan.ranges[0]);
  });

  srf_engine::msgs::Twist forward;
  forward.linear.x = 0.2;  // m/s
  robot.set_command(forward);
  for (int i = 0; i < 200; ++i) office.step(0.01);  // 2 s
}
```

No window and no graphics card needed. MuJoCo also prints a few harmless name warnings. Build it with the `CMakeLists.txt` of [Use it in your project](#7-use-it-in-your-project), linking `srf_simulator::robots` as well. To see something move right away, run the [demo](#6-try-it).

## What is inside

> **In one line**: a lightweight simulator (2.5D, or 3D physics with MuJoCo when you turn it on) that runs the **same robot stack** as the real robot, no hardware needed. The core steps a caller-built `World` and robot at a fixed rate and produces only **immutable snapshots** for the display to read. Topic wiring (`cmd_vel`, `scan` …) is attached by the app as "hardware stubs".

![Simulator truth view — maze world, TurtleBot3, pucks, noise-free lidar (red dots)](docs/images/simulator-truth-view.png)

*Truth view of the `srf_simulator` demo. The top-left HUD shows simulation time, true pose, command and wheel angles. Red dots are the noise-free lidar. This simple view draws the robot as a block.*

![recycling-ws world built on srf-simulator: a carpeted arena with low walls, three open bins with markers, and the TurtleBot3 with its arm](docs/images/front/arena.jpg)

*A project world built on the same core: [recycling-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/recycling-ws) adds an arena, bins and objects to pick, the arm and a simulated RealSense, and runs its full robot stack (nav, MoveIt-style planning, detector) against it — `./run-simulator-vizweb.sh`.*

![multi-control-ws simulator built on srf-simulator: a brick room with a wooden and a checkered floor, two TurtleBot3 robots (one with an arm), and the simulated RealSense color and depth images on the right](docs/images/room-two-robots.jpg)

*Several robots in one room, each with its own app: [multi-control-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/multi-control-ws) — `./run-simulator.sh --world room --robots 'robot1:turtlebot-manipulator,robot2:turtlebot@1.5;0;3.14'`.*

## Flow

```mermaid
flowchart LR
  run["SimulationRunner<br/>100 steps / s"] --> world["World<br/>robot · objects"]
  world -->|true state| snap["Snapshot"]
  snap --> view["truth view"]
  world -->|sensor values| stub["hardware stub<br/>or plugin"]
  stub -->|"scan · imu"| stack["robot stack<br/>same nodes as<br/>the real robot"]
  stack -->|cmd_vel| stub
  stub -->|command| world
```

Parts, threads and one step from start to end: [architecture](docs/architecture.md). Worlds and objects as YAML files: [configuration](docs/config.md). How close the simulated sensors are to their formulas: [Measured](#measured).

## Getting started

Copy the blocks in order. They were run on macOS and on clean Ubuntu 24.04 and 26.04 machines on 2026-12-15; libjpeg was added to step 1 later.

### 1. Prerequisites

CMake 3.25 or newer, a C++20 compiler, git, zlib, zstd and libsodium (for srf-engine), libjpeg (for srf-localization). Qt 6.4 or newer for the truth view and the demo — without Qt only the simulator library builds: no tests, nothing to look at. MuJoCo is downloaded and built for you.

**macOS** — the Xcode Command Line Tools (compiler, git, zlib) and [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake zstd libsodium jpeg-turbo qt
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev libjpeg-dev qt6-base-dev
```

Tested with Apple Clang 21 (Xcode 27) + CMake 3.28 on macOS, GCC 13 + CMake 3.28 (Ubuntu 24.04) and GCC 15 + CMake 4.2 (Ubuntu 26.04); Qt 6.9 (Homebrew), 6.4 (Ubuntu 24.04) and 6.10 (Ubuntu 26.04).

### 2. Get the source

```bash
git clone https://github.com/dooboostore-robotics/srf-simulator.git && cd srf-simulator
```

### 3. Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

The first configure downloads what is not next to this repo: [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`../srf-engine`, `-DSRF_ENGINE_DIR=`, else GitHub at `-DSRF_ENGINE_GIT_TAG=main`), [srf-viz](https://github.com/dooboostore-robotics/srf-viz) for the demo's viewer window (`../srf-viz`, `-DSRF_VIZ_DIR=`, else GitHub at `-DSRF_VIZ_GIT_TAG=main`; only with Qt), [srf-localization](https://github.com/dooboostore-robotics/srf-localization) for the demo's odometry and EKF and for the tests (`../srf-localization`, `-DSRF_LOCALIZATION_DIR=`, else GitHub at `main`; always configured, and it brings [srf-tf](https://github.com/dooboostore-robotics/srf-tf) the same way), and [MuJoCo](https://github.com/google-deepmind/mujoco) 3.3.0 unless an installed MuJoCo 3.3+ is found — so it needs network access and takes a minute. `-DSRF_SIMULATOR_BUILD_DEMO=OFF` skips the demo. The truth view draws on the GPU (Qt RHI) when Qt 6.7+ with ShaderTools is found; `-DSRF_SIMULATOR_GPU=OFF` leaves that path out (at run time `SRF_SIM_RENDER=cpu` forces the CPU renderer). With Qt the USD library of the editor, [LightUSD](https://github.com/lighttransport/tinyusdz) 1.0.0, is downloaded too; `-DSRF_SIMULATOR_USD=OFF` leaves it out. For faster builds add `-G Ninja` (`brew install ninja` / `sudo apt install ninja-build`).

### 4. Build

```bash
cmake --build build -j 4
```

The first build compiles MuJoCo too (a few minutes).

### 5. Test

```bash
ctest --test-dir build --output-on-failure
```

You should see `100% tests passed, 0 tests failed out of 1` (`srf_simulator_tests`: physics, worlds, the robot, sensors, the runner).

### 6. Try it

```bash
./build/srf_simulator --duration 20
```

It logs the map (`지도: 101x139 (5.1 x 7.0 m …)`), the robot model and `Simulator: noisy=true, objects=32, nodes=6`, and two windows open: the truth view (the world as it really is) and the Qt viewer (only what the robot publishes: map, noisy scan, EKF pose, URDF). The TurtleBot drives in a circle through the maze and the demo exits after 20 s. Without `--duration` it runs until you close it and you drive with W/A/S/D. Add `--port 9000` to let the [web viewer](https://github.com/dooboostore-robotics/srf-viz#getting-started) or the [srf command](https://github.com/dooboostore-robotics/srf#getting-started) attach (all options: `--help` and [Running the demo](#running-the-demo--srf_simulator)).

On a machine without a display (SSH, a container) Qt can draw off screen:

```bash
QT_QPA_PLATFORM=offscreen ./build/srf_simulator --duration 5
```

It runs the same simulation for 5 s with the same log lines (plus Qt notices such as `This plugin does not support propagateSizeHints()`) and exits with status 0.

### 7. Use it in your project

With CMake's FetchContent (srf-engine and srf-localization come along unless your project already has `srf_engine::srf_engine` and `srf_localization::srf_localization`):

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_sim LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
set(SRF_SIMULATOR_BUILD_DEMO OFF)   # your app, not the demo
FetchContent_Declare(srf_simulator GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-simulator.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(srf_simulator)

add_executable(my_sim main.cpp)
target_link_libraries(my_sim PRIVATE srf_simulator::assets)   # + srf_simulator::qt for the truth view (Qt6)
```

Or as git submodules under `libs/` (what [srf-examples](https://github.com/dooboostore-robotics/srf-examples) does), engine first:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/srf-simulator.git libs/srf-simulator
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf-simulator)
target_link_libraries(my_sim PRIVATE srf_simulator::assets srf_simulator::qt)   # or srf_simulator::srf_simulator alone, headless
```

`GIT_TAG main` follows the latest commit; pin a commit hash for reproducible builds. How to build your own world and robot: [Extending](#extending--your-own-world-and-robot).

**Built-in objects** are files, `data/objects/<name>.yaml` (`srf_simulator_world --objects` lists them): desks, office chairs, monitors,
laptops, walls, doors, window walls, plants, litter, machines, people and more. A file says the shape, weight and physics; there is no C++ class per object. One class, `Solid`
(`objects/solid/`), makes any of them: parts that collide in MuJoCo, curved display meshes (`data/objects/meshes`, OBJ),
contact shadows, and surfaces from `data/textures` (CC0 material maps from ambientCG with normal and roughness maps,
plus images drawn by `make_generated.py`, which also draws the maps of brick, tiles, grass, rug, keyboard …; see `data/textures/LICENSE.md`). `body_type: dynamic` objects can be moved in the truth
view; `static` ones (walls, floor, ceiling) cannot. Parts with `sensed: false` are drawn only (wear marks, scratches): no lidar or depth hits. All fields: [Configuration files](docs/config.md).

```yaml
# my_world.yaml
seed: 7                      # objects without a seed of their own pick their shape from this and their name
objects:
  desk:  {extends: package://srf_simulator/objects/desk.yaml, pose: {x: 2.0, y: 1.0}}
  chair: {extends: package://srf_simulator/objects/office_chair.yaml, pose: {x: 2.0, y: 0.3, yaw: 1.57}}
```

The same from code, one object at a time:

```cpp
#include "srf_simulator/objects/solid/solid.hpp"

const auto paths = with_simulator_package({});
world.enable_physics();  // objects are MuJoCo bodies
auto desk = ObjectConfig::load("package://srf_simulator/objects/desk.yaml", paths);
desk.seed = Seed{2};  // the second entry of one_of; leave it out for the desk as written
world.add(std::make_unique<Solid>(desk), srf_engine::msgs::Pose2D{2.0, 1.0, 0.0});
```

**Recycling items and maze parts** (same library, measured from the real objects and textured with our own photos):
`coca_cola_can.yaml` and `coca_cola_can_crushed.yaml` (250 ml), `pokemon_soda_bottle.yaml`, `_bare`, `_crushed` (220 ml pentagonal PET, see-through
plastic), `emong_carton_choco.yaml` and `emong_carton_matcha.yaml`, each with `_crushed` (190 ml milk carton), `acrylic_wall.yaml`
(glossy acrylic maze panel), `cardboard_box.yaml` and `_crushed` (corrugated obstacle box), `a4.yaml` (a sheet of A4) and `a4_cross.yaml` (the same with its two folds drawn in black: laid side by side, the crosses are one A4 apart), `a4_box.yaml` (a box with that sheet on its front), `recycling_bin.yaml` (white bin, open front, AprilTag inside),
`maze_pillar.yaml` (blue connector where panels meet, aluminum profile at a free end). Every surface is closed (can dome and lid, bottle foot and cap, carton bottom and top),
checked by the `builtin_objects_are_closed_top_and_bottom` test. The carpet floor texture is `carpet_floor`.
Transparent surfaces use `Surface::opacity` / `RobotVisual::opacity` or a texture with alpha.

**Normal and roughness maps** are drawn in the robot camera images (GPU and CPU renderer) as well as in the GPU truth views.
Put them next to the colour image with the same extension: `photo.jpg`, `photo_normal.jpg` (OpenGL convention: green = up in
the image) and `photo_rough.jpg` (white = rough), and give `photo.jpg` as the texture. Both are read as plain values, without sRGB
conversion. `gloss` is how strongly a surface reflects, roughness is how far that reflection spreads (0 = narrow and bright,
1 = wide and faint). `Surface::roughness` / `RobotVisual::roughness` gives one value for the whole surface and replaces the
`_rough` map (use it for surfaces without a map; values per material, taken from the measured maps, are in `roughness.hpp`). Code that fills a `render::Material` itself sets `normal_map`, `rough_map` or `roughness`. Without any of
them a camera image is the same as before, pixel for pixel. The maps change only the colour image: depth, object ids and
lidar see the plain shape. `RenderOptions::surface_maps = false` leaves them out. URDF robots have no maps (URDF materials carry a colour, STL and
COLLADA (`.dae`, with the colours of its materials) meshes are drawn without textures) but a roughness: rubber for `wheel` links, plastic for the rest. Every provided object has a map or
a value on every surface (`every_provided_object_has_its_images_and_a_roughness` test). Round surfaces, STL meshes included, are shaded
smoothly and edges sharper than 40° stay sharp (`smooth_normals`).

**Metal**: `Surface::metallic` / `RobotVisual::metallic` / `render::Material::metallic` (0 – 1, default 0; `SolidPart::metal()` sets 1).
Metal has no diffuse light: its colour is its reflectance (F0), and it mirrors the lamps and the sky and ground light of the scene in the
mirror direction, spread by `gloss` and roughness. Other objects do not appear in it: there is no environment image or ray tracing. Use it
for bare aluminium, steel, chrome and brass; painted metal, rust and printed cans have a non-metal surface and stay 0. A picture next to
the texture, `photo_metallic.jpg` (white = metal), gives each place its own value; a `metallic` number replaces it. Metal is drawn in camera
images (GPU and CPU) and in the 3D windows, not by the CPU (QPainter) window, which has no lighting. At 0 an image is the same as before, pixel
for pixel; depth, ids and lidar never change, and `surface_maps = false` leaves it out too. A real depth camera often loses depth on shiny metal; the
simulator does not model that. `only_bare_metal_objects_are_metallic` lists the provided objects that have metal parts.

**A seed picks a shape.** The `one_of` of an object file holds its other shapes (a dented can, a chair of another colour, wear marks). `seed: 0` is the object as written, 1 the first entry of `one_of`.
An object without a `seed` picks from the `seed` of the world and its own name, and uses 0 when the world has none. Robots have none. Details: [Several shapes](docs/config.md#several-shapes-one_of-and-seed).

### 8. Troubleshooting

- **No `build/srf_simulator`** — Qt was not found (`srf/simulator: Qt6를 찾지 못해 SimulatorWindow/앱은 건너뛴다` in the configure output). Install Qt and configure again; with a CMake that is not from Homebrew add `-DCMAKE_PREFIX_PATH="$(brew --prefix qt)"`.
- **`Could NOT find JPEG`** — install `libjpeg-dev` (Ubuntu) or `jpeg-turbo` (Homebrew); if CMake still misses the Homebrew one, add `-DCMAKE_PREFIX_PATH="$(brew --prefix jpeg-turbo)"`.
- **`qt.qpa.xcb: could not connect to display`** — there is no display; use `QT_QPA_PLATFORM=offscreen` as above, or run it on a desktop session.
- **Configure fails in MuJoCo's dependencies with `Compatibility with CMake < 3.5 has been removed`** — only with CMake 4 and an old cache; this repo sets `CMAKE_POLICY_VERSION_MINIMUM=3.5` for MuJoCo itself, so delete `build/` and configure again.
- **The first configure is slow or fails while cloning** — srf-engine, srf-viz and MuJoCo with its dependencies come from GitHub. Check the network/proxy, or put srf-engine and srf-viz checkouts next to this repo.
- **`CMake 3.25 or higher is required`** — install a newer CMake from [Kitware's APT repository](https://apt.kitware.com/) or with `pip install cmake`.
- **The machine slows to a crawl or the compiler gets killed during the build** — with the default Makefile generator, `-j` without a number starts every compile job at once, which is why the build commands here say `-j 4`. Raise the number if you have more cores and RAM (about 1 GB per job), or configure with `-G Ninja`, which picks a sensible number by itself.

## When to use it

- To run navigation, SLAM or control nodes without a robot, or without worrying about breaking one
- To recreate **the same situation every time** with the same seed for regression tests (`--seed`)
- To toggle sensor noise (encoder slip, IMU bias, lidar dropout) and see how well an algorithm holds up (`--no-noise`)
- To compare the truth (simulator) and what the robot believes (EKF, map) **side by side**

A world has one of two levels of physics. By default it stops at **circle/box collisions on a floor plane + ray casting**. After `World::enable_physics()` it runs MuJoCo: 3D bodies, contacts, friction, joints and motors. If you need more than that, use a tool like Gazebo or Isaac.

## Diagram — simulation loop and engine topics

```mermaid
flowchart TB
  subgraph SIM["Simulation thread (100 Hz)"]
    direction TB
    POST["tasks queued<br/>with post()<br/>(e.g. move<br/>a puck)"] --> STEP["World::step(dt)<br/>① tick()<br/>② collisions<br/>③ push out<br/>of walls"]
    STEP --> LIS["listeners<br/>set the clock<br/>record a snapshot"]
  end
  subgraph ROBOT["WheeledRobot (SimulatorRobot)"]
    TICK["tick()<br/>diff drive<br/>lidar 10 Hz<br/>IMU 100 Hz<br/>(+ noise)"]
  end
  STEP -.-> TICK
  LIS --> STORE[("SnapshotStore<br/>immutable")]
  STORE --> VIEW["Qt truth view<br/>SimulatorWindow (16 ms)"]

  subgraph APP["Demo app glue (examples/demo)"]
    BR["RobotBridge node"]
    MP["MapPublisher node"]
  end
  TICK -- "scan / imu callbacks" --> BR
  BR -- "scan · imu<br/>joint_states" --> ENG(("SRF engine<br/>topics"))
  ENG -- "cmd_vel" --> BR
  BR -- "set_command()" --> TICK
  MP -- "map · tf_static<br/>slam_status" --> ENG
  VIEW -- "W/A/S/D → cmd_vel" --> ENG
  ENG --> NODES["robot stack<br/>same nodes as<br/>the real robot:<br/>odometry<br/>EKF<br/>robot_state_<br/>publisher"]
  ENG --> VIZ["viewers<br/>Qt · web · TUI"]
```

The key point is that **the two worlds are separate**.

| | Truth (simulator core) | What the robot knows (SRF topics) |
|---|---|---|
| Produced by | `World`, `SimulatorRobot` | the app's hardware stub (`RobotBridgeNode`) + robot nodes |
| Noise | none | added by the stub / robot model |
| Viewed in | `SimulatorWindow` (truth view) | `VizWindow` / web / TUI |
| Knows about topics | **no** (independent of srf topics) | yes |

## Running the demo — `srf_simulator`

A demo that puts a TurtleBot3 Waffle Pi in a maze world and attaches the same nodes as the real robot (odometry, EKF, robot_state_publisher). Two windows open: the truth view and the [Qt viewer](https://github.com/dooboostore-robotics/srf-viz/blob/main/README.md).

Build it as in [Getting started](#getting-started) (needs Qt6; srf-engine and srf-viz are used from next to this repo or fetched), then:

```bash
./build/srf_simulator                       # two windows + keyboard driving
./build/srf_simulator --port 9000         # let other devices (web viewer, srf command) connect
```

Inside an srf workspace, srf's own build picks this repo up automatically when it sits next to srf (`../srf-simulator`, override with `-DSRF_SIMULATOR_DIR=`); the binary is then `build/simulator/srf_simulator`.

| Option | Default | Meaning |
|---|---|---|
| `--port PORT` | off | Listen on `0.0.0.0:PORT` via PeerNetwork. The [web viewer](https://github.com/dooboostore-robotics/srf-viz/blob/main/docs/web.md), [srf command](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli.md) and [TUI](https://github.com/dooboostore-robotics/srf-viz/blob/main/docs/tui.md) connect here |
| `--seed N` | 42 | Random seed for the look of the objects and for the noise |
| `--no-noise` | (noise on) | Turn off sensor noise |
| `--zoom DIST` | — | Camera distance for both views |
| `--duration SEC` | infinite | Exit after this time |
| `--screenshot PATH` | — | After `duration` (default 4 s), save the Qt viewer window as PNG and exit |
| `--screenshot-sim PATH` | — | Same, for the truth view |
| `--headless` | — | Exit after 4 s if `--duration` is not given (see "Caveats" below) |
| `-h`, `--help` | | Usage |

In screenshot mode or with `--duration`, the robot starts circling at `v=0.16, w=0.28` right away (that is how the truth view at the top was taken).

```bash
# How to retake the images in this document
./build/srf_simulator --duration 8 --screenshot viz.png --screenshot-sim truth.png
```

### Truth view controls

| Input | Action |
|---|---|
| `W/A/S/D`, arrows | Drive (published on the `cmd_vel` topic — does not touch the robot directly) |
| `Q` / `Z` | Drive speed ×1.25 / ÷1.25 (0.25–4×) |
| `F` | Toggle follow robot |
| `L` | Toggle lidar display |
| `T` | Ceiling: auto → always shown → always hidden |
| `C` or `R` | Reset camera |
| Left drag / wheel | Orbit / zoom |
| Right or middle drag | Pan (relative to the view direction) |
| `Alt`+drag | Move an object (`Alt+Shift` for height). Only in an app that sets `SimulatorView::set_move_object_handler`; the demo does not |
| `Alt`+wheel | Rotate the object under the cursor (15° per step), same condition |
| `Esc` | Close window |

### Topics published by the demo

| Topic | Type | Publisher | Rate |
|---|---|---|---|
| `scan` | `sensor_msgs/LaserScan` (360 beams, 0.12–3.5 m) | RobotBridge | 10 Hz |
| `imu` | `sensor_msgs/Imu` | RobotBridge | 100 Hz |
| `joint_states` | `sensor_msgs/JointState` (wheels) | RobotBridge | 50 Hz |
| `cmd_vel` (subscribed) | `geometry_msgs/Twist` | RobotBridge | — |
| `map` | `nav_msgs/OccupancyGrid` (0.05 m) | MapPublisher | latched |
| `slam_status` | `std_msgs/String` = `localization` | MapPublisher | latched |
| `tf_static` | `map → odom` + URDF fixed joints | MapPublisher, robot_state_publisher | latched |
| `robot_description` | URDF string | robot_state_publisher | latched |
| `odom` | `nav_msgs/Odometry` | diff_drive_odometry (wheel encoders) | |
| `odometry/filtered`, `tf` | EKF output (odom + IMU angular velocity) | ekf_filter_node | |

Time comes from `SimulatedTimeSource`. The world time becomes the engine clock at every step, so node `now()` and timers follow simulation time.

## Sensors

| Sensor | Implementation | Noise (`noisy=true`) |
|---|---|---|
| Lidar (LDS-01) | `World::ray_distances()` — ray casts against wall boxes + cylinder objects that span the sensor height; with `enable_physics()` against the real 3D shapes. 360 beams, 10 Hz, 0.12–3.5 m, mount x=-0.064 m · height 0.132 m (`turtlebot3_manipulation`: x=-0.024 m, 0.122 m, to make room for the arm) | range σ 0.01 m, 1% dropout |
| IMU (MPU-9250) | Body angular velocity and acceleration, 100 Hz | gyro σ 0.01 + bias 0.005 + bias random walk, accel σ 0.05 + bias 0.02 |
| Wheel encoders | Wheel angle → `joint_states` | 4096-tick quantization, left/right slip σ 0.05, scale -1% / +1.5% (none of these with `enable_physics()`: there the angle is exact and the wheels slip by contact) |
| 3D lidar | `sensors/lidar_3d.hpp` (`SimulatedLidar3d`), an extra plugin for a physics world: `PointCloud2`, defaults from the Livox Mid-360 data sheet (20 000 rays, 10 Hz, 0.1–40 m) | range σ 0.02 m |
| Phone IMU | `sensors/phone_imu.hpp` (`PhoneImu`): the IMU of a phone fixed to a robot with a `CameraMount`, with its own clock and delay | MEMS noise and bias |
| Camera | **none** of its own. `mounts::CameraMount` gives a camera simulator the robot's camera pose (see [Ready-made robots](#ready-made-robots)) | — |

The lidar respects object height: pucks lower than the sensor are invisible to it, as are held objects (`held`) and objects carried on the robot (`on_robot`).

## Architecture and how it works

```mermaid
classDiagram
  class World {
    +add_wall(Wall)
    +add(unique_ptr~WorldObject~, pose?) WorldObject
    +step(dt)
    +ray_distance(x, y, angle, height)
    +ray_distances(x, y, angles, height, out)
    +push_out(x, y, radius)
    +walls() / objects() / time()
  }
  class WorldObject {
    pose, radius, height, z
    mass, friction
    is_static, movable, graspable, held, on_robot
    sides, color
    +tick(time, dt)
    +kind() string
  }
  class SimulatorRobot {
    +state()* RobotState
  }
  class Simulator {
    +Simulator(Context&, World&, SimulatorRobot&, SimulatorOptions)
    +start() / stop()
    +runner() SimulationRunner&
    +snapshots() SnapshotStore&
  }
  class SimulationRunner {
    +add_listener(fn)
    +post(fn)
    +step_once()
  }
  class SnapshotStore {
    +set(shared_ptr~const SimulatorSnapshot~)
    +latest()
  }
  World "1" o-- "*" WorldObject
  WorldObject <|-- SimulatorRobot
  SimulatorRobot <|-- WheeledRobot
  WheeledRobot <|-- ArmRobot
  SimulatorRobot <|-- FlyingRobot
  WorldObject <|-- Solid
  Simulator --> World
  Simulator --> SimulationRunner
  Simulator --> SnapshotStore
```

- **`World`** — wall boxes (`Wall`, turned by `yaw`) and objects. `step(dt)` runs ① `tick()` on every object ② circle-circle collisions (moving objects push each other) ③ push out of walls, in that order. Independent of srf topics. With `enable_physics()` the order is `tick()` (motor commands) → MuJoCo step → `sync()` of each object, and the 2D circle collisions are not used.
- **`WorldObject`** — one cylinder/prism on the floor. `sides` of 3, 4, 6 or 32 draws a triangle, square, hexagon or circle; 0 leaves it out of the snapshot.
- **`SimulatorRobot`** — `WorldObject` + `state()` (command, joints, true lidar, 3D pieces for display `RobotVisual`). The robot moves itself, so `movable=false`.
- **`SimulationRunner`** — a thread that steps the world at a fixed interval, paced to real time. **Only this thread touches the world.** Other threads (UI etc.) queue work with `post(task)`, which runs before the next step.
- **`Simulator`** — takes `World&` + `SimulatorRobot&` and connects the Runner and `SnapshotRecorder`. The constructor throws if the robot was not first added with `World::add()`. `SimulatorOptions::step_hz` defaults to 100. For several robots, construct it with `World&` only and call `add_robot(robot, app)` per robot (each robot gets its own `srf_engine::App`); `add_plugin(plugin)` attaches simulated hardware (`sim_plugin.hpp`).
- **Immutable snapshots** — every step builds a new `SimulatorSnapshot` (time, robot pose/command/wheels, object list, true lidar, RobotVisual) and swaps it in as `shared_ptr<const …>`. The display (Qt thread) just grabs the pointer with `latest()`, so it never blocks the simulation and never sees torn values.
- **Qt truth view** — `SimulatorWindow` (separate library `srf_simulator::qt`) redraws the latest snapshot every 16 ms: on the GPU (Qt RHI) when available, otherwise with QPainter (`SRF_SIM_RENDER=cpu` forces QPainter). The core knows nothing about Qt. A side panel (`QWidget`) can be injected.
- **`SceneWindow`** (`srf_simulator::scene`, only when Qt6 OpenGLWidgets is found) — a second truth window that draws with the same 3D renderer as the robot cameras, with a robot chooser, pause (Space), speed (`[` `]`) and scene editing. The demo uses the lighter `SimulatorWindow`.
- **Mounts** (`include/srf_simulator/mounts/`) — the places where simulated hardware attaches to a robot: `DriveMount`, `LidarMount`, `CameraMount`, `ArmMount`. A robot implements the ones it has; a hardware simulator from another repository reads them through `RobotSlot::mount<…>()`.
- **Headless** — `srf_simulator::srf_simulator` (core) and `srf_simulator::assets` build without Qt. For tests or training without a display, link only the core and run `Simulator` (`tests/test_sim.cpp` does this).

| CMake target | Contents | Depends on |
|---|---|---|
| `srf_simulator::srf_simulator` | World / Runner / Snapshot / Simulator, MuJoCo physics | `srf_engine::srf_engine` (no Qt) |
| `srf_simulator::assets` | `Solid` and the files under `data/` (objects, worlds), WheeledRobot, FlyingRobot, RobotBuilder, URDF export | `srf_simulator::srf_simulator` |
| `srf_simulator::render` | 3D scene renderer (truth view and robot cameras) | `srf_simulator::srf_simulator`, Qt6 Gui |
| `srf_simulator::robots` | Arm, ArmRobot, ArmCollision | `srf_simulator::assets` + `srf_simulator::render` (Qt6) |
| `srf_simulator::qt` | SimulatorWindow (truth view) | Qt6 Widgets |
| `srf_simulator::scene` | SceneWindow (3D truth window), when Qt6 OpenGLWidgets is found | `srf_simulator::render`, Qt6 Widgets / OpenGL |
| `srf_simulator` | Demo app | the above + `srf_viz::qt`, `srf_localization`, `SRF_BUILD_EXAMPLES=ON` |

## Extending — your own world and robot

### Building a world

A world is a YAML file:

```yaml
# corridor.yaml
gravity: 9.81
objects:
  wall_left:  {body_type: static, shape: box, size: [4.0, 0.05, 0.25], color: [0.9, 0.9, 0.9], pose: {y: 2.0}}
  wall_right: {body_type: static, shape: box, size: [4.0, 0.05, 0.25], color: [0.9, 0.9, 0.9], pose: {y: -2.0}}
  barrel:     {extends: package://srf_simulator/objects/barrel.yaml, pose: {x: 1.0, y: 0.5}}
```

```cpp
World world(WorldConfig::load("corridor.yaml", with_simulator_package({})));   // physics on
```

Prefer a window to a text file? `./build/srf_simulator_editor` starts with an empty space and its axes: [The editor](#the-editor). Look at it without a window: `srf_simulator_world corridor.yaml --picture corridor.png`. Everything a file can say: [Configuration files](docs/config.md). A world without physics is still built in code: `World world; world.add_wall({0.0, 2.0, 2.0, 0.025, 0.25});` (center_x, center_y, half_x, half_y, height).

Ready-made worlds, `package://srf_simulator/worlds/<name>.yaml`:

| World | What it is |
|---|---|
| `maze` | 4.48 × 6.37 m maze with pucks |
| `room` | empty rectangular room |
| `office` | 30 × 18 m office: corridor, open desk area, two meeting rooms, four rooms to the north |
| `coworking` | 22 × 14 m coworking office, 2.9 m ceiling |
| `classroom` | 11 × 17 m cluttered classroom, size and walking path taken from real hand-held camera recordings, one long bare wall |
| `arena` | 4.8 × 4.4 m acrylic maze on carpet |
| `blue-maze`, `blue-maze-2` | acrylic mazes with blue connectors |
| `brick-room` | 5 × 4 m brick room |
| `town` | 12 × 12 m crossroads with houses and a hot-air balloon |
| `recycling-facility` | 2.4 × 2.0 m acrylic maze with three bins |
| `recycling-plant` | 24 × 14 m sorting plant: a running conveyor with sorters, a forklift and walking workers, bales, a robot cell |
| `cabinet` | a cabinet with drawers and a door on joints |

A `seed` in the world changes what the objects look like. When the world has layouts (`one_of`, see [docs/config.md](docs/config.md#several-layouts-of-a-world)) it also picks one of them. Without layouts, places and door angles stay; to move something, write a file that `extends` the world and gives only the new `pose`.

### The editor

`srf_simulator_editor` makes and changes these files in a window: `./build/srf_simulator_editor [world.yaml | object.yaml] [--package name=folder] [--lang ko|en]`. The **Language** menu switches between English and Korean while it runs, keeps what is not saved, and remembers the choice. Without a file it starts with an empty space and its axes.

![The editor: what is in the world on the left, the 3D view in the middle, the properties of the chosen object on the right, the files with pictures below](docs/images/editor.png)

- **Menu**: open a world, open an object, new world, new object, save, save as, import URDF or USD, export USD, package folders, quit.
- **Files** (below): the objects, robots and worlds of every package, with pictures. Drag one into the view to place it: on the floor or on top of what is under the cursor. A robot gets its `robots` entry too and always stands on the floor. Double-click an object to change it in a window of its own, a world to open it here. A file opened from the menu is kept under *My objects* or *My worlds*. An orange ● marks changes that are not saved; the open world shows them already.
- **Textures**: the file list shows the textures that come with the program and *My textures*, as pictures. Add your own (png, jpg) by dropping them on the list or with *Add textures* in the menu. The list only remembers where a picture is and copies nothing: *Save as* copies it into the `textures/` of that world. Drop one on a shape, or choose a shape and double-click the texture. One picture covers `texture_size` (1 m if not given). `_normal`, `_rough` and `_metallic` pictures next to it come along.
- **Import URDF** (Ctrl+I, or drop the file into the view): every link becomes an object and every joint a joint of ours, so shapes, collision and axes can be changed. Joint type, axis, limits, damping, friction and mass are the same afterwards. Links without mass on a fixed joint join their parent; collision meshes become boxes, cylinders and balls that fit; `mimic`, planar joints and `.dae` meshes do not come along. A message says what changed. To use a URDF as it is, name it in the `urdf` field instead.
- **Export URDF** (Ctrl+Shift+E, in the window of an object): writes `<name>_description/`, a ROS 2 package with `urdf/<name>.urdf` and its meshes. URDF has no place for textures (a shape gets the average colour), springs, softness, motion and the starting position of a joint; a message says what stayed out.
- **Import USD** (Ctrl+I, or drop the file into the view, or give it on the command line): pick a `.usd`, `.usda`, `.usdc` or `.usdz`, for example one of NVIDIA's [SimReady assets](https://huggingface.co/datasets/nvidia/simready-assets) (download the whole folder of the asset and pick the file in `simready_usd/`). It becomes an object of ours in `Documents/srf-simulator/objects/<name>/`, a `.yaml` with its meshes and pictures, and the original is no longer needed. Shape, material, mass, friction and rebound come along. The collision shape is made for you: one box, cylinder or ball if it fits, else boxes, and a bin stays hollow. What could not be brought is said in a message. Bodies held by joints become objects inside the object, each with its own weight, place and `joint` (hinge or slider, with limits, damping, spring and how far it is open now). Joints we do not have (ball, distance, free) and rings of joints do not come along; collision shapes written as box, cylinder, capsule or ball are taken as they are. Animations and materials other than UsdPreviewSurface do not come along. Keep to the license of the model: a `LICENSE.txt` next to it is copied, SimReady asks for attribution (CC BY 4.0).
- **Export USD** (Ctrl+E, in the main window and in the window of an object): writes the open world or object as `.usdz` (one file, pictures inside), `.usda`, `.usd` or `.usdc` (a folder with `textures/`). Shapes, materials, collision shapes, mass, friction, rebound and joints go in, in metres with z up, with colours painted into the pictures so that every program shows them. A URDF robot goes in with its links, weights, inertia, collision shapes, joints, limits and motors, as an articulation. Scripted motion, softness, the light of lamps and the other shapes of `one_of` stay out; a message says which.
- **3D view**: click to choose, then drag the arrows (move along x, y, z) the rings (turn about x, y, z) or the white square (size). Things that can move and robots can also be dragged by their body at once; walls and floors only after a click, so that looking around does not move them. Drag empty space to look around, right drag to shift, wheel to zoom, right click for a menu. *Snap* works in steps of 5 cm, 15° and 0.1 of size.
- **Collision shapes** (C): shown as green see-through shapes. Choose one and drag the square on a face to change its size. *Add part > Collision shape* adds one; *Make collision shapes* in the right-click menu fits them to what is seen. `solid_…` parts collide and are not seen.
- **Joints and bones** (window of an object, B): a bone runs from a joint to the middle of what it moves. The *Joint* menu makes the chosen thing turn, turn without end, slide or stay fixed; a part is taken off and joined. On the chosen joint drag the yellow knob (position), the white ones (limits) or the purple one (the axis, any direction; it catches on x, y, z, and with *Snap* on every 45°). Drag a thing onto another in the tree to put it inside, *Joint only* (O) moves the joint and leaves the shape, *Try the joints* (P) moves them all.
- **G, R, S**: move, turn, resize with the mouse; then X, Y or Z for one axis, a number for an exact value, Enter or click to finish, Esc to stop. 1, 3, 7, 0 look from the front, the side, the top, a corner.
- **Animation**, made the way animation programs do it: press **+ Make it move** below the view, move the red line to a moment, then drag or turn the thing in the view. That moment is recorded as a key. The view has a red frame while you do this; Esc or **● Edit motion** goes back to the place in the file.
  - Whole objects, things on a joint (drag the door itself) and objects in a world all work the same. An object without a joint can roll or slide as a whole.
  - The timeline has one row for each position and rotation, or one for a joint. The number in front of a row is the value at the red line; typing one makes a key too. ◆ is a key; ◇ means nothing is written there, so it is the place in the file.
  - Drag a ◆ to move it, drag an empty place to choose several, double-click a row to add one, right-click for copy, paste and remove. Dragging past the end makes the motion longer. **Length** stretches all of it.
  - Keys: Space plays, ← → step (with Shift to the next key), K adds a key, Delete removes, Ctrl+C / Ctrl+V copy.
  - Once, on and on, or there and back is chosen above the timeline; the rest of the CSS words are in the properties.
  - **Speed curves**: the top row of the timeline draws the curve between each two keys. Click one (or the curve button): choose even, smooth, slow start, slow end, overshoot, pull back or jump, or drag the two blue points to make your own. **Use for all keys** gives every part the same one.
  - The **Motion** button also has ready ones: up and down, turn on and on, back and forth.
- **Goes along a path** (right click, in a world): drag the points on the floor, press the small ring between two to add one, right-click a point to rest there, come backwards or remove it.
- **Tree** (left): everything in the world or object. Double-click opens the file an object comes from.
- **Properties** (right): a bright name is written in this file, a dim one comes from `extends`; ✕ goes back to the inherited value. Drag the letter or arrow before a number to change it. The YAML text is in the second tab. A wrong value is explained in red and the last good picture stays.
- **Double-click** an object to edit its file. One that is written in the world itself has none: the editor offers to make it.
- **Shapes and seed**: the tabs above an object are its shapes (`Original`, `shape_2 · seed 1` …). `+` adds one; double-click a tab to rename it, right-click to duplicate or remove it. The original is what stands there without a seed (seed 0 is the original too), and the other shapes inherit from it: pale fields are inherited, only what you change belongs to the shape, and `✕` goes back. A part you remove is gone in that shape only (right-click → Bring back). **Try a seed** just shows the shape a number picks (🎲 = any number). The world window has the seed of the world and 🎲 Roll in the same row; the fields hold, for each object, its seed, its shape and why it has that shape. A shape can move in its own way too, and so can the things inside it: a drawer can be longer, open further, have another motion or be missing in one tab only.
- **Layouts of a world**: a world has the same tabs. Each is another layout, `Original`, `layout_2 · seed 1` …, and the seed of the world picks one. Move, add or remove objects in a tab and only that layout changes; robots are in all of them.
- **Play** (▶, Ctrl+P) runs the physics of the world. W A S D drive the chosen robot (the first one if none is chosen); drag a movable thing to push it. Space pauses, the speed goes from 0.25 to 10 times. Stop puts everything back where the file says: nothing of the run is saved.
- **Keys**: Ctrl+Z / Ctrl+Shift+Z undo and redo, Ctrl+D duplicate, Delete remove, F2 rename, F see the chosen one, Shift+F see all (Cmd on a Mac).
- **Saving**: overwrite or save under another name. Files that come with the library are saved under another name only.
- **Save as makes a folder of its own**: `my_room.yaml` becomes `my_room/my_room.yaml` with everything it uses next to it, also what comes with the simulator: `objects/`, `meshes/`, `textures/`, `robots/` (URDF and its meshes) and the license files. Nothing in it points outside, so the folder can be moved, zipped or given away. Plain *Save* writes only the open file: things placed from the list after that still point to where they come from, until the next *Save as*.

### GOD mode: step into the running world

In the simulator window and in the editor, the **GOD mode** button (G; in the editor it starts Play first) puts a hand where the pointer is. People do things to a robot's world that it did not ask for; this is how to do them.

| Tool (1 – 7) | Left button | |
|---|---|---|
| Hand | click: slap · hold: press · hold and drag: rub, roll | the number beside the hand is the measured force |
| Hammer | the same, three times the blow | |
| Wind | hold: blow | pushes what it reaches, not what stands behind |
| Drop | click: drops the chosen thing | from the list or any object file |
| Earthquake | hold: shakes the ground | |
| Water | hold: pours | |
| Rain | hold: rains around the pointer | |

The right button picks up with every tool: move it, turn the wheel to raise it, let go while moving to throw it. Doors and drawers are pulled by the place you hold; robots too. Dragging where nothing can move (floor, walls) turns the view (left) or shifts it (right) as usual; wind, quake, water and rain use the left button on the floor too, so there the right button turns the view (also while the left one is held). Esc leaves.

- **Strength** is in newtons (1 – 1000, the slider, or the wheel while pressing). A slap is that force for 0.1 s, picking up takes ten times that force, wind is the force on 0.1 m² close by, an earthquake shakes with 0.1 m/s² for each newton.
- It is physics, not editing: the hand is a 1 kg body, so soft things give way under it and heavy things stay. Cameras and lidars of the robots see it.
- **Slippery and rough floors**: drop `slippery_plate`, `rough_plate` or `water_puddle`. They are 2 – 3 mm thin objects with their own friction, so a wheel rolls onto them.
- **Water and rain are small balls** (160 at most, each for 2 s), not a fluid: they push light things and the sensors see them, but they do not fill a cup, make waves or wet the floor (drop a puddle for that).
- The hand is larger when you look from far. While the simulation is paused the hand stands still too.
- It needs a world with 3D physics. `WorldConfig` never contains the hand; things that were dropped are ordinary objects. In code: add `God` (`god.hpp`) to the world and write its `GodLink`.

### Building a robot

```cpp
#include "srf_simulator/robot.hpp"

class MyRobot final : public srf_simulator::SimulatorRobot {
 public:
  MyRobot() { radius = 0.2; height = 0.15; }
  void tick(double time, double dt) override {
    // integrate pose from the command, sample sensors (ray cast via World* world: world->ray_distances(...))
  }
  srf_simulator::RobotState state() const override {
    srf_simulator::RobotState s;
    // fill s.scan_ranges, s.scan_pose, s.visuals (Box/Cylinder pieces)
    return s;
  }
};
```

### Attaching to the engine

```cpp
#include "srf_simulator/simulator.hpp"

MyWorld world;
auto* robot = static_cast<MyRobot*>(world.add(std::make_unique<MyRobot>()));   // add to the world first

srf_simulator::Simulator simulator(app.context(), world, *robot);   // if the Context uses SimulatedTimeSource, the clock follows too
simulator.start();
auto snapshot = simulator.snapshots().latest();                     // for display / telemetry
```

The app wires up topics. To use the same robot stack as the real robot, write simulation stub nodes with **the same topic interface** as the real hardware drivers — the demo's `examples/demo/robot_bridge_node.cpp` is an example (`cmd_vel` → `set_command`, sensor callbacks → `scan`/`imu`, timer → `joint_states`). The stub (or robot model) adds sensor noise; the truth view draws the noise-free snapshot.

To attach a panel to the truth view:

```cpp
#include "srf_simulator/simulator_window.hpp"

auto* arm_panel = new ArmPanel(robot);  // a QWidget built by the app
srf_simulator::SimulatorWindow window(world.walls(), simulator.snapshots(), node, "cmd_vel", {arm_panel});
```

## Ready-made robots

A robot is one file, `data/robots/<name>.yaml`: it names the URDF, which gives the shape, and holds what the URDF does not say (wheel size, motors, sensors, arm, friction of the links). A world puts it under `robots` ([fields](docs/config.md#robots-robots)). Three classes run any of them:

| Class | What it simulates |
|---|---|
| `robots::WheeledRobot` | Differential drive, lidar, IMU, wheel encoders, a `CameraMount` for a camera (see [Sensors](#sensors)). In a physics world (`World::enable_physics`) its body is built from its URDF and driven by wheel velocity motors; otherwise it moves kinematically |
| `robots::ArmRobot` | `WheeledRobot` + an arm: position motors with a trapezoid profile, a force-limited two-finger gripper, self-collision checking from the SRDF (`ArmCollision`), grasp detection (both fingers touching). Without `drive` it is an arm fixed to the floor |
| `robots::FlyingRobot` | Follows a body-frame `Twist` (`linear.x/y/z`, `angular.z`) with a 0.3 s time constant. Climbs to `altitude`; `linear.z` moves the target height (0–10 m, 0.5 m/s). Flies over walls and objects lower than itself. No roll, pitch or thrust. The only sensor is its odometry (`set_odom_callback`, 50 Hz, drifts when `noisy`) |

| Files | Robot |
|---|---|
| `turtlebot3_waffle_pi` | ROBOTIS TurtleBot3 Waffle Pi |
| `turtlebot3_manipulation` | Waffle Pi + OpenMANIPULATOR-X. No RealSense: a robot with more sensors is a file of its own that names its own copy of the URDF / SRDF |
| `ur5e`, `ur3e` | 6-axis UR arms without a tool. The motor gains of the UR3e are estimates |
| `drone` | srf's simple drone |

The demo app uses `turtlebot3_waffle_pi` only. `World::push_out(x, y, radius, bottom)` skips walls no higher than `bottom`. An exception thrown inside a runner step is printed to stderr and the simulation keeps running.

Shared helpers in `srf_simulator::robots`: `RobotBuilder` (builds a robot body in MuJoCo from bodies, geoms, hinges, slides and motors), `ArmCollision` (self-collision check from a URDF + SRDF), `export_urdf()` (writes a built body as URDF text) and `UrdfRobotVisualizer` (draws a URDF's visuals in the truth view).

### Robot descriptions (URDF)

`data/robots/<maker>/<ROS package>/` holds the descriptions of the robots srf-simulator provides: `robotis/turtlebot3_description` (Waffle Pi, meshes), `robotis/open_manipulator_x_description` (arm, meshes), `robotis/turtlebot3_manipulation_description` (the combination of the two, plus an SRDF), `universal_robots/ur_description` (UR5e, UR3e), `drone_description`.
They are a service, a starting point: the simulator does not claim they match any real robot. An app copies the one it starts from into its own folder and changes it for its robot (sensors, brackets, limits). `package://` meshes of stock parts are still found here (`resolve_package_path`). `robot_description(relative)` and `robots_directory()` give the files.

## Measured

2026-12-23, on a laptop (GPU: RTX 5060 Laptop), simulated, one run of `srf_simulator_tests` (58 tests passed, 77 s). Not measured yet: how much faster than real time a world can run and its CPU load, on a laptop or on a robot's computer, and a simulated sensor against the same real one.

| What | Measured |
|---|---|
| camera image, GPU against CPU renderer | mean difference 0.001 of 255 levels; at most 0.002 % of the pixels differ by more than 3 |

## Caveats and limits

- **2.5D by default**: collisions only between circles (objects) and boxes (walls) on the floor plane, no slopes or joint dynamics. `World::enable_physics()` turns on MuJoCo (3D contacts, friction, joints, motors).
- The demo's map ignores `Wall::yaw`: a turned wall would be drawn unturned on `map` (its maze has none).
- **No camera of its own**: the built-in sensors are lidar, IMU and wheel encoders. A robot's camera comes from a camera simulator that attaches through `CameraMount`.
- The demo's `--headless` does not hide windows (Qt windows still open; it only sets the exit time to 4 s). On a machine without a display, use `QT_QPA_PLATFORM=offscreen` or build your own app that links only the core.
- Instead of SLAM, the demo assumes the map is known and publishes `map → odom` as a static TF.
- `SimulationRunner` on its own defaults to 60 Hz; through `Simulator` it uses `SimulatorOptions::step_hz` (default 100 Hz).
- It runs paced to real time by default. `SimulationRunner::set_speed(x)` (reached through `Simulator::runner()`) sets the pace: 2.0 = twice as fast, up to 200×, 0 = paused; the step size stays the same. If steps fall slightly behind, it runs several back to back to catch up; if it falls more than 250 ms behind, it drops that time instead of catching up. `step_once()` steps by hand.

## Related documents

- [Viewers (viz)](https://github.com/dooboostore-robotics/srf-viz/blob/main/README.md) — Qt / web / TUI viewers to attach to the simulator
- [srf command](https://github.com/dooboostore-robotics/srf/blob/main/docs/srf-cli.md), [recording and playback](https://github.com/dooboostore-robotics/srf/blob/main/docs/bag.md) — record simulation data for regression tests
- [Engine concepts](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README.md) — Context, time sources, nodes
- [Peer network](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network.md) — connect to other devices with `--port`

## Source locations

- `include/srf_simulator/` — `world.hpp`, `physics.hpp`, `robot.hpp`, `runner.hpp`, `snapshot.hpp`, `simulator.hpp`, `sim_plugin.hpp`, `simulator_window.hpp`, `sensors/`, `mounts/`
- `src/` — implementation, mirroring `include/srf_simulator/` (`window/simulator_window.cpp` is the Qt truth view)
- `data/objects/`, `data/worlds/`, `data/robots/` — ready-made objects, worlds and robots (YAML, meshes, URDF, SRDF) · `src/config/` reads them, `src/objects/solid/` and `src/robots/` run them
- `examples/demo/` — `srf_simulator` demo (`main.cpp`, `robot_bridge_node.*`, `map_publisher_node.*`)
- `tests/test_sim.cpp` (core, robots), `test_lidar_3d.cpp`, `test_phone_imu.cpp`, `test_surface_maps.cpp`, `test_config.cpp`, `test_library.cpp` (every file under `data/`), `test_seed.cpp`
- `tools/` — `object_gallery.cpp` (target `srf_simulator_object_gallery`: pictures of the provided objects), `world.cpp` (target `srf_simulator_world`: runs a world file without a window)
- `src/main.cpp`, `src/editor/` — the editor (target `srf_simulator_editor`): `documents` (open files, undo, save), `stage` + `drawing` (the 3D view, the pictures), `library` (the files), `outline` (the tree), `inspector` + `fields` (the properties), `windows`
- `src/robots/urdf_convert.cpp` — URDF to an object and back (`import_urdf`, `export_urdf`)
- `src/usd/` — USD in and out (target `srf_simulator::usd`): `usd_import` (`import_usd(file, folder)`: reads it and writes the object), `collision_fit` (the collision shapes), `usd_export` (`export_usd(world, file)`)

## Layout

```
include/srf_simulator/   public headers (namespace srf_simulator)
src/                     implementation, same tree as include/
examples/demo/           srf_simulator demo app
tests/                   unit tests
tools/                   run a world without a window, object gallery
data/                    objects, worlds and robots (YAML, meshes, textures)
docs/                    architecture, images
```

CMake targets: the table in [Architecture and how it works](#architecture-and-how-it-works).

## License

MIT — see [LICENSE](LICENSE).

Some robots under `data/robots/` keep the license of their source. The meshes of `data/robots/pollen_robotics/` are **not for commercial use** (CC BY-NC-SA 4.0); delete that folder if you need to. See [Robot descriptions](data/robots/README.md#licenses).
