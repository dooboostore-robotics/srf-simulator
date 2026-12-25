English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: One thread steps one `World` at a fixed rate. After every step it sets the clock of each robot's app and stores a new immutable snapshot. Windows only read snapshots; whatever changes the world from outside goes through `SimulationRunner::post()`. The library itself starts no node: the app connects a robot to topics.

## Parts

```mermaid
flowchart LR
    subgraph SIM["Simulator"]
        RUN["Simulation<br/>Runner"] --> W["World<br/>objects · robots"]
        W --> P["Physics<br/>(MuJoCo)"]
        W --> REC["Snapshot<br/>Recorder"]
    end
    W -->|"mounts and<br/>callbacks"| PL["plugins and<br/>hardware stubs"]
    PL -->|topics| APP["srf_engine<br/>App, one<br/>per robot"]
    REC -->|SnapshotStore| WIN["truth windows"]
```

| Part | Code | What it does |
|---|---|---|
| world | `world.hpp` | `World` owns the walls and the `WorldObject`s; `step(dt)` moves everything on by one step. Knows no topic |
| physics | `physics.hpp` | Only after `World::enable_physics()`: one MuJoCo model for the whole world, 2 ms time step. Adding or removing a body compiles the model again before the next step; joints with the same name keep their state |
| robot | `robot.hpp`, `mounts/` | `SimulatorRobot` is a `WorldObject` that also gives its `state()`. The places for hardware are interfaces it implements: `DriveMount`, `LidarMount`, `CameraMount`, `ArmMount` |
| runner | `runner.hpp` | `SimulationRunner`: the thread, the pace (`set_speed`), the queue (`post`), the listeners |
| simulator | `simulator.hpp`, `robot_slot.hpp` | `Simulator` ties one world, one runner and one or more robots together. A `RobotSlot` is one robot with its app |
| plugins | `sim_plugin.hpp`, `sensors/` | `ISimPlugin`: simulated hardware (camera, lidar, motor board) from this or another repository; finds its place with `RobotSlot::mount<…>()` |
| snapshot | `snapshot.hpp` | `SnapshotRecorder` builds a `SimulatorSnapshot` after each step, `SnapshotStore` holds the newest one |
| renderer | `render/` | Draws the scene for robot cameras and `SceneWindow`, on the GPU (EGL on Linux, CGL on macOS) or on the CPU |
| windows | `window/`, `view/`, `scene/` | `SimulatorWindow` (light, from snapshots) and `SceneWindow` (3D, with editing) |
| assets | `worlds/`, `objects/`, `robots/` | Ready-made worlds, objects and robots |

## Threads

| Thread | Started by | Does | Shared data |
|---|---|---|---|
| simulation | `SimulationRunner::start()` | posted tasks, `World::step`, sensor callbacks, listeners. The only thread that touches the world while the runner runs | the queue of `post()` (mutex) |
| Qt | the app | draws `SnapshotStore::latest()`, sends `cmd_vel` | the snapshot pointer (mutex); `SharedScene` (mutex) for `SceneWindow` |
| executor of srf-engine | the app | node callbacks, for example `cmd_vel` → `set_command` | the robot's command (mutex in the ready-made robots) |
| lidar worker | `SimulatedLidar3d` | casts the rays of one scan and hands out the cloud | `RaySnapshot`, its own copy of the poses |
| raster workers | the CPU renderer, for one image | draw bands of rows, then end (4 by default, `threads` in the render options) | none: each has its own rows |

Without `start()` no thread is made: `step_once()` runs one step on the caller's thread (tests do this), and an exception goes to the caller. Only the thread of the runner catches it.

Sensor callbacks and listeners run inside the step, so slow work there slows the simulation down. Hand it to another thread, as the 3D lidar does.

## Flow

One step, then what happens when something goes wrong:

```mermaid
sequenceDiagram
    participant U as window or node
    participant R as SimulationRunner
    participant W as World
    participant H as stub or plugin
    participant S as SnapshotStore
    U->>R: post(task)
    Note over R: the next step begins
    R->>W: run the posted tasks
    R->>W: step(dt)
    W->>H: tick of each object: sensor callbacks
    alt physics on
        Note over W: MuJoCo steps, then<br/>sync of each object
    else physics off
        Note over W: circles push each other,<br/>then out of the walls
    end
    R->>R: set the clock of every app
    R->>S: a new snapshot
    U->>S: latest()
    alt a task, tick or listener throws
        Note over R: prints the error, drops the<br/>rest of this step, goes on<br/>with the next one
    else more than 250 ms late
        Note over R: drops the lost time
    end
```

- An exception ends that step where it was thrown: tasks queued behind it are lost, and there may be no snapshot for that step.
- `post()` never waits for the step. While the runner is paused or stopped the tasks stay in the queue until the next step.
- `add_robot` throws `std::invalid_argument` when the robot was not first added with `World::add()`, and `std::logic_error` after `start()`.
- `add_plugin` calls the plugin's `initialize` at once. `shutdown` is called in reverse order when the `Simulator` is destroyed, not by `stop()`. The app owns the plugins and keeps them alive longer than the `Simulator`.

## States

`SimulationRunner`:

```mermaid
stateDiagram-v2
    [*] --> Stopped
    Stopped --> Running: start()
    Running --> Paused: set_speed(0)
    Paused --> Running: set_speed(x), x above 0
    Running --> Stopped: stop()
    Paused --> Stopped: stop()
```

- The speed is kept over `stop()` and `start()`: after a stop at speed 0, `start()` begins paused.
- While paused the thread waits and simulated time stands still, so timers of nodes that use the simulated clock stand still too.
- A new speed takes effect at once, also in the middle of a wait. The step length stays the same.

## Messages

This repository defines no message. The sensors and the demo nodes use `sensor_msgs` (LaserScan, Imu, JointState, PointCloud2), `geometry_msgs/Twist`, `nav_msgs` (Odometry, OccupancyGrid), `tf2_msgs/TFMessage` and `std_msgs/String` of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf_engine/msgs.hpp`), which have the fields of the ROS 2 messages. The demo's topics are in the [README](../README.md#topics-published-by-the-demo).
