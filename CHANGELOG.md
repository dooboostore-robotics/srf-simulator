# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- `limp` of an object (`cell`, `stiffness`): film, paper, cloth. It folds and crumples under a hand and stays crumpled, drawn as one skin. `Solid::pierced` tells whether a finger went through it.
- `grip_stiffness` of an object: how hard it is between gripper pads, whatever it weighs. Left out, nothing changes.
- `ArmMount::arm_joints()`: the names of the arm joints, in the order of `arm_state()`. A plugin finds its joints by name.
- A robot whose URDF starts at a link named `world` (a robot fixed to the floor in ROS) can be loaded.
- Robots: Boston Dynamics Spot (with and without arm) and a look-alike of the electric Atlas, Unitree Go2, G1 and H1, Pollen Robotics Microduck (meshes not for commercial use), Franka Panda, SO-101, OpenArm, Crazyflie 2 and Skydio X2 ([list and licenses](data/robots/README.md)). `drone` has a new look, same size and collision shape.
- `legs` in a robot file: a body that is not fixed and stands on its joints (same fields as `arm`). It takes a push or falls. Walking is up to the app.
- `drive.tire` (`elasticity` in MPa, `thickness` in m): tires that flatten under the load they carry. The body leans to the loaded side, weight moves in turns, a flat tire rolls less far. Drawn flattened; `SimulatorRobot::tires` gives load, depth and pressure. In the editor under *Add a property › Wheels*.
- The editor imports USD files (`.usd`, `.usda`, `.usdc`, `.usdz`): from the menu, by dropping them into the view or from the command line. The importer (`srf_simulator::usd`, `import_usd`) writes an object with its meshes, pictures, mass, friction and collision shapes. Bodies joined by hinges and sliders become objects inside the object with their `joint`. `-DSRF_SIMULATOR_USD=OFF` leaves it and its reader LightUSD out.
- The editor exports the open world or object to USD (`.usdz`, `.usda`, `.usd`, `.usdc`) with materials, collision shapes, mass, friction and joints (`export_usd`). A URDF robot goes out with its links, inertia, joints, limits and motors.
- `drive.motor.max_speed` of a wheeled robot: the fastest its wheel motors turn (rad/s). Left out: no limit.
- *Save as* in the editor makes a folder that stands alone: every object, mesh, picture and URDF in use is copied next to the file, also those of the simulator, and nothing points outside.
- `WheeledRobot::move_to` puts the robot somewhere else, `hold` keeps it lifted or tilted by hand until released. Its lidar, camera and IMU follow the tilt of the body.
- Objects `a4`, `a4_cross` and `a4_box`: a sheet of A4 and a box with one on its front, a target of known size.

### Fixed

- The editor read memory that was already gone when a part was moved or taken off an object with other shapes (`one_of`).
- A mesh that a URDF uses more than twice with different scales lost its mirroring: the right hand of OpenArm had one finger 12 cm beside its place, in the physics and in the picture.
- The same world with the same seed did not always end the same: the contact pairs with floor and grippers stood in the order of memory addresses, so a tumbling object could come to rest elsewhere in another run. They stand in the order of their names now.
- Lidars (that of a wheeled robot and the 3D lidar) looked through every other robot in the world. They pass only their own housing now (`Physics::ray`, `RaySnapshot::ray` and `rays`, `lidar_cast` take that body, `own`): the rest of the robot they are on, its arm, legs or basket, reflects the light and hides what is behind it, as on the real one. An app whose robot stands in its own light needs the filter of the real driver (`body_filter` of `lds03-srf`).
- Robots were drawn upright on the floor whatever the physics did: one that leaned or fell over looked as if it stood. They are drawn where their body is.
- A position motor starts where its joint is placed. It pulled towards 0 for the first step, which threw a standing robot 9 cm up.
- The provided TurtleBots slipped 3 – 8 % when they turned, as if their wheels stood 290 – 300 mm apart instead of 288: the flat cylinders of the URDF rub over their width. They roll on the middle of the tire now (`shape: ellipsoid` for the wheel links).
- `WheeledRobot::hold` held a robot with such wheels up to 14 mm above the ground, depending on how far the wheels had turned.
- Flying robots went through every wall and building of a world file; only walls added in code stopped them.
- The truth view cut off everything more than 40 m from the eye: seen from far, the back of `office` was missing.
- The drawn ground ended 20 m from the origin: in the east 9 m of `office` cameras and depth sensors saw no floor. It reaches 50 m now.
- `town`, `brick-room`, `office`, `coworking`, `classroom`, `maze` and `room` were drawn too bright (white pavement, neon grass) by `srf_simulator_world`: they have a `lighting` of their own. Application windows still use the light the application sets.
- The CPU truth view painted contact shadows as white plates.
- Small wheelie bins: the label was tilted the wrong way and half inside the bin. Crushed cartons showed white gaps at the corners. `reception_counter`: trim floated in front of the counter in three shapes. The object gallery draws objects made from a URDF.
- `package://` in a URDF: the App's `packages` come first (`ObjectConfig::packages`, `RobotMesh(…, packages)`), then the package of the URDF and the robots of this library. Another name stops with that name; the folder next to it is no longer guessed.
- A `color` below 0 or above 2 is refused; `[255, 0, 0]` was taken as it was. Above 1 brightens a texture (`box_stack.yaml`).
- Soft objects (`flex`) held 1 – 2 times the friction written: contacts on the shell pushed the object harder than the robot pressed (MuJoCo 3.3.0) and pad edges caught on the faces between the layers of the shell. `Physics::step` corrects both; `grip_friction: 0.5` now slips at 0.49 – 0.55. The class values of `stiffness` are lower to keep the same dents.
- `restitution` is the measured rebound now, for boxes, cylinders and balls (0.2 – 0.8 within 0.04 when dropped from 0.3 m or more; it used to give 0.39 for 0.3 and 0.14 for 0). An object with `restitution` and no `contact_time` gets a contact time of 0.005 s.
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

- The texts are in `configs/lang/` (were in `artifacts/lang/`).
- **Breaking: paths without `./`.** As in srf-engine, `./x` and `../x` start at the file they are written in and a bare `x/y` at the base folder of the App. `load`, `save` and the editor take `Paths` (`AppConfig::paths()`) instead of `Packages`; `with_simulator_package` takes and returns it. The editor writes `./`.
- **Breaking: a robot is one file.** `<name>_robot.yaml` is gone; `<name>.yaml` holds the URDF and how the robot moves. A world writes it once, under `robots` with its `pose`: no body under `objects`, no `object` field. Physics files put the values of its links under `robots.<name>.objects`. `RobotConfig` has the body in `object`, `MakeRobot` and the robot classes take one `RobotConfig`.
- **Breaking: objects, worlds and robots are files, not classes.** All object classes (`Desk`, `OfficeChair`, `CocaColaCan`, `Puck`, `BoxObstacle`, …), world classes (`worlds::OfficeWorld`, `MazeWorld`, …) and robot classes (`robotis::TurtleBot3WafflePi`, `robotis::TurtleBot3Manipulation`, `robotis::OpenManipulatorX`, `Drone`, `universal_robots::build_ur_arm`) are gone. Use `Solid(ObjectConfig::load("package://srf_simulator/objects/<name>.yaml", with_simulator_package({})))`, `World(WorldConfig::load("package://srf_simulator/worlds/<name>.yaml", …))` and `robots::WheeledRobot` · `ArmRobot` · `FlyingRobot` with `data/robots/<name>.yaml`. `Solid::put`, `config()` and `apply` move and change an object; `World::find` and `World::remove` replace lists kept by the world classes.
- **Breaking: `generator` in object files and `library_generators()` are gone.** Sizes that a generator took freely are the sizes in the files; write another file with `extends` for another size. `{crushed: true}`, `{brand: false}`, `{wavy: true}` … are files of their own (`*_crushed.yaml`, `plain_*.yaml`, …).
- **Breaking: `wall_waviness` is gone** with the wall classes, and a world's seed no longer moves furniture or opens doors: it picks shapes only.
- `one_of` holds the other shapes of an object: seed 0 is the object as written, 1 the first entry. An entry says only what differs, `null` takes a part away. Without a seed on the object and on the world every object is as written.
- `srf_simulator` (demo) has no `--pucks`: the maze is `worlds/maze.yaml`. `srf_simulator_generate_robot_urdfs` is gone; the URDF files are the source.
- `srf_simulator` opens its port with `--port PORT` (was `--server PORT`).
- `OfficeWorld`: a partition stood in the desks beside it, now 0.24 m further away. `CoworkingWorld`: the wall above a door was in the door leaf, now it starts at 2.15 m. Recordings, maps and scores of these two worlds made before cannot be compared with new ones.
- `ClassroomWorld`: the floor outlets moved 0.45 m back, behind the chairs; `CoworkingWorld`: floor outlets moved by up to 0.21 m and paired monitors stand 0.1 m further apart. The lids and monitors collide now and stood inside a chair or each other. Maps and recordings of these two worlds made before differ there.
- Twenty objects are drawn in more detail: desk, table, chair, monitor, laptop, desk lamp, stool, bench, bookshelf, cabinet, potted plant, planter, olive tree, hedge, barrel, crate, reception counter, pedestal, partition, curved desk. Sizes, masses and collision shapes are the same; colour and depth images of worlds with them change.
- `OfficeChair` is drawn in more detail (two-wheel casters, levers, seams, quilted, mesh or low back, fabric colours by seed); size, mass and collision shapes are the same. Colour and depth images of worlds with office chairs change.
- Monitors, laptops, desk lamps, plant stems, the open lid of a floor outlet and the 45 cm stool collide and are seen by lidar rays at the height they are drawn; leaves, branches and the 7 mm cable do not. `rug` files lie flat; `wavy`, `floor_x` and `floor_y` make one follow `WavyFloor`.
- The `friction` of a movable object works on everything it touches, not only on the floor: the side that has one wins over the side that has none, and when both have one the larger counts. Gripper pads are the exception: only `grip_friction` changes the grip. Objects without `friction` behave as before.
- Colour images of provided objects with bare metal parts change (door handles and metal doors, window and partition frames, silver laptops, monitor stands, chair columns, can lids, …): they are drawn as metal and look darker than before from most angles. Depth, object ids and lidar do not change.
- Colour images of provided objects change: brick, roof and floor tiles, grass, rug, town ground, building facade, keyboard, cardboard and `carpet_floor` have normal and roughness maps, and surfaces without a map have a roughness by material (`roughness.hpp`), robots included. `SimulatorWindow` uses these values as well.
- Robot camera images draw the normal and roughness maps of a surface, as the truth views do. Colour images of worlds whose textures have maps (office, coworking, classroom, …) change; images of materials without maps, depth, object ids and lidar do not. `RenderOptions::surface_maps = false` gives the earlier images.
- The demo's nodes end in `Node`: `RobotBridge` → `RobotBridgeNode`, `MapPublisher` → `MapPublisherNode` (`examples/demo/robot_bridge_node.hpp`, `map_publisher_node.hpp`).
- Headers, namespace and CMake targets renamed to `srf_simulator`: `srf_simulator/...`, `srf_simulator::`, targets `srf_simulator::srf_simulator`, `srf_simulator::assets` and `srf_simulator::qt` (were `srf/simulator/`, `srf::simulator`, `srf::simulator_assets`, `srf::simulator_qt`). Engine types are `srf_engine::` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.
- One-step build: srf-engine is fetched from GitHub when it is not next to the repo (`SRF_ENGINE_GIT_TAG`, default `main`); README quick start in one command line.

### Added

- `scale` for an object in a world, an object inside an object and a part of any shape (it was only for a mesh). It reaches everything inside; the mass stays as written. Objects with a `urdf` (robots) do not take it.
- The editor plays the world: ▶ runs the physics, keys drive the chosen robot, things can be pushed with the mouse, stop puts everything back.
- `srf_simulator_editor`: a window that makes and changes worlds and objects, starting from an empty space: drag files from the list into the 3D view, move, turn and resize things with arrows, rings and a square. Files of the library are saved under another name only.
- `SceneEdits::select`, `grabs`, `place`: a truth view where a click chooses an object and dragging it needs no Ctrl. `SceneEdits::handles`: arrows and a ring on the chosen object. `SharedScene::camera`: the camera the view draws with. `SharedScene::look` points the view at a place. `pick_surface` finds the visible surface under a pixel.
- `one_of` in object files: an object can vary without C++; `seed` picks the shape. Curved shapes are OBJ meshes in `data/objects/meshes`.
- Worlds as files: `arena`, `brick-room`, `classroom`, `coworking`, `maze`, `office`, `recycling-facility`, `room`, `town`.
- Robot files: `body`, `drive`, `lidar`, `imu`, `arm`, `fly`, `noise`. `belt` (a top that carries what lies on it), `joint.stiffness`, `joint.walk` and `joint.idle` (legs, arms and wheels that move with the way covered or with time), `density` and `scanned` on parts.
- Messages in English or Korean by the language of the system (`artifacts/lang/*.yaml`, a language is one file).
- `data/worlds/recycling-plant.yaml`: a 24 × 14 m recycling plant, and its objects: `worker`, `jumbo_bag`, `pallet`, `box_stack`, `pallet_boxes`, `bale`, `steel_column`, `bollard`, `roller_shutter`, `sign`, `hopper`, `baler`, `wheelie_bin`, `mesh_cage`, `workbench`, `fire_extinguisher`, `sorting_basket`.
- `path` in object files: the object goes along points and waits for robots. `articulated: false`: joints inside an object are set stiff. `recycle` on the conveyor belt.
- `srf_simulator_world --view x,y,z,x,y,z --fov <degrees>`, and it prints how much faster than real time the world ran.
- `office_chair.yaml` is a base, a seat that swivels and five casters that turn and roll. An object written directly inside an object with `one_of` has the seed of that object.
- `forklift` (forks raised by a joint, wheels that roll and steer, brake on) and `conveyor` (its belt carries what lies on it by friction, `speed`) as object files, and `fittings.hpp`: bolts, tyres, rims, feet, tubes and cushions shared by objects.
- `about: {source, license}` in object files: where an imported model comes from.
- `soft` in object files: the object gives way when a robot presses it, and a dent stays beyond `yield`. Values for the can, the bottle and the carton are in `*_soft.yaml`; `Solid::kept_after()` and `dented()` are the places to override. Objects without `soft` do not change.
- Saving a config starts from the text of the file it was read from and changes only the lines whose value differs, so comments and one-line `{…}` notation stay, also under another name. New files are written the way people write them: short maps on one line, no quotes where none are needed. `load` of `WorldConfig` · `ObjectConfig` · `PhysicsConfig` can read texts that are not saved yet (`texts`).
- `metallic` (0 – 1, default 0) on `render::Material`, `RobotVisual` and `Surface`, and `SolidPart::metal()`: no diffuse light, reflection in the colour of the metal, of the lamps and of the sky and ground light. Drawn by camera images (GPU and CPU), the truth views and `SimulatorWindow`.
- `smooth_normals(Mesh&, crease)`: vertex normals joined across seams and separate triangles, kept apart at edges sharper than the crease angle. `SolidPart::rough(value)`.
- `make_generated.py --maps` draws the normal and roughness maps of the generated images and of our cardboard and carpet photos.
- `roughness` (0 smooth – 1 rough) on `render::Material`, `RobotVisual` and `Surface`: one value for a whole surface where there is no roughness map.
- Motor torque can be switched off: `ArmMount::set_arm_torque` and `DriveMount::set_wheel_torque` (ignored by default), done by `TurtleBot3WafflePi` and `TurtleBot3Manipulation` with `Physics::enable_actuator`. The limp arm sags and can be moved by hand; switched on again it holds the pose it is in.
- `CameraMount::base_tilt()`: roll and pitch of a hand-held body (level by default), next to `base_pose()` and `base_height()`.
- `sensors/phone_imu.hpp` (`PhoneImu`): the IMU of a phone fixed to any robot with a `CameraMount` — turn rate, acceleration and orientation from its true motion, MEMS noise, the phone's own clock and the delay to the computer. Used by the simulated phones of iphone-srf and android-srf.
- Simulator split out of the srf repository as its own repository (`include/`, `src/`, `examples/`, `tests/`, `data/`); it builds against srf-engine found next to it or through `-DSRF_ENGINE_DIR`.
- Simulator core (`srf::simulator`): `World`, `SimulationRunner` at a fixed rate, immutable snapshots for display, simulation speed control and simulated time.
- 3D rigid-body physics with MuJoCo 3.3 (contacts, friction, joints, motors); downloaded and built when it is not installed.
- Assets (`srf::simulator_assets`): maze and room worlds, pucks and obstacles, a TurtleBot3 robot with lidar, IMU and wheel encoders (optional noise).
- Qt simulator window (`srf::simulator_qt`) and the `srf_simulator` demo app (with srf-viz).
- Tests (`srf_simulator_tests`).
