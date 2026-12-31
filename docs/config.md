# Configuration files

[한국어](config_KO.md)

A world is a YAML file. It is enough to bring the world back: `srf_simulator_world <world.yaml> --picture out.png` runs it without a window. Lengths are in m, angles in rad, weights in kg, times in s. An unknown field stops the program with the file, the field and the names it knows.

| File | Holds | Read with |
|---|---|---|
| world | `gravity`, `seed`, `ground`, `lighting`, `objects`, `robots`, `one_of` | `WorldConfig::load` |
| object | one object, used with `extends` | `ObjectConfig::load` |
| robot | one robot: `urdf` and how it moves, used with `extends` ([below](#robots-robots)) | `RobotConfig::load` |
| physics | `ground`, `objects`, `robots`: measured values that cover those of the world (`--physics`) | `PhysicsConfig::load` |

```yaml
seed: 7
ground: {friction: 0.6}
objects:
  desk: {extends: package://srf_simulator/objects/desk.yaml, pose: {x: 2.0}}
  can_1: {extends: package://srf_simulator/objects/coca_cola_can.yaml, pose: {x: 0.5, yaw: 0.3}, friction: 0.35}
  can_2: {extends: package://srf_simulator/objects/coca_cola_can_crushed.yaml}
```

Paths (`extends`, `mesh`, `texture`, `urdf`, `srdf`): `./x` and `../x` start at the file they are written in, a bare `x/y` at the base folder of the App ([srf-engine](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README.md#paths-in-settings-files)), `package://<name>/…` at that package. `extends` takes over a file; only the fields that differ are written. `name: null` removes an inherited object. `srf_simulator_world --objects` lists the object files. Ready-made worlds are in `data/worlds/`: `arena`, `blue-maze`, `blue-maze-2`, `brick-room`, `cabinet`, `classroom`, `coworking`, `maze`, `office`, `recycling-facility`, `recycling-plant`, `room`, `town`. In code: `World world(WorldConfig::load("package://srf_simulator/worlds/office.yaml", with_simulator_package({})));`

## Objects

| Field | Meaning |
|---|---|
| `body_type` | `static` or `dynamic` (can be pushed and picked up; needs `mass`) |
| `pose` | `x`, `y`, `z`, `roll`, `pitch`, `yaw` of the middle of the underside, relative to the parent. `static` turns by `yaw` only |
| `shape` … | one shape: `box` (`size`), `cylinder` · `capsule` (`radius`, `height`), `sphere` (`radius`), `mesh` (`mesh`; drawn only) |
| `scale` | how many times as large (1). It reaches everything inside: parts, lights, the `objects` in it with their places, and how far their `prismatic` joints go; a `scale` inside is multiplied by it. `mass` (kg), speeds, `soft` and `path` stay as written. Not for an object with a `urdf` |
| `parts` | several shapes by name, each with its own `pose` and `scale` |
| `one_of` | other shapes; `seed` picks one, see below |
| `seed` | which shape: 0 = the object as written, 1, 2, … = the entries of `one_of`. Only with `one_of` |
| `soft` | the object gives way when a robot presses it, see below. Only on `dynamic` without `joint`; without it the object is hard |
| `limp` | the object folds and crumples (film, paper), see [below](#limp-objects-limp). Only on `dynamic` without `joint`, not with `soft`; it needs a visible `mesh` |
| `objects` | objects inside this one, named `parent/child` |
| `joint` | how this object is attached to its parent: `type` (`fixed`, `revolute`, `continuous`, `prismatic`), `axis`, `limit`, `damping`, `friction`, `position`, `stiffness` (a spring back to `position`: a door that closes by itself), `walk` (see [`path`](#objects-that-move-by-themselves-path)) |
| `articulated` | `false` sets every joint inside this object stiff where it stands: one body, quicker to simulate. For worlds with many chairs |
| `animation` | moves by itself through keyframes, with the words of CSS, see [below](#animation). On an object with a joint that moves, or a `dynamic` object directly in the world; not with `path`, `belt` or `soft` |
| `path` | the object goes along `points`, see below. Only on a `dynamic` object directly in the world, not with `soft` |
| `belt` | the top of this object flows along +x and carries what lies on it by friction: `speed` (m/s, negative = backwards), `recycle`. For an object joined to its parent by a `prismatic` joint along x |
| `about` | `source`, `license`: where an imported model comes from. Kept in the file, not used |
| `urdf` | links and joints from a URDF; `objects` then covers its links by name. `package://` in it: the App's `packages`, the URDF's own package, or a robot of this library |

Fields of one shape besides its size: `color`, `texture`, `texture_size` (m), `gloss`, `roughness`, `metallic`, `opacity`, `contrast`, `emission`, and

| Field | Meaning |
|---|---|
| `collides` | `false`: nothing touches it. A `mesh` never collides |
| `visible` | `false`: only physics and sensors know it |
| `sensed` | `false`: lidar and depth rays go through it |
| `scanned` | `true` on a `mesh`: rays meet the mesh itself, not the colliding shape |
| `density` | share of the weight of the object compared with its other parts (1) |
| `overhead` | `true`: hidden when a room is viewed from above (ceilings, lamps) |

### Physics

Leave a field out to keep the value of the code.

| Field | Meaning |
|---|---|
| `mass` | kg |
| `friction` | sliding, against everything it touches. The side that has one wins over the side that has none; when both have one the larger counts. Robot grippers are the exception |
| `grip_friction` | sliding against gripper pads |
| `grip_stiffness` | N/m, how hard the object is between gripper pads: the force at each touching point per meter of depth. Left out, the depth depends on the weight: the fingers sink centimeters into an object of a few grams. Not for `soft` objects |
| `torsional_friction`, `rolling_friction` | m, against turning on the spot and rolling. On a `dynamic` object only against the ground |
| `restitution` | the ratio of speeds, after the bounce / before, 0 up to 1. The height goes with its square: 0.6 dropped from 1 m comes back to 0.36 m. On a `dynamic` object only against the ground |
| `contact_time` | s, how soft the contact is (smaller is harder). 0.02, or 0.005 when `restitution` is given |

**Limits**

- A `static` object with `restitution` or `contact_time` but no `friction` covers the `friction` of what lies on it (1.0 counts), and an object with its own `friction` bounces less on it. Give the static object a `friction` as well.
- `restitution` as height, √(height reached / height dropped), measured with boxes, cylinders and a ball at a step of 2 ms:

| Written | dropped 0.1 m | 0.3 m | 1 m | 0.3 m with `contact_time: 0.02` |
|---|---|---|---|---|
| 0.1 | 0.00 | 0.07 – 0.13 | 0.08 – 0.14 | 0.00 |
| 0.2 | 0.04 – 0.06 | 0.19 | 0.18 – 0.19 | 0.03 – 0.05 |
| 0.3 | 0.18 – 0.20 | 0.30 – 0.31 | 0.29 – 0.30 | 0.22 – 0.23 |
| 0.6 | 0.54 – 0.55 | 0.62 | 0.60 | 0.58 |
| 0.8 | 0.77 – 0.78 | 0.82 | 0.81 | 0.78 – 0.79 |

## Robots (`robots`)

```yaml
robots:
  pak: {extends: package://srf_simulator/robots/turtlebot3_manipulation.yaml, pose: {x: 0.7, y: 0.7}}
```

A robot is one file and stands under `robots`, not under `objects`. Its name is the name of the App; an object of the same world cannot have it too.

| Field | Meaning |
|---|---|
| `urdf` | required. Shape, size, weight and joint limits come from it |
| `pose` | where it stands. Only `x`, `y` and `yaw` |
| `objects` | values for links of the URDF, by name (`mass`, `friction`, `joint` …) |
| `body` | `link`, `radius`, `height`, `center_of_mass`, `friction`, `joint_damping`, `joint_armature` of the whole body |
| `drive`, `arm`, `legs`, `fly` | two wheels, an arm, a body that stands on its joints, flying. At least one. `legs` takes the fields of `arm` with every joint of the body and goes with none of the others: the body is not fixed to the floor. Its standing pose: `objects: {<link>: {joint: {position: 0.9}}}` |
| `drive.tire` | `{elasticity, thickness}`: rubber (MPa) of that thickness (m) around each wheel. How far it flattens, how long the contact is and the pressure in it follow from the load on the wheel and the size of its cylinder in the URDF. The side that carries more sinks more: the body leans, weight moves to the outer wheel in a turn, and a flat tire rolls less far per turn. Rubber is 2 – 5, foam 0.03 – 0.3 (rules of thumb). A TurtleBot on 4 mm of rubber sinks only 0.1 mm. Left out: rigid wheels. No sideways flex, no heat, no air pressure |
| `lidar`, `imu` | sensors: the link they sit on, period, range |
| `noise` | only when the robot is made `noisy` |
| `command_delay`, `status_delay`, `current_ratio` | s and s: how late commands arrive and readings come back. How much more torque the motors give than their current says |

Your own robot: copy the closest file of [`data/robots`](../data/robots/README.md) and change its `urdf` and values. A physics file covers robots the same way: `robots: {pak: {objects: {base_link: {mass: 1.9}}, command_delay: 0.03}}`, by the name of the robot or of a file it extends.

## Animation

```yaml
fan:                                       # an object with a joint: a keyframe is one number, rad or m
  joint: {type: continuous, axis: [0, 0, 1]}
  animation: {duration: 1, iteration_count: infinite, timing_function: linear, keyframes: {from: 0, to: 6.2832}}
lift:                                      # directly in the world: how far from its pose
  animation: {duration: 4, iteration_count: 3, direction: alternate, fill_mode: both, keyframes: {from: {z: 0}, 60%: {z: 0.5}, to: {z: 0.5, yaw: 1.57}}}
```

Fields, values and defaults mean what they mean in CSS `animation-…`; `_` stands for the `-` in the names of the fields.

| Field | Values (default first) |
|---|---|
| `keyframes` | `from`, `to`, `40%`. Of a jointed object one number each (the same as `{position: number}`), else `x`, `y`, `z` (m), `roll`, `pitch`, `yaw` (rad). What `from` or `to` leaves out is where the object stands in the file |
| `duration`, `delay` | seconds, 1 and 0. A negative `delay` starts in the middle |
| `iteration_count` | 1, any number from 0 (also 2.5), `infinite` |
| `direction` | `normal`, `reverse`, `alternate`, `alternate-reverse` |
| `timing_function` | `ease`, `linear`, `ease-in`, `ease-out`, `ease-in-out`, `step-end` (waits, then jumps), `cubic-bezier(x1, y1, x2, y2)` (y below 0 or above 1 pulls back or overshoots); between each two keyframes. A keyframe may have its own, used from there to the next one: `50%: {x: 1, timing_function: linear}`, of a jointed object `50%: {position: 1.2, timing_function: linear}` |
| `fill_mode` | `none`, `forwards`, `backwards`, `both` |
| `play_state` | `running`, `paused` |

The place is prescribed, not driven by forces: it pushes and carries others and nothing holds it back. Where `fill_mode` holds nothing, before the delay is over and after the last round, physics takes over: the joint is loose, the object falls. The one-line form of CSS (`animation: 3s ease-in …`) is not read.

## Objects that move by themselves (`path`)

```yaml
truck:
  extends: package://srf_simulator/objects/forklift.yaml
  path: {speed: 1.2, stop_distance: 1.6, points: [{x: 17.5, y: 9.25, wait: 4}, {x: 3, y: 9.25, wait: 4, reverse: true}]}
```

| Field | Meaning |
|---|---|
| `points` | places in the world, one after the other: `x`, `y`, `wait` (s, on arrival), `reverse` (go there backwards) |
| `speed`, `turn_speed` | m/s and rad/s. It turns on the spot first, then goes straight |
| `loop` | from the last point back to the first. `false` stops there |
| `stop_distance` | m. It waits while a robot or another object with a `path` is this close in front of it. When two wait for each other, the one written first in the world goes |
| `on` | `false`: it stands still |

A file in `objects/` can carry the speeds and a world file the points. The movement is prescribed, not driven by forces: it pushes what is in its way and nothing pushes it back, but it stops when something is squeezed more than 1 cm between it and something else. It depends on simulated time only, so a run repeats exactly. Joints inside it can follow: `walk: {distance: 1.44, positions: […]}` runs through the positions once every 1.44 m covered; while it stands, the object's [`animation`](#animation) moves the joint instead, if it has one. This is how `worker.yaml` moves its legs and arms and `forklift.yaml` rolls its wheels; feet do not carry the worker.

`conveyor.yaml` carries things with its `belt`. `objects: {belt: {belt: {recycle: true}}}` puts what reaches the end back at the start in one step (nothing a robot touches or touched in the last 0.5 s).

`worker.yaml` without points stands; `worker_sort.yaml` reaches with one hand after the other (picks nothing up) and `worker_step.yaml` stands with one foot forward. Drinks without a brand are `plain_can.yaml`, `plain_bottle.yaml` and `plain_carton.yaml`, each with a `_crushed` one.

The true places of moving objects are in `World::objects()`; the library publishes no topic for them.

## Objects that give way (`soft`)

```yaml
can: {extends: package://srf_simulator/objects/coca_cola_can_soft.yaml}                  # the values are in that file
bottle: {extends: package://srf_simulator/objects/pokemon_soda_bottle_soft.yaml, soft: {yield: 0.004}}
```

| Field | Meaning | can | bottle, empty | carton |
|---|---|---|---|---|
| `stiffness` | N/m, the spring of one corner of the shell | 2800 | 700 | 680 |
| `core` | thickness when pressed all the way / before | 0.92 | 0.85 | 0.85 |
| `yield` | m, pressed further than this leaves a dent | 0.0015 | 0.008 | 0.002 |
| `residue` | share of the deepest dent that stays when it is pushed back out, 0 – 1. Not given: all of it can be pushed out | | | |

- `coca_cola_can_soft.yaml`, `pokemon_soda_bottle_soft.yaml` and `emong_carton_choco_soft.yaml` hold these values. All are estimates, chosen so that a gripper holds the object. For any other object write `stiffness`, `core` and `yield`.
- The shell only meets robots; floor and other objects meet the hard shape. It gives way sideways (x and y of the object), not along its height: a can stepped on from above stays as it is.
- Above `stiffness` × `yield` on one corner (4.2 N for the can) the dent keeps growing until `core`.
- With `grip_friction: 0.5` a can, a bottle and a carton slip at 0.49 – 0.55 of the force pressed (pads at 35 – 70 % of the height, 5 – 15 N); an empty bottle held lightly (5 N) where it swells takes up to 0.83.
- A soft object costs time: a 2 ms step with 1 / 4 / 12 soft cans takes 0.3 / 1.0 / 1.8 ms.
- Standing on a part of a robot tilted by 0.1 rad a soft object falls over; a hard one stands.
- A dent is not saved: a loaded world starts with whole objects.
- In code: a class derived from `Solid` overrides `kept_after(press)` (what stays) and `dented(part)` (what is drawn).

## Limp objects (`limp`)

| Field | Meaning | default |
|---|---|---|
| `cell` | m, the size of one piece between folds. Three must fit between the fingers, or a sheet cannot buckle. 0.005 or more | 0.028 |
| `stiffness` | N·m/rad, the spring of one fold | 0.002 |

- The object needs a visible part with `shape: mesh` (each shape of `one_of` too).
- The visible mesh is covered with ellipsoids joined by weak ball joints, and the drawn mesh bends with them. These pieces touch the world, not the colliding parts.
- The joints exist only while a gripper is near (the body of a finger within 10 cm, and 0.5 s after). Otherwise the object is one body in the shape it was left in: it stays crumpled and costs about as much as a hard one.
- The values are estimates. One sheet of paper (about 0.0003) and film are weaker than the default; below 0.0005 a 2 ms step gets restless.
- A hand is meant to take the middle: only there are the pieces of a sheet small and tied to all their neighbours. Further out it can open along a slit.
- A fingertip can still go through a piece or between two, which real film does not allow. `Solid::pierced(from, to)` tells whether a line (the core of the finger) passes the middle of a piece or the link of two neighbours: do not count such a grasp. The drawn skin is not asked: it follows a finger that presses deep only in part.
- The pieces reach as far as the object is drawn. One layer covers what is lower than 1.5 `cell`: a ball gets pieces as high as it is, but a sheet (told by the volume its mesh encloses) stays 6 mm thin even when it is wrinkled, so its highest wrinkles do not touch. Pieces as high as the wrinkles let a hand lift a sheet at friction 0.01.
- Of 50 tries on a wrinkled sheet wider than the hand 25 were lifted at friction 1.0, 17 at 0.6, 13 at 0.3 and none at 0.01.
- A crumpled lump is mostly air and a closing hand presses it flat: with the full force of a hand (45 N a finger, about 35 kPa) until a tenth of it is material (mass / 900 kg/m³), softly at first and steeply at the end, and never by more than 70 % of a piece, or the fingers would pass through its middle. A light plastic bag ends at 1 to 3 cm, a ball of paper of the same size, five times as heavy, hardly gives way. The tenth is an estimate from measurements on other sheets: Mylar 12.5 µm under a piston is 15 % full at 35 kPa ([Matan 2002](https://arxiv.org/abs/cond-mat/0111095), Fig. 3) and crumpled paper about 9 % ([arXiv 1602.00562](https://arxiv.org/abs/1602.00562), Fig. 2, force over the cross-section of the ball, taking 3 GPa for the paper); both are read off the plots. No measurement of a plastic bag itself was found. The estimate is put into the model, so a gap that agrees with it proves nothing. The lump springs back when the hand opens; real film stays flatter.
- 360 tries on 15 limp shapes, lifted and not pierced: 263 at friction 0.6, 226 at 0.3, 109 at 0.01 and 7 at 0.001. At 0.01 the hand still holds 0.9 N, more than a bag weighs; only at 0.001 does friction no longer carry it. In 2 of these 1440 tries the physics became unstable (as often as before lumps gave way).
- Limp objects do not touch each other. A loaded world starts with uncrumpled objects.

## Several shapes (`one_of`) and `seed`

```yaml
# data/objects/coca_cola_can.yaml
parts:                                  # the object: seed 0
  body:  {shape: mesh, mesh: ./meshes/coca_cola_can/body.obj, texture: ../textures/coca_cola_250ml_wrap.jpg}
  solid: {shape: cylinder, radius: 0.02625, height: 0.133, visible: false}
one_of:                                 # other shapes: only what differs from the object above
  shape_2: {parts: {body: {mesh: ./meshes/coca_cola_can/body_dented_1.obj, pose: {yaw: 1.87}}}}   # seed 1
  shape_3: {parts: {body: null, bag: {shape: box, size: [0.1, 0.1, 0.1]}}}                      # seed 2: null takes a part away
```

- **`seed: 0` is the object as written, 1 the first entry of `one_of`, 2 the second.** Larger numbers start over: the remainder after division by 1 + the number of entries.
- **Which seed an object uses**: its own `seed`; without one, a number made from the `seed` of the world and the name of the object, so cans in one world differ and a renamed one changes; when the world has no `seed` either, 0. A world without any `seed` shows every object as written.
- The seed of the world picks shapes, and a layout when the world has any (next section). Nothing else follows it: sizes, weights and the angles of doors are what the files say. Robots have no `one_of`: their seed is for the noise.
- An entry may differ in `parts`, `lights`, `contact_shadow`, `animation` and `objects`, so one shape can move and another stand still (`animation: null`). `scale`, mass and the joint of the object itself are the same in all shapes.
- `objects` in an entry changes the objects inside for that shape only. They inherit too: write the fields that differ (length, joint, limits, motion, mass, …), `null` takes one away, a new name adds one.

```yaml
one_of:
  long:  {objects: {drawer: {parts: {box: {size: [0.8, 0.4, 0.1]}}, joint: {limit: {upper: 0.6}}, animation: {keyframes: {50%: 0.5}}}}}
  still: {objects: {drawer: {animation: null}, lamp: null}}
```
- An entry covers `shape` · `parts` · `lights` · `contact_shadow`. Mass and physics are the same for every shape.
- Objects written directly inside an object that has a `one_of` share its number: the parts of one chair agree in size and color. One with `extends` of its own (cans on a table) gets its own.
- `seed` is a whole number from 0 to 4294967295, or `random`: drawn once at the start and logged. A saved world contains the number, not `random`.
- A file that extends this one changes all shapes at once with `parts`, adds names to `one_of`, and removes one with `name: null`. `plain_can.yaml` changes only the pictures.
- `srf_simulator_world <world.yaml> --seed <number>|random` wins over the seed of the file. In code: `config.seed = Seed{7};` before `World(config)`.
- A `mesh` is only drawn. Write at least one part that collides (a box or cylinder with `visible: false`).

## Several layouts of a world

`one_of` works in a world file as it does in an object: every entry is the world with only the written fields changed, `null` takes an object away, and `seed` picks one by the same rule.

```yaml
seed: 1                                    # 0 or none = the world as written, 1 = layout_2, 2 = layout_3
objects:
  box: {extends: package://srf_simulator/objects/cardboard_box.yaml, pose: {x: 1}}
  chair: {extends: package://srf_simulator/objects/office_chair.yaml}
one_of:
  layout_2: {objects: {box: {pose: {x: 2, yaw: 1.57}}, chair: null}}     # the box stands elsewhere, no chair
  layout_3: {objects: {stool: {extends: package://srf_simulator/objects/stool.yaml, pose: {y: 1}}}, lighting: {key: 0.2}}
```

A layout may have `objects`, `ground` and `lighting`, and another `pose` for a robot (`robots: {pak: {pose: {x: 2}}}`). Gravity and everything else about the robots are the same in all layouts. The seed is also used for the shapes of the objects, so another layout shows other shapes too, unless the objects have a `seed` of their own. A world saved while it runs contains only the layout that was running.

## Saving

`save` writes everything, `save_changes` writes `extends` and what differs. Saving starts from the text of the file that was opened, so comments and one-line maps stay. A file that itself starts with `extends` is written out in full by `save`, without its comments.
