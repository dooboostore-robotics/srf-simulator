# Configuration files

[한국어](config_KO.md)

A world is a YAML file. It is enough to bring the world back: `srf_simulator_world <world.yaml> --picture out.png` runs it without a window. Lengths are in m, angles in rad, weights in kg, times in s. An unknown field stops the program with the file, the field and the names it knows.

| File | Holds | Read with |
|---|---|---|
| world | `gravity`, `seed`, `ground`, `lighting`, `objects`, `robots` | `WorldConfig::load` |
| object | one object, used with `extends` | `ObjectConfig::load` |
| physics | `ground`, `objects`, `robots`: measured values that cover those of the world (`--physics`) | `PhysicsConfig::load` |

```yaml
seed: 7
ground: {friction: 0.6}
objects:
  desk: {extends: package://srf_simulator/objects/desk.yaml, pose: {x: 2.0}}
  can_1: {extends: package://srf_simulator/objects/coca_cola_can.yaml, pose: {x: 0.5, yaw: 0.3}, friction: 0.35}
  can_2: {extends: package://srf_simulator/objects/coca_cola_can.yaml, generator: {crushed: true}}
```

`extends` takes over a file; only the fields that differ are written. `name: null` removes an inherited object. `srf_simulator_world --objects` lists the object files.

## Objects

| Field | Meaning |
|---|---|
| `body_type` | `static` or `dynamic` (can be pushed and picked up; needs `mass`) |
| `pose` | `x`, `y`, `z`, `roll`, `pitch`, `yaw` of the middle of the underside, relative to the parent. `static` turns by `yaw` only |
| `shape` … | one shape: `box` (`size`), `cylinder` · `capsule` (`radius`, `height`), `sphere` (`radius`), `mesh` (`mesh`, `scale`; drawn only) |
| `parts` | several shapes by name, each with its own `pose` |
| `generator` | the shape comes from code, see below. Not together with `shape`, `parts`, `lights`, `contact_shadow` |
| `seed` | which variant the generator makes |
| `soft` | the object gives way when a robot presses it, see below. Only on `dynamic` without `joint`; without it the object is hard |
| `objects` | objects inside this one, named `parent/child` |
| `joint` | how this object is attached to its parent: `type` (`fixed`, `revolute`, `continuous`, `prismatic`), `axis`, `limit`, `damping`, `friction`, `position` |
| `articulated` | `false` sets every joint inside this object stiff where it stands: one body, quicker to simulate. For worlds with many chairs |
| `path` | the object goes along `points`, see below. Only on a `dynamic` object directly in the world, not with `soft` |
| `about` | `source`, `license`: where an imported model comes from. Kept in the file, not used |
| `urdf` | links and joints from a URDF; `objects` then covers its links by name |

### Physics

Leave a field out to keep the value of the code.

| Field | Meaning |
|---|---|
| `mass` | kg |
| `friction` | sliding, against everything it touches. The side that has one wins over the side that has none; when both have one the larger counts. Robot grippers are the exception |
| `grip_friction` | sliding against gripper pads |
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

A file in `objects/` can carry the speeds and a world file the points. The movement is prescribed, not driven by forces: it pushes what is in its way and nothing pushes it back, but it stops when something is squeezed more than 1 cm between it and something else. It depends on simulated time only, so a run repeats exactly. `worker.yaml` moves its legs and arms and `forklift.yaml` rolls its wheels with the distance covered; feet do not carry the worker.

The belt of `conveyor.yaml` carries things by friction. `recycle: true` in its generator puts what reaches the end back at the start in one step (nothing a robot touches or touched in the last 0.5 s).

`worker.yaml` without points does what `task` in its generator says: `stand`, `sort` (reaches with one hand after the other, picks nothing up), `step`, or `any` (the seed picks). The can, bottle and carton files take `brand: false` in the generator: plain pictures of our own, picked by the seed, instead of the photographed label.

The true places of moving objects are in `World::objects()`; the library publishes no topic for them.

## Objects that give way (`soft`)

```yaml
can: {extends: package://srf_simulator/objects/coca_cola_can.yaml, soft: {}}          # the values of the class
bottle: {extends: package://srf_simulator/objects/pokemon_soda_bottle.yaml, soft: {yield: 0.004}}
```

| Field | Meaning | can | bottle, empty | carton |
|---|---|---|---|---|
| `stiffness` | N/m, the spring of one corner of the shell | 2800 | 700 | 680 |
| `core` | thickness when pressed all the way / before | 0.92 | 0.85 | 0.85 |
| `yield` | m, pressed further than this leaves a dent | 0.0015 | 0.008 | 0.002 |
| `residue` | share of the deepest dent that stays when it is pushed back out, 0 – 1. Not given: all of it can be pushed out | | | |

- The class values are estimates, chosen so that a gripper holds the object. Other objects have none: write `stiffness`, `core` and `yield`.
- The shell only meets robots; floor and other objects meet the hard shape. It gives way sideways (x and y of the object), not along its height: a can stepped on from above stays as it is.
- Above `stiffness` × `yield` on one corner (4.2 N for the can) the dent keeps growing until `core`.
- With `grip_friction: 0.5` a can, a bottle and a carton slip at 0.49 – 0.55 of the force pressed (pads at 35 – 70 % of the height, 5 – 15 N); an empty bottle held lightly (5 N) where it swells takes up to 0.83.
- A soft object costs time: a 2 ms step with 1 / 4 / 12 soft cans takes 0.3 / 1.0 / 1.8 ms.
- Standing on a part of a robot tilted by 0.1 rad a soft object falls over; a hard one stands.
- A dent is not saved: a loaded world starts with whole objects.
- In code: a class derived from `Solid` overrides `soft_defaults()` (its values), `kept_after(press)` (what stays) and `dented(part)` (what is drawn).

## Generators and seeds

```yaml
# data/objects/desk.yaml
body_type: dynamic
mass: 35
generator: {name: desk, width: 2.0, depth: 0.8, color: [0.95, 0.95, 0.94]}
```

The file says what the object weighs and whether it moves; code makes the parts. The name stands in object files only; a world file changes options (`generator: {width: 1.2}`). Wrong names, options and values stop with what is known.

- `seed` is a whole number from 0 to 4294967295, or `random`. An object without one takes it from the seed of the world and its own name, so every can looks different and a renamed object changes. The world without one has 0.
- Without a `seed` of its own, an object written directly inside a generated object has the seed of that object: the parts of one chair or conveyor agree in size and color. One with `extends` of its own (cans on a table) looks different.
- For a size whose usual value is 0 the seed picks a common one (`conveyor`: length 2 – 4 m, width 0.4 – 0.8 m); a number written is kept exactly.
- `random` is drawn once at the start and logged. A saved world contains the number, not `random`. An object with a number of its own keeps its look when the world changes.
- `srf_simulator_world <world.yaml> --seed <number>|random` wins over the file.
- A saved world contains the generator and the seed, not meshes.

The application hands over the table, so its own objects work the same way:

```cpp
Generators table = library_generators();
table["my_box"] = {srf_engine::yaml::parse("{side: 0.2}"),
                   [](const srf_engine::Json& o, std::uint32_t seed) { return std::make_unique<MyBox>(o["side"].as_double(), seed); }};
World world(WorldConfig::load(path, packages), make_robot, table);
```

The map holds the options with their usual values. A number whose usual value is above 0 has to stay above 0.

## Saving

`save` writes everything, `save_changes` writes `extends` and what differs. Saving starts from the text of the file that was opened, so comments and one-line maps stay. A file that itself starts with `extends` is written out in full by `save`, without its comments.
